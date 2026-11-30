"""Commissioning bridge: post-Collision Monitor TwistStamped -> two KENNY_SIDE_V3 boards."""
from contextlib import ExitStack
import math
import time

if __package__:
    from .pi5_drive_dry_run import TRACK_WIDTH, WHEEL_RADIUS, DryRunGate
    from .pi5_verify_drive_watchdog import check_board, stop
    from .pi5_wheel_odom import checked_ticks, identify_board, poll
    from .test_wheel_odometer import DifferentialDriveOdometry
else:
    from pi5_drive_dry_run import TRACK_WIDTH, WHEEL_RADIUS, DryRunGate
    from pi5_verify_drive_watchdog import check_board, stop
    from pi5_wheel_odom import checked_ticks, identify_board, poll
    from test_wheel_odometer import DifferentialDriveOdometry


CONTROL_PERIOD = .05
SERIAL_BUDGET = .09
MAX_ACTIVE_GAP = .15
START_MOTION_SAMPLES = 3
PHYSICAL_WHEELS = ("left rear", "left front", "right front", "right rear")
MIN_MANUAL_PWM = 75
DEFAULT_RUN_PWM = 150
IN_PLACE_TURN_PWM = 210
MAX_MANUAL_PWM = 255
VALID_DRIVE_CAPS = (75, 140, 150, 190, 210, 255)


def valid_manual_pwm(pwm, ceiling=MAX_MANUAL_PWM):
    if type(pwm) is not int or not MIN_MANUAL_PWM <= pwm <= ceiling:
        raise ValueError(f"PWM ceiling must be a whole number from {MIN_MANUAL_PWM} to {ceiling}")
    return pwm


def startup_cap(allow_drive, requested=None):
    """Use the measured startup cap only for explicitly enabled drive mode."""
    cap = requested if requested is not None else (140 if allow_drive else 75)
    if cap not in VALID_DRIVE_CAPS or (cap > 75 and not allow_drive):
        raise ValueError("startup PWM above 75 requires explicit --drive")
    return cap


class Pair:
    """One serial owner. A failed acknowledgement on either side stops both."""
    def __init__(self, links, *, bench_wheel=None, drive_cap=75):
        self.links = links
        if bench_wheel is not None and bench_wheel not in range(4):
            raise ValueError("invalid bench wheel")
        if drive_cap not in VALID_DRIVE_CAPS:
            raise ValueError("drive cap must be 75, 140, 150, 190, 210, or 255 PWM")
        self.bench_wheel = bench_wheel
        self.drive_cap = drive_cap
        self.sequence = 0
        self.armed = False
        self.last_send = None

    def halt(self):
        for link in self.links:
            stop(link)
        self.armed = False
        self.last_send = None

    def _send_pair(self, pwm):
        sent_at = time.monotonic()
        if self.last_send is not None and sent_at - self.last_send > MAX_ACTIVE_GAP:
            raise RuntimeError("serial command cadence exceeded 150 ms; move stopped before sending another command")
        deadline = sent_at + SERIAL_BUDGET
        self.sequence += 1
        for i, link in enumerate(self.links):
            link.write(f"P {self.sequence} {pwm[2*i]} {pwm[2*i+1]}\n".encode())
        states = []
        for side, link in zip(("left", "right"), self.links):
            try:
                state = poll(link, deadline=deadline)
            except RuntimeError as exc:
                raise RuntimeError(f"{side} controller: {exc}") from exc
            if not state.armed or state.sequence != self.sequence:
                raise RuntimeError(f"{side} controller did not acknowledge command {self.sequence}: "
                                   f"armed={state.armed}, received sequence={state.sequence}")
            states.append(state)
        if time.monotonic() > deadline:
            raise RuntimeError("wheel pair acknowledgement exceeded the serial deadline")
        self.last_send = sent_at
        return tuple(states)

    def arm(self):
        try:
            self.halt()
            for link in self.links:
                s = poll(link)
                if s.armed or s.pwm0 or s.pwm1:
                    raise RuntimeError("board did not confirm disarmed at zero PWM")
            for side, link in zip(("L", "R"), self.links):
                link.write(f"SIDE {side}\n".encode())
                deadline = time.monotonic() + .08
                while time.monotonic() < deadline:
                    reply = link.read_until(size=128).decode("ascii", "replace").strip().lstrip("#").strip()
                    if reply in ("OK", f"OK SIDE {side}", f"OK SIDE {'LEFT' if side == 'L' else 'RIGHT'}"):
                        break
                else:
                    raise RuntimeError(f"missing SIDE acknowledgement for {side}")
                link.write(f"MAXPWM {self.drive_cap}\n".encode())
            self.sequence = 0
            for link in self.links:
                link.write(b"ARM\n")
            # Establish a fresh, explicitly acknowledged zero on both boards
            # before waiting for any nonzero drive command.
            states = self._send_pair((0, 0, 0, 0))
            if any(s.pwm0 or s.pwm1 for s in states):
                raise RuntimeError("board did not confirm armed at zero PWM")
            self.armed = True
        except BaseException:
            self.halt()
            raise

    def write(self, pwm):
        try:
            if not self.armed or len(pwm) != 4 or any(
                type(p) != int or not (
                    0 <= p <= 140 if i == self.bench_wheel else
                    p == 0 if self.bench_wheel is not None else abs(p) <= self.drive_cap
                ) for i, p in enumerate(pwm)
            ):
                raise RuntimeError("invalid or unarmed wheel request")
            return self._send_pair(pwm)
        except BaseException:
            self.halt()
            raise


class WheelServo:
    def __init__(self, *, pwm_cap=75):
        self.pwm_cap = valid_manual_pwm(pwm_cap)
        self.duty = 0.
        self.integrator = 0.
        self.last_motion = None
        self.started = False
        self.motion_samples = 0
        self.overspeed_cuts = 0

    def update(self, target, rpm, dt, now, *, stall_seconds=3.0, pwm_cap=None, breakaway_pwm=None):
        cap = self.pwm_cap if pwm_cap is None else min(self.pwm_cap, pwm_cap)
        if abs(target) < 1.5:
            self.duty, self.integrator, self.last_motion, self.started, self.overspeed_cuts = 0., 0., None, False, 0
            self.motion_samples = 0
            return 0
        if self.last_motion is None:
            self.last_motion = now
        direction = math.copysign(1, target)
        measured = direction * rpm
        if abs(rpm) > max(220, abs(target) + 90):
            raise RuntimeError("wheel sign or speed outside commissioning envelope")
        # Reversing direction while still rolling: cut to 0 and let the wheel
        # slow down instead of faulting on the previous direction's coasting.
        if self.duty * direction < 0 or (self.duty == 0. and measured < -2.0):
            self.duty = 0.
            self.integrator = 0.
            self.started = False
            self.motion_samples = 0
            self.last_motion = now
            return 0
        if abs(self.duty) >= 40. and measured < -15:
            raise RuntimeError("wheel sign or speed outside commissioning envelope")
        if now - self.last_motion > stall_seconds:
            raise RuntimeError("wheel stalled or did not start within commissioning PWM limit")
        if self.started and measured >= 1.0:
            self.last_motion = now
        if measured >= 1.5:
            self.motion_samples = min(START_MOTION_SAMPLES, self.motion_samples + 1)
            if self.motion_samples == START_MOTION_SAMPLES:
                self.started = True
                self.last_motion = now
        else:
            self.motion_samples = 0
        if not self.started and cap > MIN_MANUAL_PWM:
            # Snappy breakaway ramp (or direct 210 PWM floor on in-place turns)
            # so all 4 wheels release skid-steer static friction together.
            if measured >= 1.5:
                err = abs(target) - measured
                self.integrator = max(0., min(cap, self.integrator + max(-200., min(80., 3. * err)) * dt))
                effort = self.integrator + max(-20., min(20., 0.8 * err))
            else:
                floor = min(float(cap), float(breakaway_pwm)) if breakaway_pwm is not None else 90.0
                self.integrator = min(cap, max(floor, self.integrator + 450. * dt))
                effort = self.integrator
        else:
            # True PI controller (integrator kept separate from proportional
            # term so PWM never winds up or pulses).
            err = abs(target) - measured
            self.integrator = max(0., min(cap, self.integrator + max(-180., min(140., 2.5 * err)) * dt))
            effort = self.integrator + max(-25., min(25., 0.8 * err))
        self.duty = direction * min(cap, max(0., effort))
        return round(self.duty)


def ramp_targets(current_targets, desired_targets, dt, *, accel_rpm_s=300.0, decel_rpm_s=450.0):
    """Slew-rate limit wheel RPM targets for smooth turn entry, exit, and reversals."""
    if dt <= 0:
        return desired_targets
    ramped = []
    for cur, des in zip(current_targets, desired_targets):
        if abs(des) < 1.5:
            # Crisp stop when joystick is released.
            step = decel_rpm_s * dt
            ramped.append(0.0 if abs(cur) <= step else cur - math.copysign(step, cur))
            continue
        delta = des - cur
        rate = decel_rpm_s if (cur * des < 0 or abs(des) < abs(cur)) else accel_rpm_s
        step = rate * dt
        ramped.append(des if abs(delta) <= step else cur + math.copysign(step, delta))
    return tuple(ramped)


def sync_wheel_targets(targets, rpms):
    """Match left/right wheel speeds once all 4 wheels have broken away.

    Never throttles any wheel while any wheel is still breaking static friction
    (< 5 RPM), so all 4 wheels receive full simultaneous power on skid-steer
    turns. Once moving, gently caps the faster side to match the slower side
    without ever dropping below 60% authority.
    """
    if len(targets) != 4 or len(rpms) != 4 or not all(abs(t) >= 1.5 for t in targets):
        return targets
    actual = [max(0.0, math.copysign(1.0, t) * r) for t, r in zip(targets, rpms)]
    if min(actual) < 5.0:
        return targets
    ratios = [a / abs(t) for a, t in zip(actual, targets)]
    left_ratio = 0.5 * (ratios[0] + ratios[1])
    right_ratio = 0.5 * (ratios[2] + ratios[3])
    synced = []
    for i, t in enumerate(targets):
        is_left = i < 2
        own_side = left_ratio if is_left else right_ratio
        other_side = right_ratio if is_left else left_ratio
        cap = 1.0
        if own_side > other_side + 0.05:
            cap = min(cap, max(0.60, other_side + 0.05))
        synced.append(math.copysign(abs(t) * cap, t))
    return tuple(synced)


def prepare_nav2_enable(gate, publishers, now):
    """Permit idle enable only when Collision Monitor owns the command topic."""
    if len(publishers) != 1 or publishers[0].node_name != "collision_monitor" or (
        publishers[0].topic_type != "geometry_msgs/msg/TwistStamped"
    ):
        raise RuntimeError("expected exactly one TwistStamped publisher: collision_monitor")
    old = gate.inputs.get("command")
    if old is None or (gate.request == (0., 0.) and old[1] is None):
        # No Nav2 goal means no message yet. Seeding a zero does NOT arm a
        # board; an actual fresh nonzero Collision Monitor output is needed.
        gate.command((0.,) * 6, now)


def run(pair, allow_drive=False, *, watchdog_on_arm=False):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from geometry_msgs.msg import TransformStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterType
    from rcl_interfaces.srv import SetParametersAtomically
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState, LaserScan
    from std_srvs.srv import SetBool
    from tf2_ros import TransformBroadcaster

    node = rclpy.create_node("kenny_nav2_drive")
    pub = node.create_publisher(Odometry, "/odom", 5)
    wheel_pub = node.create_publisher(JointState, "/kenny/drive/wheel_states", 5)
    board_pub = node.create_publisher(DiagnosticArray, "/kenny/drive/board_status", 5)
    tf = TransformBroadcaster(node)
    gate = DryRunGate()
    integrator = DifferentialDriveOdometry(WHEEL_RADIUS, TRACK_WIDTH, 1320)
    servos = [WheelServo(pwm_cap=pair.drive_cap) for _ in range(4)]
    previous, rpms, smooth_rpms, ramped_targets, last_tick = None, [0.] * 4, [0.] * 4, (0.,) * 4, time.monotonic()
    reported_fault = None
    encoder_error_events = []
    watchdog_verified = not watchdog_on_arm
    configured_pwm_ceiling = pair.drive_cap
    manual_force = False
    latest_imu = [None]
    mpu_yaw_active = [False]

    def time_of(header, now, limit):
        age = (node.get_clock().now().nanoseconds - header.stamp.sec * 10**9 - header.stamp.nanosec) / 1e9
        return now - max(age, 0.), None if -.025 <= age <= limit else "stale timestamp"

    def command(msg):
        if manual_force:
            return
        now = time.monotonic()
        sampled, error = time_of(msg.header, now, .20)
        v, w = msg.twist.linear, msg.twist.angular
        gate.command((v.x, v.y, v.z, w.x, w.y, w.z), sampled, error, observed_at=now)

    def manual_command(msg):
        if not manual_force:
            return
        now = time.monotonic()
        sampled, error = time_of(msg.header, now, .20)
        v, w = msg.twist.linear, msg.twist.angular
        gate.command((v.x, v.y, v.z, w.x, w.y, w.z), sampled, error, observed_at=now)

    def scan(msg):
        now = time.monotonic()
        sampled, error = time_of(msg.header, now, .35)
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        # Require >=3 close rays to reject isolated 1-2 ray optical speckles
        # without masking angles or shrinking the 0.35 m commissioning radius.
        if msg.header.frame_id != "laser_frame" or len(valid) < 16 or sum(r < .35 for r in valid) >= 3:
            error = "scan invalid or obstacle inside commissioning stop radius"
        gate.mark("scan", sampled, error, observed_at=now)

    def imu_yaw(msg):
        wz = float(msg.angular_velocity.z)
        if math.isfinite(wz):
            latest_imu[0] = (time.monotonic(), wz)

    def enable(req, reply, pwm_limit=None, force=False):
        nonlocal watchdog_verified, servos, manual_force
        if req.data and not allow_drive:
            reply.success, reply.message = False, "connected in monitor mode"
            return reply
        if not req.data:
            manual_force = False
            gate.ignore_scan = False
            pair.halt()
        else:
            now = time.monotonic()
            if force:
                pair.halt()
                gate.set_enabled(False, now)
                manual_force = True
                gate.ignore_scan = True
                gate.command((0.,) * 6, now)
            else:
                manual_force = False
                gate.ignore_scan = False
                try:
                    prepare_nav2_enable(gate, node.get_publishers_info_by_topic("/kenny/drive/cmd_vel"), now)
                except RuntimeError as exc:
                    reply.success, reply.message = False, str(exc)
                    return reply
            if not watchdog_verified:
                # Run the zero-only check only after an operator requests
                # Arm. Never enable drive on this call: sensor callbacks
                # were paused while the serial checks ran.
                reason = gate.missing(time.monotonic(), require_command=True)
                if reason or gate.request != (0., 0.):
                    reply.success, reply.message = False, reason or "Arm requires a fresh zero command"
                    return reply
                try:
                    for side, link in zip(("left", "right"), pair.links):
                        elapsed = check_board(link)
                        node.get_logger().info(f"{side} zero-PWM watchdog disarmed after {elapsed * 1000:.0f} ms")
                except (OSError, RuntimeError) as exc:
                    reply.success, reply.message = False, f"Watchdog check failed: {exc}"
                    return reply
                finally:
                    pair.halt()
                watchdog_verified = True
                reply.success, reply.message = False, "Watchdogs passed at zero PWM. Press Arm again to enable the joystick."
                return reply
        ok, reason = gate.set_enabled(req.data, time.monotonic())
        if ok and req.data:
            pair.drive_cap = configured_pwm_ceiling if pwm_limit is None else pwm_limit
            servos = [WheelServo(pwm_cap=pair.drive_cap) for _ in range(4)]
        elif req.data:
            manual_force = False
            gate.ignore_scan = False
        reply.success, reply.message = ok, ("enabled; idle until fresh command" if ok and req.data
                                            else "disabled" if ok else reason)
        return reply

    def manual_enable(req, reply):
        # Empty request is always a stop. Otherwise accept pwm_limit and
        # optional boolean force for supervised dead-man joystick override.
        if not req.parameters:
            result = enable(SetBool.Request(data=False), SetBool.Response())
        else:
            params = {p.name: p.value for p in req.parameters}
            if (not set(params).issubset({"pwm_limit", "force"})
                    or "pwm_limit" not in params
                    or params["pwm_limit"].type != ParameterType.PARAMETER_INTEGER
                    or ("force" in params and params["force"].type != ParameterType.PARAMETER_BOOL)):
                reply.result.reason = "Expected integer pwm_limit and optional boolean force"
                return reply
            try:
                limit = valid_manual_pwm(params["pwm_limit"].integer_value, configured_pwm_ceiling)
            except ValueError as exc:
                reply.result.reason = str(exc)
                return reply
            force = params["force"].bool_value if "force" in params else False
            publishers = node.get_publishers_info_by_topic("/cmd_vel_smoothed")
            if len(publishers) != 1 or publishers[0].node_name != "kenny_web_debugger":
                reply.result.reason = "Expected the debugger to be the only manual command publisher"
                return reply
            result = enable(SetBool.Request(data=True), SetBool.Response(), pwm_limit=limit, force=force)
        reply.result.successful, reply.result.reason = result.success, result.message
        return reply

    def tick():
        nonlocal previous, rpms, smooth_rpms, ramped_targets, servos, last_tick, reported_fault, manual_force
        now = time.monotonic()
        dt = now - last_tick
        last_tick = now
        out = gate.tick(now)
        if out.mode == "FAULT" and out.reason != reported_fault:
            node.get_logger().warning(f"Drive safety gate stopped: {out.reason}")
        reported_fault = out.reason if out.mode == "FAULT" else None
        if out.mode == "ACTIVE":
            if not 0 < dt <= .15 or previous is None:
                raise RuntimeError("stale wheel control cycle")
            if not pair.armed:
                pair.arm()
            # Initialization may consume command freshness. Do not energize
            # from a request that expired while waiting for the board replies.
            current = gate.tick(time.monotonic())
            if current.mode != "ACTIVE":
                pair.halt()
                return
            raw_targets = (current.left_rpm, current.left_rpm, current.right_rpm, current.right_rpm)
            ramped_targets = ramp_targets(ramped_targets, raw_targets, dt)
            targets = sync_wheel_targets(ramped_targets, smooth_rpms)
            duties = []
            last_pwm = (previous[0].pwm0, previous[0].pwm1, previous[1].pwm0, previous[1].pwm1)
            servo_fault = None
            in_place_turn = current.left_rpm * current.right_rpm < 0
            tight_pivot = (abs(current.left_rpm) < 1.5) != (abs(current.right_rpm) < 1.5)
            stall_limit = 6.0 if (in_place_turn or tight_pivot) else 3.0
            if in_place_turn:
                step_cap = pair.drive_cap
                step_breakaway = min(pair.drive_cap, IN_PLACE_TURN_PWM)
            elif tight_pivot:
                step_cap = min(pair.drive_cap, IN_PLACE_TURN_PWM)
                step_breakaway = min(pair.drive_cap, 180)
            else:
                step_cap = min(pair.drive_cap, DEFAULT_RUN_PWM)
                step_breakaway = None
            for wheel, servo, target, rpm, applied in zip(PHYSICAL_WHEELS, servos, targets, rpms, last_pwm):
                try:
                    duties.append(servo.update(
                        target, rpm, dt, now,
                        stall_seconds=stall_limit,
                        pwm_cap=step_cap,
                        breakaway_pwm=step_breakaway,
                    ))
                except RuntimeError as exc:
                    servo_fault = f"{wheel}: {exc} (target {target:.1f} RPM, measured {rpm:.1f} RPM, last PWM {applied})"
                    break
            if servo_fault is not None:
                # Disarm cleanly and keep /odom + bridge alive so the operator
                # can re-arm without restarting all five containers.
                pair.halt()
                manual_force = False
                gate.ignore_scan = False
                gate.set_enabled(False, now)
                servos = [WheelServo(pwm_cap=pair.drive_cap) for _ in range(4)]
                node.get_logger().warning(f"Drive disarmed on wheel fault: {servo_fault}")
                states = tuple(poll(link) for link in pair.links)
            else:
                states = pair.write(tuple(duties))
        else:
            if pair.armed:
                pair.halt()
            servos = [WheelServo(pwm_cap=pair.drive_cap) for _ in range(4)]
            ramped_targets = (0.,) * 4
            states = tuple(poll(link) for link in pair.links)
            if any(s.armed or s.pwm0 or s.pwm1 for s in states):
                raise RuntimeError("unexpected armed or moving state")
        sampled = time.monotonic()
        if sampled - now > .15:
            raise RuntimeError("wheel pair sample exceeded deadline")
        ticks = [checked_ticks(s, previous[i] if previous else None, signs, 1320,
                               dashboard=True, max_error_delta=2)
                 for i, (s, signs) in enumerate(zip(states, ((-1, -1), (1, 1))))]
        if previous:
            step_errors = sum((s.errors0 - old.errors0) + (s.errors1 - old.errors1)
                              for s, old in zip(states, previous))
            if step_errors > 0:
                encoder_error_events.append((sampled, step_errors))
                encoder_error_events[:] = [(t, c) for t, c in encoder_error_events if sampled - t <= 2.0]
                recent = sum(c for _, c in encoder_error_events)
                node.get_logger().warning(
                    f"Isolated encoder EMI glitch (+{step_errors}, {recent} in last 2 s)")
                if recent >= 8:
                    raise RuntimeError("sustained encoder errors; odometry stopped")
        if previous:
            # Physical motor order: left C0,C1; right C1,C0.
            rpms = []
            for s,old,sign,swap in zip(states, previous, (-1,1), (False,True)):
                scale = sign * 60000 / ((s.uptime-old.uptime)*1320)
                speeds = [(s.c0-old.c0)*scale,(s.c1-old.c1)*scale]
                rpms.extend(speeds[::-1] if swap else speeds)
            smooth_rpms = [0.45 * r + 0.55 * s for r, s in zip(rpms, smooth_rpms)]
        previous = states
        gate.mark("odometry", sampled)
        imu_sample = latest_imu[0]
        imu_wz = imu_sample[1] if (imu_sample is not None and sampled - imu_sample[0] <= 0.35) else None
        if (imu_wz is not None) != mpu_yaw_active[0]:
            mpu_yaw_active[0] = imu_wz is not None
            if mpu_yaw_active[0]:
                node.get_logger().info("MPU yaw validation active for /odom heading")
            else:
                node.get_logger().warning("MPU yaw feed stale; falling back to wheel-encoder heading")
        p = integrator.update_from_ticks(*ticks, sampled, yaw_rate_rps=imu_wz)
        msg = Odometry()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = "odom", "base_link"
        msg.pose.pose.position.x, msg.pose.pose.position.y = p.x_m, p.y_m
        msg.pose.pose.orientation.z = math.sin(p.theta_rad/2)
        msg.pose.pose.orientation.w = math.cos(p.theta_rad/2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = p.linear_mps, p.angular_rps
        for i,v in enumerate((.1,.1,1e3,1e3,1e3,.2)):
            msg.pose.covariance[7*i] = msg.twist.covariance[7*i] = v
        t = TransformStamped(header=msg.header,child_frame_id=msg.child_frame_id)
        t.transform.translation.x, t.transform.translation.y = p.x_m, p.y_m
        t.transform.rotation = msg.pose.pose.orientation
        pub.publish(msg)
        tf.sendTransform(t)
        wheels = JointState()
        wheels.header.stamp = msg.header.stamp
        wheels.name = ["left_m1", "left_m2", "right_m1", "right_m2"]
        l, r = states
        wheels.position = [n * math.tau / 1320 for n in (-l.c0, -l.c1, r.c1, r.c0)]
        wheels.velocity = [rpm * math.tau / 60 for rpm in rpms]
        wheel_pub.publish(wheels)
        diagnostics = DiagnosticArray()
        diagnostics.header.stamp = msg.header.stamp
        for side, state in zip(("left", "right"), states):
            status = DiagnosticStatus()
            status.name = f"Kenny {side} wheel controller"
            status.hardware_id = f"kenny-wheel-{side}"
            status.level = DiagnosticStatus.OK if not (state.errors0 or state.errors1) else DiagnosticStatus.WARN
            status.message = "armed" if state.armed else "disarmed"
            status.values = [
                KeyValue(key=key, value=str(value)) for key, value in (
                    ("armed", state.armed), ("pwm0", state.pwm0), ("pwm1", state.pwm1),
                    ("encoder0", state.c0), ("encoder1", state.c1),
                    ("errors0", state.errors0), ("errors1", state.errors1),
                )
            ]
            diagnostics.status.append(status)
        board_pub.publish(diagnostics)

    node.create_subscription(TwistStamped, "/kenny/drive/cmd_vel", command, 1)
    node.create_subscription(TwistStamped, "/cmd_vel_smoothed", manual_command, 1)
    node.create_subscription(LaserScan, "/scan", scan, qos_profile_sensor_data)
    node.create_subscription(Imu, "/kenny/imu/yaw_rate_candidate", imu_yaw, 10)
    node.create_service(SetBool, "/kenny/drive/enable", enable)
    node.create_service(SetParametersAtomically, "/kenny/drive/manual_enable", manual_enable)
    node.create_timer(CONTROL_PERIOD, tick)
    try:
        node.get_logger().info("Connected; drive disabled. Waiting for fresh inputs.")
        rclpy.spin(node)
    except (OSError, RuntimeError) as exc:
        node.get_logger().error(f"Drive bridge stopped: {exc}")
        raise
    finally:
        pair.halt()
        node.destroy_node()


def main():
    import argparse
    import rclpy
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drive", action="store_true",
                        help="run zero-PWM watchdog preflight and permit explicit drive enable")
    parser.add_argument("--watchdog-on-arm", action="store_true",
                        help="defer the zero-PWM watchdog preflight until the first Arm request")
    parser.add_argument("--startup-pwm", type=int, choices=VALID_DRIVE_CAPS,
                        help="drive-mode startup cap (default 140 with --drive; 75 in monitor mode)")
    args = parser.parse_args()
    if args.watchdog_on_arm and not args.drive:
        parser.error("--watchdog-on-arm requires --drive")
    try:
        startup_pwm = startup_cap(args.drive, args.startup_pwm)
    except ValueError as exc:
        parser.error(str(exc))
    rclpy.init(args=[])
    try:
        with ExitStack() as stack:
            links = []
            for side in ("left", "right"):
                link = serial.Serial(baudrate=115200, timeout=.01, write_timeout=.04, exclusive=True)
                link.port = f"/dev/kenny-wheel-{side}"
                link.dtr = link.rts = False
                try:
                    links.append(stack.enter_context(link))
                except OSError as exc:
                    raise RuntimeError(f"Cannot open {side} wheel port {link.port}; verify USB mapping and "
                                       f"close the wheel dashboard or any other serial owner: {exc}") from exc
                if "WATCHDOG_200MS" not in identify_board(link):
                    raise RuntimeError(f"missing watchdog on {side} board")
                stack.callback(stop, link)
                stop(link)
            if args.drive and not args.watchdog_on_arm:
                for link in links:
                    check_board(link)
            run(Pair(links, drive_cap=startup_pwm), args.drive, watchdog_on_arm=args.watchdog_on_arm)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
