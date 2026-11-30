"""Guarded autonomous obstacle-avoidance & escape driver for Kenny.

Behavior:
  - FORWARD: drives smoothly forward and gently steers away from close side walls.
  - DODGE (front < 0.90 m): turns toward whichever side (left/right) is more open.
  - REVERSE + TURN_180 (front < 0.58 m, really near): backs up safely (only while
    rear > 0.45 m) then executes a ~180-degree escape turn using /odom yaw.
  - Collision Monitor (0.45 m) and pi5_nav2_drive.py (0.35 m + 200 ms watchdog)
    remain active as hard safety stops at all times.
"""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import time


FORWARD_SPEED = 0.16      # m/s (~38 RPM)
REVERSE_SPEED = -0.14     # m/s (~33 RPM)
TURN_SPEED = 1.80         # rad/s (~50 RPM in-place turn)
TRIGGER_DIST = 0.90       # m: dodge turn when front < 0.90 m
CLEAR_DIST = 1.10         # m: resume forward once front > 1.10 m
NEAR_DIST = 0.58          # m: really near -> reverse then 180-deg turn
REAR_SAFE_DIST = 0.48     # m: minimum rear clearance required to reverse
REVERSE_MAX_S = 1.4       # s: max reverse burst before 180-deg turn
TURN_180_RAD = math.radians(165.0)
TURN_OPEN_MAX_S = 5.0
NUM_BINS = 24             # 15-degree angular bins across 360 degrees


def best_open_heading(ranges, angle_min, angle_inc, range_min, range_max, *, min_angle_deg=0.0):
    """Find the direction (radians, +left/-right) with the widest obstacle-free corridor.

    Uses 24x15-deg bins with 3-bin (45-deg) minimum-corridor smoothing so Kenny
    only chooses a direction wide enough for its chassis, never a narrow crack.
    Returns (best_angle_rad, corridor_clearance_m).
    """
    bins = [[] for _ in range(NUM_BINS)]
    bin_width = 360.0 / NUM_BINS
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or not range_min <= r <= range_max:
            continue
        deg = math.degrees(angle_min + i * angle_inc)
        deg = ((deg + 180.0) % 360.0) - 180.0
        idx = int(((deg + 180.0) % 360.0) // bin_width) % NUM_BINS
        bins[idx].append(r)

    # Speckle-robust clearance per 15-deg bin (2nd nearest ray; empty = 0.0 m).
    raw_clear = []
    for vals in bins:
        if not vals:
            raw_clear.append(0.0)
        else:
            vals.sort()
            raw_clear.append(vals[min(1, len(vals) - 1)])

    # 45-degree corridor clearance = min of (bin-1, bin, bin+1).
    best_angle = math.pi
    best_score = -1.0
    for i in range(NUM_BINS):
        center_deg = -180.0 + (i + 0.5) * bin_width
        if abs(center_deg) < min_angle_deg:
            continue
        corridor = min(raw_clear[(i - 1) % NUM_BINS], raw_clear[i], raw_clear[(i + 1) % NUM_BINS])
        # Slight tie-breaker preferring smaller turns when clearances are equal.
        score = corridor - 0.001 * abs(center_deg)
        if score > best_score:
            best_score = score
            best_angle = math.radians(center_deg)
    return best_angle, max(0.0, best_score)


def sector_clearance(ranges, angle_min, angle_inc, range_min, range_max):
    """Return 3rd-nearest ray (speckle-robust) in front, left, right, and rear."""
    front, left, right, rear = [], [], [], []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or not range_min <= r <= range_max:
            continue
        deg = math.degrees(angle_min + i * angle_inc)
        while deg > 180.0:
            deg -= 360.0
        while deg < -180.0:
            deg += 360.0
        if -40.0 <= deg <= 40.0:
            front.append(r)
        elif 40.0 < deg <= 135.0:
            left.append(r)
        elif -135.0 <= deg < -40.0:
            right.append(r)
        else:
            rear.append(r)

    def robust_min(vals):
        if not vals:
            return math.inf
        vals.sort()
        return vals[min(2, len(vals) - 1)]

    return robust_min(front), robust_min(left), robust_min(right), robust_min(rear)


def odom_yaw(odom_msg):
    q = odom_msg.pose.pose.orientation
    return 2.0 * math.atan2(q.z, q.w)


def wrap_angle(rad):
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def stop_processes(workers):
    for name in reversed(list(workers)):
        proc = workers[name]
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(2)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(2)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=30.0,
                        help="autonomous run duration in seconds (2..60, default 30)")
    parser.add_argument("--trigger", type=float, default=TRIGGER_DIST,
                        help="front distance (m) to start dodging (default 0.90)")
    parser.add_argument("--near", type=float, default=NEAR_DIST,
                        help="front distance (m) to reverse + 180-deg turn (default 0.58)")
    parser.add_argument("--log-dir", type=Path, default=Path("/tmp/kenny-avoid"))
    args = parser.parse_args()
    if not 2.0 <= args.seconds <= 60.0:
        parser.error("--seconds must be between 2 and 60")

    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_srvs.srv import SetBool

    for port in ("/dev/kenny-wheel-left", "/dev/kenny-wheel-right", "/dev/kenny-lidar"):
        if not Path(port).is_char_device():
            raise SystemExit(f"{port} is missing; run via scripts/pi5_ros2_container.bash")

    args.log_dir.mkdir(parents=True, exist_ok=True)
    workers = {}
    rclpy.init()
    node = rclpy.create_node("kenny_autonomous_avoid")
    pub = node.create_publisher(TwistStamped, "/cmd_vel_smoothed", 1)
    drive = node.create_client(SetBool, "/kenny/drive/enable")

    latest_scan = [None]
    latest_odom = [None]
    node.create_subscription(LaserScan, "/scan",
                             lambda m: latest_scan.__setitem__(0, (time.monotonic(), m)),
                             qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom",
                             lambda m: latest_odom.__setitem__(0, (time.monotonic(), m)), 10)

    def publish_cmd(vx, wz):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(vx)
        msg.twist.angular.z = float(wz)
        pub.publish(msg)

    def call_enable(value):
        fut = drive.call_async(SetBool.Request(data=value))
        end = time.monotonic() + 2.5
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.04)
        if not fut.done():
            raise RuntimeError(f"drive enable={value} timed out")
        res = fut.result()
        if not res.success:
            raise RuntimeError(f"drive enable={value} rejected: {res.message}")
        print(f"Bridge enable={value}: {res.message}", flush=True)

    enabled = False
    try:
        commands = (
            ("lidar", ["ros2", "launch", "scripts/pi5_mapping.launch.py",
                       "laser_x:=0", "laser_y:=0", "laser_z:=0.27",
                       "laser_roll:=0", "laser_pitch:=0", "laser_yaw:=0"]),
            ("collision_monitor", ["ros2", "run", "nav2_collision_monitor", "collision_monitor",
                                   "--ros-args", "--params-file", "/kenny/configs/pi5-web-collision.yaml"]),
            ("lifecycle_manager", ["ros2", "run", "nav2_lifecycle_manager", "lifecycle_manager",
                                   "--ros-args", "-r", "__node:=lifecycle_manager_web_drive",
                                   "--params-file", "/kenny/configs/pi5-web-collision.yaml"]),
            ("bridge", ["python3", "-u", "scripts/pi5_nav2_drive.py", "--drive", "--startup-pwm", "255"]),
        )
        for name, cmd in commands:
            with (args.log_dir / f"{name}.log").open("w") as out:
                workers[name] = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT,
                                                 start_new_session=True)

        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            if any(p.poll() is not None for p in workers.values()):
                raise RuntimeError(f"startup worker exited; check {args.log_dir}")
            publish_cmd(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.05)
            pubs = node.get_publishers_info_by_topic("/kenny/drive/cmd_vel")
            if (latest_scan[0] and latest_odom[0] and drive.service_is_ready()
                    and len(pubs) == 1 and pubs[0].node_name == "collision_monitor"):
                break
        else:
            raise RuntimeError(f"startup timed out; check {args.log_dir}")

        for _ in range(6):
            publish_cmd(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.05)

        enabled = True
        call_enable(True)

        state = "FORWARD"
        state_started = time.monotonic()
        turn_dir = 1.0
        turn_target_rad = math.radians(90.0)
        turn_accum = 0.0
        prev_yaw = odom_yaw(latest_odom[0][1])
        clear_dist = max(CLEAR_DIST, args.trigger + 0.20)
        end_time = time.monotonic() + args.seconds
        last_log = 0.0

        while time.monotonic() < end_time:
            tick_start = time.monotonic()
            rclpy.spin_once(node, timeout_sec=0.02)
            if any(p.poll() is not None for p in workers.values()):
                raise RuntimeError("worker process exited during run")
            if not latest_scan[0] or tick_start - latest_scan[0][0] > 0.35:
                publish_cmd(0.0, 0.0)
                raise RuntimeError("LiDAR scan became stale")

            scan = latest_scan[0][1]
            front, left, right, rear = sector_clearance(
                scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max,
            )
            cur_yaw = odom_yaw(latest_odom[0][1])
            dyaw = wrap_angle(cur_yaw - prev_yaw)
            prev_yaw = cur_yaw

            if state == "FORWARD":
                if front < args.near:
                    best_ang, _ = best_open_heading(
                        scan.ranges, scan.angle_min, scan.angle_increment,
                        scan.range_min, scan.range_max, min_angle_deg=45.0,
                    )
                    turn_dir = 1.0 if best_ang >= 0.0 else -1.0
                    turn_target_rad = max(math.radians(45.0), abs(best_ang))
                    turn_accum = 0.0
                    state_started = tick_start
                    state = "REVERSE" if rear > REAR_SAFE_DIST else "TURN_OPEN"
                elif front < args.trigger:
                    best_ang, _ = best_open_heading(
                        scan.ranges, scan.angle_min, scan.angle_increment,
                        scan.range_min, scan.range_max, min_angle_deg=30.0,
                    )
                    turn_dir = 1.0 if best_ang >= 0.0 else -1.0
                    turn_target_rad = max(math.radians(30.0), abs(best_ang))
                    turn_accum = 0.0
                    state_started = tick_start
                    state = "TURN_LEFT" if turn_dir > 0 else "TURN_RIGHT"
            elif state == "REVERSE":
                if rear <= REAR_SAFE_DIST or front >= args.near + 0.20 or (tick_start - state_started) >= REVERSE_MAX_S:
                    # Re-scan after backing up to pick the clearest obstacle-free direction.
                    best_ang, _ = best_open_heading(
                        scan.ranges, scan.angle_min, scan.angle_increment,
                        scan.range_min, scan.range_max, min_angle_deg=45.0,
                    )
                    turn_dir = 1.0 if best_ang >= 0.0 else -1.0
                    turn_target_rad = max(math.radians(45.0), abs(best_ang))
                    turn_accum = 0.0
                    state_started = tick_start
                    state = "TURN_OPEN"
            elif state == "TURN_OPEN":
                turn_accum += abs(dyaw)
                if (turn_accum >= turn_target_rad * 0.85 and front > clear_dist) or (
                        front > clear_dist + 0.40 and turn_accum >= math.radians(35.0)) or (
                        (tick_start - state_started) >= TURN_OPEN_MAX_S and front > args.trigger):
                    state_started = tick_start
                    state = "FORWARD"
            else:  # TURN_LEFT / TURN_RIGHT
                turn_accum += abs(dyaw)
                if front < args.near and rear > REAR_SAFE_DIST:
                    turn_accum = 0.0
                    state_started = tick_start
                    state = "REVERSE"
                elif front > clear_dist:
                    state_started = tick_start
                    state = "FORWARD"

            if state == "FORWARD":
                # Differential curve avoidance:
                #   < 0.52 m side wall -> tight pivot (0% / 100%) or spin in place
                #   < 0.75 m side wall -> gentle curve (60% / 100%)
                if left < 0.52 and right > left + 0.08:
                    vx, wz = 0.0, -TURN_SPEED
                elif right < 0.52 and left > right + 0.08:
                    vx, wz = 0.0, TURN_SPEED
                elif left < 0.75 and right > left + 0.08:
                    # Gentle right curve (100% left / 60% right)
                    vx, wz = FORWARD_SPEED * 0.80, -(FORWARD_SPEED * 0.40) / 0.235
                elif right < 0.75 and left > right + 0.08:
                    # Gentle left curve (60% left / 100% right)
                    vx, wz = FORWARD_SPEED * 0.80, (FORWARD_SPEED * 0.40) / 0.235
                else:
                    vx, wz = FORWARD_SPEED, 0.0
            elif state == "REVERSE":
                vx, wz = REVERSE_SPEED, turn_dir * 1.25
            elif state == "TURN_OPEN":
                vx, wz = 0.0, turn_dir * TURN_SPEED
            elif state == "TURN_LEFT":
                vx, wz = 0.0, TURN_SPEED
            else:
                vx, wz = 0.0, -TURN_SPEED

            publish_cmd(vx, wz)
            if tick_start - last_log >= 0.5:
                extra = (f"  turned={math.degrees(turn_accum):.0f}/{math.degrees(turn_target_rad):.0f}deg"
                         if state == "TURN_OPEN" else "")
                print(f"[{state:10s}] F={front:.2f}m L={left:.2f}m R={right:.2f}m B={rear:.2f}m  "
                      f"cmd=({vx:+.2f}, {wz:+.2f}){extra}", flush=True)
                last_log = tick_start
            time.sleep(max(0.0, tick_start + 0.05 - time.monotonic()))

        publish_cmd(0.0, 0.0)
        call_enable(False)
        enabled = False
        print("AUTONOMOUS AVOIDANCE RUN COMPLETED CLEANLY.", flush=True)
    except KeyboardInterrupt:
        print("\nStopped by operator.", flush=True)
    finally:
        publish_cmd(0.0, 0.0)
        if enabled and drive.service_is_ready():
            try:
                call_enable(False)
            except Exception:
                pass
        stop_processes(workers)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
