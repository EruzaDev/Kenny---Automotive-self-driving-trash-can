"""Local ROS 2 sensor debugger and dead-man joystick for Kenny.

The web server owns no serial ports. Motion requires an independently running
Collision Monitor and the guarded pi5_nav2_drive bridge. Bind to loopback only.
"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import secrets
import threading
import time
from urllib.parse import urlsplit

if __package__:
    from .pi5_drive_dry_run import TRACK_WIDTH, WHEEL_RADIUS
    from .pi5_nav2_drive import MAX_MANUAL_PWM, valid_manual_pwm
else:
    from pi5_drive_dry_run import TRACK_WIDTH, WHEEL_RADIUS
    from pi5_nav2_drive import MAX_MANUAL_PWM, valid_manual_pwm


MAX_LINEAR = 0.755
MAX_ANGULAR = 6.45
MIN_WHEEL_RPM = 1
MAX_WHEEL_RPM = math.floor(MAX_LINEAR * 60 / (math.tau * WHEEL_RADIUS))
DEFAULT_WHEEL_RPM = 25
DEADMAN_SECONDS = 0.25
ASSET = Path(__file__).resolve().parents[1] / "web" / "pi5_debugger.html"
ARTIFACTS = Path(__file__).resolve().parents[1] / "artifacts" / "pi5"


def saved_maps():
    """Only expose the explicitly selected local mapping artifacts."""
    candidates = {
        "earlier": ("Earlier manual map · partial, Nov 23",
                    ARTIFACTS / "manual-mapping-20261123" / "partial-map.yaml"),
    }
    baselines = sorted(ARTIFACTS.glob("manual-mapping-20261123-resumed-*/stationary-map.yaml"))
    if baselines:
        candidates["stationary"] = ("Latest stationary baseline · incomplete", baselines[-1])
    return {name: {"label": label, "yaml": path}
            for name, (label, path) in candidates.items() if path.is_file()}


def map_metadata(name):
    import cv2
    import yaml

    info = saved_maps().get(name)
    if info is None:
        raise FileNotFoundError(name)
    metadata = yaml.safe_load(info["yaml"].read_text())
    image_name = metadata["image"]
    if Path(image_name).name != image_name:
        raise ValueError("map image must be in its metadata directory")
    image = cv2.imread(str(info["yaml"].parent / image_name), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError("map image is missing or invalid")
    origin = metadata.get("origin", [0.0, 0.0, 0.0])
    return {
        "width": int(image.shape[1]),
        "height": int(image.shape[0]),
        "resolution": float(metadata.get("resolution", 0.05)),
        "origin_x": float(origin[0]),
        "origin_y": float(origin[1]),
    }


def map_image(name):
    import cv2
    import yaml

    info = saved_maps().get(name)
    if info is None:
        raise FileNotFoundError(name)
    metadata = yaml.safe_load(info["yaml"].read_text())
    image_name = metadata["image"]
    if Path(image_name).name != image_name:
        raise ValueError("map image must be in its metadata directory")
    image = cv2.imread(str(info["yaml"].parent / image_name), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError("map image is missing or invalid")
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise ValueError("could not encode map")
    return bytes(encoded)


def valid_wheel_rpm(rpm):
    if type(rpm) is not int or not MIN_WHEEL_RPM <= rpm <= MAX_WHEEL_RPM:
        raise ValueError(f"wheel RPM limit must be a whole number from {MIN_WHEEL_RPM} to {MAX_WHEEL_RPM}")
    return rpm


def _smooth_axis(v):
    """Apply a small center deadzone and gentle quadratic expo for smooth turns."""
    mag = abs(v)
    if mag < 0.05:
        return 0.0
    norm = (mag - 0.05) / 0.95
    curved = 0.45 * norm + 0.55 * norm * norm
    return math.copysign(curved, v)


def joystick_command(x, y, wheel_rpm=DEFAULT_WHEEL_RPM):
    if not all(type(v) in (float, int) and math.isfinite(v) and -1 <= v <= 1 for v in (x, y)):
        raise ValueError("joystick coordinates must be finite and within [-1, 1]")
    limit = valid_wheel_rpm(wheel_rpm) * math.tau * WHEEL_RADIUS / 60
    # Snap near-horizontal full left/right deflections to a pure in-place turn.
    if abs(x) >= 0.70 and abs(y) <= 0.22:
        y = 0.0
    sx = _smooth_axis(x)
    sy = _smooth_axis(y)
    # Scale partial stick travel, then keep both wheel targets within the
    # limit when combining forward and turn. Preserve curvature at saturation.
    linear = -sy * limit
    angular = -sx * min(MAX_ANGULAR, 2 * limit / TRACK_WIDTH)
    peak = abs(linear) + abs(angular) * TRACK_WIDTH / 2
    scale = min(1., limit / peak) if peak else 1.
    return linear * scale, angular * scale


class State:
    def __init__(self, node):
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped, TwistStamped
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rcl_interfaces.srv import SetParametersAtomically
        from sensor_msgs.msg import Image, Imu, JointState, LaserScan
        from std_srvs.srv import SetBool

        self.node = node
        self.lock = threading.RLock()
        self.token = secrets.token_urlsafe(32)
        self.armed = False
        self.force_armed = False
        self.arm_pending = False
        self.arm_cancelled = False
        self.wheel_rpm = DEFAULT_WHEEL_RPM
        self.pwm_limit = MAX_MANUAL_PWM
        self.deadline = 0.
        self.request = (0., 0.)
        self.error = ""
        self.goal = None
        self.navigating = False
        self.nav_state = "IDLE"
        self.nav_info = {}
        self.nav_cmd = (0., 0.)
        self.nav_deadline = 0.
        self.turn180_done = False
        self.turn180_accum = 0.
        self.turn180_prev_yaw = None
        self.turn180_dir = 1.
        self.turn360_active = False
        self.turn360_accum = 0.
        self.turn360_prev_yaw = None
        self.turn360_dir = 1.
        self.turn360_arc_sign = 1.
        self.turn360_last_spin = 0.
        self.spin_last_ok = 0.
        self.spin_nudge_sign = 1.
        self.latest = {}
        self.frames = {}
        self.last_image = {}
        self.publisher = node.create_publisher(TwistStamped, "/cmd_vel_smoothed", 1)
        self.goal_publisher = node.create_publisher(PoseStamped, "/goal_pose", 1)
        self.enable_client = node.create_client(SetBool, "/kenny/drive/enable")
        self.manual_client = node.create_client(SetParametersAtomically, "/kenny/drive/manual_enable")
        for key, topic, kind in (
            ("lidar", "/scan", LaserScan), ("rgb", "/camera/color/image_raw", Image),
            ("depth", "/camera/depth/image_raw", Image), ("odom", "/odom", Odometry),
            ("fused", "/kenny/odom/fused_candidate", Odometry),
            ("wheels", "/kenny/drive/wheel_states", JointState),
            ("boards", "/kenny/drive/board_status", DiagnosticArray),
            ("imu", "/kenny/imu/unverified", Imu),
        ):
            qos = qos_profile_sensor_data if key in ("lidar", "rgb", "depth") else 10
            node.create_subscription(kind, topic, lambda msg, k=key: self.receive(k, msg), qos)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/map", self.receive_map, map_qos)
        node.create_timer(.05, self.tick)

    def receive_map(self, msg):
        now = time.monotonic()
        try:
            import cv2
            import numpy as np
            w, h = int(msg.info.width), int(msg.info.height)
            if w < 1 or h < 1 or len(msg.data) != w * h:
                return
            cells = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
            # Flip vertically so row 0 is north (+y) just like saved PGM maps.
            img = np.full((h, w), 120, dtype=np.uint8)
            img[(cells >= 0) & (cells < 20)] = 245
            img[cells >= 20] = 20
            ok, encoded = cv2.imencode(".png", img[::-1])
            if not ok:
                return
            meta = {
                "width": w, "height": h,
                "resolution": float(msg.info.resolution),
                "origin_x": float(msg.info.origin.position.x),
                "origin_y": float(msg.info.origin.position.y),
            }
            with self.lock:
                self.frames["live_map"] = bytes(encoded)
                self.latest["live_map"] = (now, meta)
        except Exception as exc:
            with self.lock:
                self.error = f"live map view: {exc}"

    def set_goal(self, x, y, yaw=0.0, source="map"):
        from geometry_msgs.msg import PoseStamped
        if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError("goal coordinates must be finite numbers")
        msg = PoseStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_publisher.publish(msg)
        with self.lock:
            self.goal = {"x": round(float(x), 3), "y": round(float(y), 3),
                         "yaw": round(math.degrees(yaw), 1), "source": str(source)}

    def clear_goal(self):
        with self.lock:
            self.goal = None
            if self.navigating:
                self.disarm("Goal cleared; stopped")

    def _lidar_sectors(self):
        item = self.latest.get("lidar")
        if not item:
            return (0.0, 0.0, 0.0, 0.0, 0.0)
        lidar = item[1]
        front, look_cone, left, right, rear = [], [], [], [], []
        for i, r in enumerate(lidar["ranges"]):
            if r is None:
                continue
            deg = ((math.degrees(lidar["angle_min"] + i * lidar["angle_increment"]) + 180.0) % 360.0) - 180.0
            if -25.0 <= deg <= 25.0:
                look_cone.append(r)
            if -40.0 <= deg <= 40.0:
                front.append(r)
            elif 40.0 < deg <= 135.0:
                left.append(r)
            elif -135.0 <= deg < -40.0:
                right.append(r)
            else:
                rear.append(r)

        def rmin(vals):
            if not vals:
                return 8.0
            vals.sort()
            return vals[min(2, len(vals) - 1)]

        return rmin(front), rmin(left), rmin(right), rmin(rear), rmin(look_cone)

    def start_goal_nav(self, seconds=35.0):
        with self.lock:
            if not self.goal:
                raise ValueError("drop a goal pin on the map first")
        self.arm(60, MAX_MANUAL_PWM, force=True)
        with self.lock:
            now = time.monotonic()
            self.navigating = True
            self.nav_state = "FORWARD"
            self.nav_deadline = now + max(5.0, min(60.0, float(seconds)))
            self.turn180_done = False
            self.turn180_accum = 0.0
            self.turn180_prev_yaw = None
            self.turn180_dir = 1.0
            self.spin_last_ok = now
            self.error = f"Navigating to ({self.goal['x']:.2f}, {self.goal['y']:.2f})"

    def _in_place_spin(self, now, direction, front, rear, gyro_z):
        """Pure in-place spin (vx=0, wz=±2.40) with brief MPU-triggered unstick pulse."""
        if abs(gyro_z) >= 2.5:
            self.spin_last_ok = now
            return (0.0, direction * 2.40)
        stalled_for = now - self.spin_last_ok
        if stalled_for > 1.3:
            if stalled_for < 1.7:
                # Brief 0.4 s unstick nudge when tyres bind on a tile ridge.
                nudge = 0.16 * self.spin_nudge_sign
                if nudge > 0 and front < 0.55:
                    nudge = -0.16 if rear > 0.50 else 0.0
                elif nudge < 0 and rear < 0.50:
                    nudge = 0.16 if front > 0.55 else 0.0
                return (nudge, direction * 1.60)
            self.spin_nudge_sign *= -1.0
            self.spin_last_ok = now
        return (0.0, direction * 2.40)

    def start_turn_360(self, direction=1.0, seconds=60.0):
        self.arm(120, MAX_MANUAL_PWM, force=True)
        with self.lock:
            now = time.monotonic()
            self.navigating = True
            self.turn360_active = True
            self.nav_state = "TURN_360"
            self.nav_deadline = now + max(10.0, min(90.0, float(seconds)))
            self.turn360_accum = 0.0
            self.turn360_prev_yaw = None
            self.turn360_dir = 1.0 if float(direction) >= 0 else -1.0
            self.turn360_arc_sign = 1.0
            self.turn360_last_spin = now
            self.spin_last_ok = now
            self.error = "Executing 360° MPU-validated turn"

    def _compute_turn360_cmd(self, now):
        if now > self.nav_deadline:
            self.disarm(f"360° turn timed out at {math.degrees(self.turn360_accum):.0f}° (MPU)")
            return (0.0, 0.0)
        if not self.fresh("odom", 0.35) or not self.fresh("lidar", 0.35):
            self.disarm("LiDAR or odometry stale during 360° turn")
            return (0.0, 0.0)
        use_mpu = self.fresh("fused", 0.50) and self.fresh("imu", 0.50)
        pose = self.latest["fused"][1] if use_mpu else self.latest["odom"][1]
        cur_yaw = math.radians(pose["yaw"])
        gyro_z = self.latest["imu"][1]["gyro_dps"][2] if self.fresh("imu", 0.50) else 0.0
        if self.turn360_prev_yaw is None:
            self.turn360_prev_yaw = cur_yaw
        dyaw = (cur_yaw - self.turn360_prev_yaw + math.pi) % math.tau - math.pi
        self.turn360_prev_yaw = cur_yaw
        # Only accumulate rotation in the commanded direction (ignores vibration).
        if dyaw * self.turn360_dir > 0:
            self.turn360_accum += abs(dyaw)
        if abs(gyro_z) >= 2.5:
            self.turn360_last_spin = now
        front, left, right, rear, look_clear = self._lidar_sectors()
        deg_done = round(math.degrees(self.turn360_accum), 1)
        self.nav_info = {
            "source": "MPU+EKF" if use_mpu else "wheel-odom",
            "dist_m": 0.0,
            "err_deg": round(360.0 - deg_done, 1),
            "gyro_z_dps": round(gyro_z, 1),
            "look_clear_m": round(look_clear, 2),
            "turn360_deg": deg_done,
        }
        if self.turn360_accum >= math.radians(355.0):
            self.disarm(f"360° in-place turn complete! ({deg_done:.0f}° validated by {self.nav_info['source']})")
            return (0.0, 0.0)
        return self._in_place_spin(now, self.turn360_dir, front, rear, gyro_z)

    def _compute_nav_cmd(self, now):
        if self.turn360_active:
            return self._compute_turn360_cmd(now)
        if not self.goal or now > self.nav_deadline:
            self.disarm("Goal navigation timed out")
            return (0.0, 0.0)
        if not self.fresh("odom", 0.35) or not self.fresh("lidar", 0.35):
            self.disarm("LiDAR or odometry stale during navigation")
            return (0.0, 0.0)
        # Prefer MPU-fused pose (/kenny/odom/fused_candidate) so skid-steer wheel
        # slip never causes under-turning; fall back to /odom only if stale.
        use_mpu = self.fresh("fused", 0.50) and self.fresh("imu", 0.50)
        pose = self.latest["fused"][1] if use_mpu else self.latest["odom"][1]
        dx = self.goal["x"] - pose["x"]
        dy = self.goal["y"] - pose["y"]
        dist = math.hypot(dx, dy)
        front, left, right, rear, look_clear = self._lidar_sectors()
        target_yaw = math.atan2(dy, dx)
        cur_yaw = math.radians(pose["yaw"])
        err = (target_yaw - cur_yaw + math.pi) % math.tau - math.pi
        gyro_z = self.latest["imu"][1]["gyro_dps"][2] if self.fresh("imu", 0.50) else 0.0
        self.nav_info = {
            "source": "MPU+EKF" if use_mpu else "wheel-odom",
            "dist_m": round(dist, 2),
            "err_deg": round(math.degrees(err), 1),
            "gyro_z_dps": round(gyro_z, 1),
            "look_clear_m": round(look_clear, 2),
            "turn180_deg": round(math.degrees(self.turn180_accum), 1),
            "turn180_done": self.turn180_done,
        }

        # Close to goal (< 0.45 m): execute a 180-deg turn validated by MPU,
        # then finish pulling into the exact goal spot.
        if not self.turn180_done and dist < 0.45:
            self.nav_state = "ARRIVAL_TURN_180"
            if self.turn180_prev_yaw is None:
                self.turn180_prev_yaw = cur_yaw
                self.turn180_accum = 0.0
                self.turn180_dir = 1.0 if left >= right else -1.0
            dyaw = (cur_yaw - self.turn180_prev_yaw + math.pi) % math.tau - math.pi
            self.turn180_prev_yaw = cur_yaw
            self.turn180_accum += abs(dyaw)
            self.nav_info["turn180_deg"] = round(math.degrees(self.turn180_accum), 1)
            if self.turn180_accum >= math.radians(170.0):
                self.turn180_done = True
                self.nav_state = "FINAL_APPROACH"
            else:
                return self._in_place_spin(now, self.turn180_dir, front, rear, gyro_z)

        if self.turn180_done:
            if dist < 0.28:
                self.disarm(f"Goal reached! 180° MPU validated ({self.goal['x']:.2f}, {self.goal['y']:.2f})")
                return (0.0, 0.0)
            self.nav_state = "FINAL_APPROACH"
            rear_yaw = cur_yaw + math.pi
            rear_err = (target_yaw - rear_yaw + math.pi) % math.tau - math.pi
            if abs(rear_err) < math.radians(45.0) and rear > 0.45 and dist < 0.70:
                # Back smoothly into the goal (+rear_err rotates the rear CCW toward goal).
                wz = max(-0.55, min(0.55, 1.0 * rear_err))
                return (-0.12, wz)
            if front < 0.50:
                self.disarm(f"Goal reached! 180° MPU validated ({self.goal['x']:.2f}, {self.goal['y']:.2f})")
                return (0.0, 0.0)
            wz = max(-0.90, min(0.90, 1.4 * err))
            return (0.12, wz)

        if self.nav_state == "REVERSE":
            if rear < 0.45 or front >= 0.78:
                self.nav_state = "TURN_TO_GOAL"
            else:
                rev_wz = 1.25 if (err > 0 if abs(err) > 0.2 else left >= right) else -1.25
                return (-0.15, rev_wz)

        # Zero-stall pivot-arc turning:
        # On 4WD rubber tyres + textured tiles, reversing the inner wheel at low
        # RPM causes skid-steer stall. Setting vx=±0.15, wz=±1.25 drives the outer
        # side at ~71 RPM while keeping the inner side inside the 1.5 RPM deadband
        # (~0.75 RPM -> 0 PWM), producing a tight, zero-stall 23 cm arc.
        if front < 0.65:
            if rear > 0.55:
                self.nav_state = "REVERSE"
                rev_wz = 1.25 if (err > 0 if abs(err) > 0.2 else left >= right) else -1.25
                return (-0.15, rev_wz)
            self.nav_state = "DODGE"
            return (0.15, 1.25 if left >= right else -1.25)

        # Rotate in place whenever the goal is outside the 70° front viewing cone
        # (|err| > 35°), and transition to smooth forward curving once within ±25°.
        turn_thresh = math.radians(25.0) if self.nav_state == "TURN_TO_GOAL" else math.radians(35.0)
        if abs(err) > turn_thresh:
            self.nav_state = "TURN_TO_GOAL"
            return self._in_place_spin(now, 1.0 if err > 0 else -1.0, front, rear, gyro_z)

        # Validate where Kenny is looking with the live LiDAR forward cone (+/-25 deg).
        required_clear = min(0.75, max(0.45, dist - 0.10))
        if look_clear < required_clear or front < 0.70:
            self.nav_state = "LIDAR_DODGE"
            return (0.15, 1.25 if left >= right else -1.25)

        if left < 0.50 and right > left + 0.08:
            self.nav_state = "DODGE_RIGHT"
            return (0.15, -1.15)
        if right < 0.50 and left > right + 0.08:
            self.nav_state = "DODGE_LEFT"
            return (0.15, 1.15)

        self.nav_state = "FORWARD"
        # Smooth approach deceleration near the goal + MPU gyro-damped steering.
        speed = 0.16 if dist > 0.55 else max(0.08, 0.16 * (dist / 0.55))
        gyro_rad = math.radians(gyro_z)
        wz = max(-1.15, min(1.15, 1.5 * err - 0.15 * gyro_rad))
        return (speed, wz)

    def receive(self, key, msg):
        now = time.monotonic()
        if key in ("rgb", "depth"):
            # Decode at most five frames/s per stream; never hold the state lock
            # while converting a full-sized camera frame.
            if now - self.last_image.get(key, 0) < .2:
                return
            self.last_image[key] = now
            try:
                from cv_bridge import CvBridge
                import cv2
                import numpy as np
                array = CvBridge().imgmsg_to_cv2(msg, desired_encoding="bgr8" if key == "rgb" else "passthrough")
                if key == "depth":
                    values = array.astype(np.float32)
                    if msg.encoding == "16UC1":
                        values *= .001  # millimeters -> meters
                    valid = np.isfinite(values) & (values > 0)
                    normalized = np.uint8(np.clip(values / 4., 0, 1) * 255)
                    array = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
                    array[~valid] = 0
                ok, encoded = cv2.imencode(".jpg", array, [cv2.IMWRITE_JPEG_QUALITY, 72])
                if not ok:
                    raise ValueError("JPEG encoding failed")
                with self.lock:
                    self.frames[key] = bytes(encoded)
                    self.latest[key] = (now, {"width": msg.width, "height": msg.height})
            except Exception as exc:
                with self.lock:
                    self.error = f"{key} view: {exc}"
            return
        if key == "lidar":
            ranges = [round(v, 2) if math.isfinite(v) and msg.range_min <= v <= msg.range_max else None
                      for v in msg.ranges]
            data = {"angle_min": msg.angle_min, "angle_increment": msg.angle_increment,
                    "ranges": ranges, "range_max": msg.range_max,
                    "nearest": min((v for v in ranges if v is not None), default=None)}
        elif key in ("odom", "fused"):
            p = msg.pose.pose
            data = {"x": round(p.position.x, 3), "y": round(p.position.y, 3),
                    "yaw": round(math.degrees(2 * math.atan2(p.orientation.z, p.orientation.w)), 1)}
        elif key == "wheels":
            data = {"names": list(msg.name), "rpm": [round(v * 60 / math.tau, 1) for v in msg.velocity]}
        elif key == "imu":
            data = {"frame": msg.header.frame_id,
                    "gyro_dps": [round(math.degrees(v), 2) for v in
                                 (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)],
                    "accel_mps2": [round(v, 2) for v in
                                   (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)]}
        else:
            data = {item.hardware_id: {"state": item.message,
                    **{value.key: value.value for value in item.values}} for item in msg.status}
        with self.lock:
            self.latest[key] = (now, data)

    def fresh(self, key, seconds):
        item = self.latest.get(key)
        return item is not None and time.monotonic() - item[0] < seconds

    def input_available(self):
        # The web app must be the only publisher at the monitor input; Nav2's
        # velocity smoother and a manual joystick must never compete.
        publishers = self.node.get_publishers_info_by_topic("/cmd_vel_smoothed")
        return len(publishers) == 1 and publishers[0].node_name == self.node.get_name()

    def disarm(self, reason=""):
        from rcl_interfaces.srv import SetParametersAtomically
        from std_srvs.srv import SetBool
        with self.lock:
            self.armed = False
            self.force_armed = False
            self.navigating = False
            self.turn360_active = False
            self.nav_state = "IDLE"
            self.nav_cmd = (0., 0.)
            self.arm_cancelled = self.arm_pending
            self.request = (0., 0.)
            self.deadline = 0.
            if reason:
                self.error = reason
            if self.manual_client.service_is_ready():
                self.manual_client.call_async(SetParametersAtomically.Request())
            elif self.enable_client.service_is_ready():
                self.enable_client.call_async(SetBool.Request(data=False))

    def arm(self, wheel_rpm, pwm_limit, force=False):
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParametersAtomically

        wheel_rpm = valid_wheel_rpm(wheel_rpm)
        pwm_limit = valid_manual_pwm(pwm_limit)
        with self.lock:
            if self.armed or self.arm_pending:
                raise ValueError("STOP before arming again")
            if not self.fresh("odom", .35):
                raise ValueError("fresh wheel odometry required")
            if not force and not self.fresh("lidar", .35):
                raise ValueError("fresh LiDAR and wheel odometry required")
            if not self.fresh("boards", .35):
                raise ValueError("fresh motor-controller diagnostics required")
            boards = self.latest["boards"][1]
            if len(boards) != 2 or any(
                int(board.get(key, "1")) != 0
                for board in boards.values()
                for key in ("armed", "pwm0", "pwm1")
            ):
                raise ValueError("motor controllers must be disarmed and at zero PWM")
            if not self.input_available():
                raise ValueError("another publisher owns cmd_vel_smoothed; stop Nav2 first")
            if not self.manual_client.service_is_ready():
                raise ValueError("PWM-capable guarded drive bridge unavailable")
            params = [Parameter(name="pwm_limit", value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=pwm_limit))]
            if force:
                params.append(Parameter(name="force", value=ParameterValue(
                    type=ParameterType.PARAMETER_BOOL, bool_value=True)))
            request = self.manual_client.call_async(SetParametersAtomically.Request(parameters=params))
            self.arm_pending = True
            self.arm_cancelled = False
        try:
            finished = threading.Event()
            request.add_done_callback(lambda _: finished.set())
            if not finished.wait(2):
                self.disarm("drive enable timed out")
                raise ValueError("drive enable timed out")
            result = request.result().result
            with self.lock:
                if self.arm_cancelled:
                    self.disarm("Arm cancelled by STOP")
                    raise ValueError("Arm cancelled by STOP")
                if not result.successful:
                    raise ValueError(result.reason)
                self.wheel_rpm = wheel_rpm
                self.pwm_limit = pwm_limit
                self.armed = True
                self.force_armed = bool(force)
                self.deadline = time.monotonic() + DEADMAN_SECONDS
                self.error = ""
        finally:
            with self.lock:
                self.arm_pending = False

    def drive(self, x, y):
        with self.lock:
            if not self.armed:
                raise ValueError("drive is disarmed")
            self.request = joystick_command(x, y, self.wheel_rpm)
            self.deadline = time.monotonic() + DEADMAN_SECONDS

    def tick(self):
        from geometry_msgs.msg import TwistStamped
        with self.lock:
            now = time.monotonic()
            if self.armed and self.navigating:
                self.deadline = now + DEADMAN_SECONDS
                target_vx, target_wz = self._compute_nav_cmd(now)
                if self.armed and self.navigating:
                    # Smooth 20 Hz low-pass filter on (vx, wz) for glide transitions.
                    alpha = 0.30
                    linear = alpha * target_vx + (1.0 - alpha) * self.nav_cmd[0]
                    angular = alpha * target_wz + (1.0 - alpha) * self.nav_cmd[1]
                    self.nav_cmd = (linear, angular)
                else:
                    linear, angular = (0., 0.)
                    self.nav_cmd = (0., 0.)
            else:
                if self.armed and now > self.deadline:
                    self.disarm("joystick heartbeat lost; disarmed")
                if self.armed and (not self.fresh("odom", .35) or (not self.force_armed and not self.fresh("lidar", .35))):
                    self.disarm("sensor or odometry stale; disarmed")
                linear, angular = self.request if self.armed else (0., 0.)
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x, msg.twist.angular.z = linear, angular
        self.publisher.publish(msg)

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            return {"armed": self.armed, "force_armed": self.force_armed, "arm_pending": self.arm_pending,
                    "navigating": self.navigating, "nav_state": self.nav_state, "nav_info": self.nav_info,
                    "wheel_rpm": self.wheel_rpm, "pwm_limit": self.pwm_limit, "error": self.error,
                    "goal": self.goal,
                    "streams": {k: {"age": round(now - t, 2), **data}
                                for k, (t, data) in self.latest.items()},
                    "bridge_ready": self.manual_client.service_is_ready(),
                    "joystick_available": self.input_available()}


def handler_for(state):
    html = ASSET.read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def respond(self, code, body, mime):
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == "/":
                self.respond(200, html, "text/html; charset=utf-8")
            elif path == "/api/state":
                self.respond(200, json.dumps({"token": state.token, **state.snapshot()}).encode(), "application/json")
            elif path == "/api/maps":
                items = []
                for name, info in saved_maps().items():
                    entry = {"id": name, "label": info["label"]}
                    try:
                        entry.update(map_metadata(name))
                    except Exception:
                        pass
                    items.append(entry)
                self.respond(200, json.dumps(items).encode(), "application/json")
            elif path == "/api/live-map.png":
                with state.lock:
                    image = state.frames.get("live_map")
                self.respond(200 if image else 503, image or b"live map unavailable",
                             "image/png" if image else "text/plain")
            elif path.startswith("/api/map/") and path.endswith(".png"):
                try:
                    self.respond(200, map_image(path.removeprefix("/api/map/").removesuffix(".png")), "image/png")
                except (FileNotFoundError, ValueError, KeyError):
                    self.respond(404, b"saved map unavailable", "text/plain")
            elif path in ("/api/rgb.jpg", "/api/depth.jpg"):
                with state.lock:
                    image = state.frames.get("rgb" if "rgb" in path else "depth")
                self.respond(200 if image else 503, image or b"camera not available", "image/jpeg" if image else "text/plain")
            else:
                self.respond(404, b"not found", "text/plain")

        def do_POST(self):
            if self.headers.get("Origin") != f"http://{self.headers.get('Host')}" or self.headers.get("X-Kenny-Token") != state.token:
                self.respond(403, b"forbidden", "text/plain")
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 <= size <= 512 or self.headers.get("Content-Type") != "application/json":
                    raise ValueError("invalid request")
                data = json.loads(self.rfile.read(size))
                path = urlsplit(self.path).path
                if path == "/api/stop":
                    state.disarm("Stopped by operator")
                elif path == "/api/arm":
                    if "force" in data:
                        state.arm(data["wheel_rpm"], data["pwm_limit"], bool(data["force"]))
                    else:
                        state.arm(data["wheel_rpm"], data["pwm_limit"])
                elif path == "/api/drive":
                    state.drive(data["x"], data["y"])
                elif path == "/api/goal":
                    state.set_goal(data["x"], data["y"], data.get("yaw", 0.0), data.get("source", "map"))
                elif path == "/api/goal/go":
                    state.start_goal_nav(data.get("seconds", 35.0))
                elif path == "/api/turn360":
                    state.start_turn_360(data.get("direction", 1.0), data.get("seconds", 30.0))
                elif path == "/api/goal/clear":
                    state.clear_goal()
                else:
                    self.respond(404, b"not found", "text/plain")
                    return
                self.respond(200, b'{"ok":true}', "application/json")
            except (KeyError, ValueError, TypeError) as exc:
                self.respond(400, json.dumps({"error": str(exc)}).encode(), "application/json")

    return Handler


def main():
    import rclpy

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("kenny_web_debugger")
    state = State(node)
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler_for(state))
    print(f"Kenny debugger: http://127.0.0.1:{args.port}/ (local only, starts disarmed)", flush=True)
    try:
        server.serve_forever(poll_interval=.1)
    except KeyboardInterrupt:
        pass
    finally:
        state.disarm("server stopped")
        server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
