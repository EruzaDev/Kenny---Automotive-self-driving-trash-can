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


MAX_LINEAR = 0.08
MAX_ANGULAR = 0.25
MIN_WHEEL_RPM = 1
MAX_WHEEL_RPM = math.floor(MAX_LINEAR * 60 / (math.tau * WHEEL_RADIUS))
DEFAULT_WHEEL_RPM = 12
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


def joystick_command(x, y, wheel_rpm=DEFAULT_WHEEL_RPM):
    if not all(type(v) in (float, int) and math.isfinite(v) and -1 <= v <= 1 for v in (x, y)):
        raise ValueError("joystick coordinates must be finite and within [-1, 1]")
    limit = valid_wheel_rpm(wheel_rpm) * math.tau * WHEEL_RADIUS / 60
    # Scale partial stick travel, then keep both wheel targets within the
    # limit when combining forward and turn. Preserve curvature at saturation.
    linear = max(0., -y) * limit
    angular = -x * min(MAX_ANGULAR, 2 * limit / TRACK_WIDTH)
    peak = abs(linear) + abs(angular) * TRACK_WIDTH / 2
    scale = min(1., limit / peak) if peak else 1.
    return linear * scale, angular * scale


class State:
    def __init__(self, node):
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from rcl_interfaces.srv import SetParametersAtomically
        from sensor_msgs.msg import Image, Imu, JointState, LaserScan
        from std_srvs.srv import SetBool

        self.node = node
        self.lock = threading.RLock()
        self.token = secrets.token_urlsafe(32)
        self.armed = False
        self.arm_pending = False
        self.arm_cancelled = False
        self.wheel_rpm = DEFAULT_WHEEL_RPM
        self.pwm_limit = MAX_MANUAL_PWM
        self.deadline = 0.
        self.request = (0., 0.)
        self.error = ""
        self.latest = {}
        self.frames = {}
        self.last_image = {}
        self.publisher = node.create_publisher(TwistStamped, "/cmd_vel_smoothed", 1)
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
        node.create_timer(.05, self.tick)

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
            self.arm_cancelled = self.arm_pending
            self.request = (0., 0.)
            self.deadline = 0.
            if reason:
                self.error = reason
            if self.manual_client.service_is_ready():
                self.manual_client.call_async(SetParametersAtomically.Request())
            elif self.enable_client.service_is_ready():
                self.enable_client.call_async(SetBool.Request(data=False))

    def arm(self, wheel_rpm, pwm_limit):
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParametersAtomically

        wheel_rpm = valid_wheel_rpm(wheel_rpm)
        pwm_limit = valid_manual_pwm(pwm_limit)
        with self.lock:
            if self.armed or self.arm_pending:
                raise ValueError("STOP before arming again")
            if not self.fresh("lidar", .35) or not self.fresh("odom", .35):
                raise ValueError("fresh LiDAR and wheel odometry required")
            if not self.fresh("boards", .35):
                raise ValueError("fresh motor-controller diagnostics required")
            boards = self.latest["boards"][1]
            if len(boards) != 2 or any(
                int(board.get(key, "1")) != 0
                for board in boards.values()
                for key in ("armed", "pwm0", "pwm1", "errors0", "errors1")
            ):
                raise ValueError("motor controllers must be disarmed, at zero PWM and error-free")
            if not self.input_available():
                raise ValueError("another publisher owns cmd_vel_smoothed; stop Nav2 first")
            if not self.manual_client.service_is_ready():
                raise ValueError("PWM-capable guarded drive bridge unavailable")
            param = Parameter(name="pwm_limit", value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=pwm_limit))
            request = self.manual_client.call_async(SetParametersAtomically.Request(parameters=[param]))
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
            if self.armed and time.monotonic() > self.deadline:
                self.disarm("joystick heartbeat lost; disarmed")
            if self.armed and (not self.fresh("lidar", .35) or not self.fresh("odom", .35)):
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
            return {"armed": self.armed, "arm_pending": self.arm_pending,
                    "wheel_rpm": self.wheel_rpm, "pwm_limit": self.pwm_limit, "error": self.error,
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
                self.respond(200, json.dumps([
                    {"id": name, "label": info["label"]} for name, info in saved_maps().items()
                ]).encode(), "application/json")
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
                    state.arm(data["wheel_rpm"], data["pwm_limit"])
                elif path == "/api/drive":
                    state.drive(data["x"], data["y"])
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
