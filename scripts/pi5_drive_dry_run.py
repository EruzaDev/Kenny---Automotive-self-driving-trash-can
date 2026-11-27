"""Observe Nav2 velocity commands and report projected wheel speeds; no motor I/O."""
import argparse
from dataclasses import dataclass
import math
import time


FRESH_SECONDS = {"command": 0.20, "scan": 0.35, "odometry": 0.35}
MAX_LINEAR = 0.755  # m/s (180 RPM max on 8 cm wheels).
MAX_ANGULAR = 6.45  # rad/s (lets in-place turns use full 180 RPM).
WHEEL_RADIUS = 0.04  # Provisional.
TRACK_WIDTH = 0.235  # Provisional.


@dataclass(frozen=True)
class Projection:
    mode: str
    reason: str
    linear: float = 0.0
    angular: float = 0.0
    left_rpm: float = 0.0
    right_rpm: float = 0.0


class DryRunGate:
    def __init__(self):
        self.inputs = {}
        self.request = (0.0, 0.0)
        self.enabled = False
        self.fault = None
        self.ignore_scan = False

    def mark(self, source, at, error=None, *, observed_at=None):
        if self.enabled:
            self.fault = self.missing(observed_at if observed_at is not None else at)
            if self.fault:
                self.enabled = False
        self.inputs[source] = (at, error)
        if self.enabled and error and not (source == "scan" and self.ignore_scan):
            self.enabled = False
            self.fault = f"{source}: {error}"

    def command(self, values, at, error=None, *, observed_at=None):
        # Twist order: linear xyz, angular xyz.
        vx, vy, vz, wx, wy, wz = values
        if not all(math.isfinite(v) for v in values):
            error = "non-finite velocity"
        elif max(abs(vy), abs(vz), abs(wx), abs(wy)) > 1e-6:
            error = "velocity is not differential-drive motion"
        self.mark("command", at, error, observed_at=observed_at)
        self.request = tuple(0.0 if abs(v) <= 1e-6 else v for v in (vx, wz)) if not error else (0.0, 0.0)

    def missing(self, now, *, require_command=False):
        for name, limit in FRESH_SECONDS.items():
            if name == "scan" and self.ignore_scan:
                continue
            if name not in self.inputs:
                return f"no {name} received"
            stamp, error = self.inputs[name]
            if error:
                return f"{name}: {error}"
            if not 0 <= now - stamp <= limit:
                if name == "command" and not require_command and self.request == (0.0, 0.0):
                    # A clean zero followed by silence is normal between goals.
                    continue
                return f"{name} stale"
        return None

    def set_enabled(self, enable, now):
        if not enable:
            self.enabled = False
            self.fault = None
            return True, "dry-run disabled"
        if self.enabled:
            return False, "disable before enabling again"
        reason = self.missing(now, require_command=True)
        if reason:
            return False, reason
        if any(abs(v) > 1e-6 for v in self.request):
            return False, "enable requires a fresh zero velocity command"
        self.enabled = True
        self.fault = None
        return True, "dry-run enabled; no motor connection"

    def tick(self, now):
        if self.enabled:
            reason = self.missing(now)
            if reason:
                self.fault = reason
                self.enabled = False
        if self.fault:
            return Projection("FAULT", self.fault)
        if not self.enabled:
            return Projection("DISABLED", "waiting for explicit dry-run enable")
        if self.request == (0.0, 0.0):
            return Projection("IDLE", "enabled; zero velocity")

        vx, wz = self.request
        # Scale both components together to keep the requested curvature.
        scale = max(1.0, abs(vx) / MAX_LINEAR, abs(wz) / MAX_ANGULAR)
        vx, wz = vx / scale, wz / scale
        differential = wz * TRACK_WIDTH / 2
        rpm = 60 / (math.tau * WHEEL_RADIUS)
        return Projection("ACTIVE", "clamped" if scale > 1 else "within limits",
                          vx, wz, (vx - differential) * rpm, (vx + differential) * rpm)


def main():
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from geometry_msgs.msg import Twist, TwistStamped
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_srvs.srv import SetBool

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cmd-topic", default="/cmd_vel", help="post-Collision Monitor Nav2 output")
    parser.add_argument("--stamped", action="store_true", help="subscribe to TwistStamped rather than Twist")
    args = parser.parse_args()
    gate = DryRunGate()
    rclpy.init(args=[])
    node = rclpy.create_node("kenny_drive_dry_run")
    pub = node.create_publisher(DiagnosticArray, "/kenny/dry_run/diagnostics", 10)

    def stamp_time(stamp, source, now):
        ns = stamp.sec * 10**9 + stamp.nanosec
        age = (node.get_clock().now().nanoseconds - ns) / 10**9
        if ns <= 0 or not -0.05 <= age <= FRESH_SECONDS[source]:
            return now, "invalid or stale message timestamp"
        return now - max(0.0, age), None

    def command(msg):
        twist = msg.twist if args.stamped else msg
        a, b = twist.linear, twist.angular
        now = time.monotonic()
        sampled, error = stamp_time(msg.header.stamp, "command", now) if args.stamped else (now, None)
        gate.command((a.x, a.y, a.z, b.x, b.y, b.z), sampled, error, observed_at=now)

    def scan(msg):
        now = time.monotonic()
        sampled, error = stamp_time(msg.header.stamp, "scan", now)
        if msg.header.frame_id != "laser_frame":
            error = "unexpected LiDAR frame"
        elif sum(math.isfinite(r) and msg.range_min <= r <= msg.range_max for r in msg.ranges) < 16:
            error = "too few valid LiDAR ranges"
        gate.mark("scan", sampled, error, observed_at=now)

    def odometry(msg):
        now = time.monotonic()
        sampled, error = stamp_time(msg.header.stamp, "odometry", now)
        if msg.header.frame_id != "odom" or msg.child_frame_id != "base_link":
            error = "unexpected odometry frames"
        else:
            p, q, vel = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
            if not all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w, vel.linear.x, vel.angular.z)):
                error = "non-finite odometry"
        gate.mark("odometry", sampled, error, observed_at=now)

    def enable(req, reply):
        reply.success, reply.message = gate.set_enabled(req.data, time.monotonic())
        return reply

    def report():
        output = gate.tick(time.monotonic())
        levels = {"DISABLED": DiagnosticStatus.WARN, "IDLE": DiagnosticStatus.OK,
                  "ACTIVE": DiagnosticStatus.OK, "FAULT": DiagnosticStatus.ERROR}
        fields = {
            "mode": output.mode, "hardware_output": "none",
            "projected_linear_mps": output.linear, "projected_angular_radps": output.angular,
            "projected_left_rpm": output.left_rpm, "projected_right_rpm": output.right_rpm,
        }
        status = DiagnosticStatus(
            level=levels[output.mode], name="Kenny drive dry-run", message=output.reason,
            hardware_id="dry-run/no motor device",
            values=[KeyValue(key=key, value=str(value)) for key, value in fields.items()],
        )
        message = DiagnosticArray(status=[status])
        message.header.stamp = node.get_clock().now().to_msg()
        pub.publish(message)

    node.create_subscription(TwistStamped if args.stamped else Twist, args.cmd_topic, command, 1)
    node.create_subscription(LaserScan, "/scan", scan, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom", odometry, 1)
    node.create_service(SetBool, "/kenny/dry_run/enable", enable)
    node.create_timer(0.05, report)
    node.get_logger().info("Dry-run only. No motor ports are opened and no velocity is published.")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
