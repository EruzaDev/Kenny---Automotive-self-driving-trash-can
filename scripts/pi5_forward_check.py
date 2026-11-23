"""Observe a manual straight push toward a target; never publishes commands."""
import argparse
from collections import deque
import math
from statistics import median
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def zero_angle_range(scan):
    ranges = [
        distance for i, distance in enumerate(scan.ranges)
        if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max
        and abs(math.remainder(scan.angle_min + i * scan.angle_increment, math.tau)) <= math.radians(3)
    ]
    return median(ranges) if ranges else None


def check(node, seconds):
    scans, poses = deque(maxlen=5), deque(maxlen=5)

    def receive_scan(msg):
        if msg.header.frame_id == "laser_frame":
            scans.append((time.monotonic(), zero_angle_range(msg)))

    def receive_odom(msg):
        if msg.header.frame_id == "odom" and msg.child_frame_id == "base_link":
            p = msg.pose.pose
            poses.append((time.monotonic(), p.position.x, p.position.y,
                          2 * math.atan2(p.orientation.z, p.orientation.w)))

    node.create_subscription(LaserScan, "/scan", receive_scan, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom", receive_odom, 10)

    def sample():
        now = time.monotonic()
        if (len(scans) < 5 or len(poses) < 5
                or now - min(scans[0][0], poses[0][0]) > 1
                or any(distance is None for _, distance in scans)):
            return None
        _, x, y, yaw = poses[-1]
        return x, y, yaw, median(distance for _, distance in scans)

    deadline = time.monotonic() + 12
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        baseline = sample()
        if baseline is not None:
            break
    else:
        print("No fresh zero-angle range and odometry baseline.", flush=True)
        return 1

    x, y, yaw, distance = baseline
    print(f"READY: zero-angle baseline {distance:.2f} m. With motor power disconnected, "
          "push straight toward the target about 20 cm, then stop.", flush=True)
    deadline = time.monotonic() + seconds
    last = baseline
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.monotonic()
        if now - poses[-1][0] > 1.0:
            print("Check stopped: /odom became stale. The last pose cannot establish motion.", flush=True)
            return 1
        if now - scans[-1][0] > 1.0:
            print("Check stopped: /scan became stale.", flush=True)
            return 1
        current = sample()
        if current is None:
            continue
        last = current
        dx, dy = last[0] - x, last[1] - y
        forward = dx * math.cos(yaw) + dy * math.sin(yaw)
        lateral = -dx * math.sin(yaw) + dy * math.cos(yaw)
        turn = math.remainder(last[2] - yaw, math.tau)
        approach = distance - last[3]
        if (forward >= 0.12 and approach >= 0.10 and abs(lateral) <= 0.05
                and abs(turn) <= math.radians(8) and abs(forward - approach) <= 0.08):
            print(f"PASS: odometry forward {forward:+.2f} m, zero-angle range "
                  f"{last[3] - distance:+.2f} m, yaw {math.degrees(turn):+.1f}°.", flush=True)
            return 0

    print(f"Inconclusive: final odometry delta ({last[0] - x:+.2f}, {last[1] - y:+.2f}) m; "
          f"zero-angle range delta {last[3] - distance:+.2f} m.", flush=True)
    return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=90, help="Seconds to watch after baseline")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    rclpy.init(args=[])
    node = rclpy.create_node("kenny_forward_check")
    try:
        return check(node, args.seconds)
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
