"""Measure relative 2D motion from /scan alone. For commissioning, not control."""
import argparse
from dataclasses import dataclass
import math
import time

import cv2
import numpy as np


class MatchError(RuntimeError):
    """A scan pair did not give a trustworthy relative measurement."""


def transform(points, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + (x, y)


def compose(origin, offset):
    xy = transform(np.asarray([offset[:2]]), origin)[0]
    return np.array([*xy, math.remainder(origin[2] + offset[2], math.tau)])


@dataclass(frozen=True)
class Cloud:
    points: np.ndarray
    surface: np.ndarray
    normals: np.ndarray


def laser_cloud(ranges, angle_min, angle_increment, range_min, range_max):
    distances = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(len(distances))
    valid = np.isfinite(distances) & (distances >= max(0.25, range_min)) & (
        distances <= min(6.5, range_max)
    )
    points = np.column_stack((np.cos(angles), np.sin(angles))) * np.where(valid, distances, 0)[:, None]
    # Estimate normals only where adjacent valid rays appear to hit the same surface.
    steps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    chords = points[2:] - points[:-2]
    spans = np.linalg.norm(chords, axis=1)
    surface = (valid[:-2] & valid[1:-1] & valid[2:] &
               (steps[:-1] < 0.20) & (steps[1:] < 0.20) & (spans > 0.008))
    tangents = chords[surface] / spans[surface, None]
    return Cloud(
        points[valid],
        np.ascontiguousarray(points[1:-1][surface], dtype=np.float32),
        tangents[:, ::-1] * (-1, 1),
    )


def correspondences(reference, points):
    squared, indices = cv2.batchDistance(
        np.ascontiguousarray(points, dtype=np.float32), reference.surface,
        cv2.CV_32F, normType=cv2.NORM_L2SQR, K=1,
    )
    keep = squared[:, 0] < 0.22 ** 2
    if np.count_nonzero(keep) < max(45, 0.50 * len(points)):
        raise MatchError("too little scan overlap")
    points = points[keep]
    idx = indices[keep, 0]
    normals = reference.normals[idx]
    residuals = np.sum(normals * (points - reference.surface[idx]), axis=1)
    return points, normals, residuals


def register(reference, scan, initial=(0.0, 0.0, 0.0)):
    """Point-to-line ICP: return the current sensor pose in the reference sensor frame."""
    if len(reference.surface) < 60 or len(scan.points) < 60:
        raise MatchError("too few LiDAR returns")
    pose = np.array(initial, dtype=float)
    for _ in range(20):
        points, normals, residuals = correspondences(reference, transform(scan.points, pose))
        # Robust weights down-weight edges, stray returns, and moving objects.
        weights = np.sqrt(np.minimum(1.0, 0.025 / np.maximum(np.abs(residuals), 1e-6)))
        yaw_column = points[:, 0] * normals[:, 1] - points[:, 1] * normals[:, 0]
        jacobian = np.column_stack((normals, yaw_column))
        yaw_scale = max(0.5, float(np.median(np.linalg.norm(points, axis=1))))
        jacobian[:, 2] /= yaw_scale
        step, _, _, singular = np.linalg.lstsq(jacobian * weights[:, None], -residuals * weights, rcond=None)
        if singular[-1] < 0.08 * singular[0]:
            raise MatchError("room geometry does not constrain all axes")
        step[2] /= yaw_scale
        if np.linalg.norm(step[:2]) > 0.15 or abs(step[2]) > math.radians(12):
            raise MatchError("scan alignment jumped")
        pose = compose(step, pose)
        if np.linalg.norm(step) < 0.0005:
            break
    else:
        raise MatchError("scan alignment did not converge")
    _, _, residuals = correspondences(reference, transform(scan.points, pose))
    if float(np.median(np.abs(residuals))) > 0.035 or np.mean(np.abs(residuals) < 0.055) < 0.75:
        raise MatchError("scan alignment residuals are too large")
    return pose


class Tracker:
    """Track against a nearby keyframe without accumulating stationary noise per scan."""

    def __init__(self):
        self.reference = None
        self.origin = np.zeros(3)
        self.seed = np.zeros(3)

    def update(self, cloud):
        if self.reference is None:
            register(cloud, cloud)  # Check that the starting scene is observable.
            self.reference = cloud
            return self.origin.copy()
        local = register(self.reference, cloud, self.seed)
        if np.linalg.norm(local[:2] - self.seed[:2]) > 0.15 or abs(local[2] - self.seed[2]) > math.radians(12):
            raise MatchError("motion between scans was too large")
        self.seed = local
        pose = compose(self.origin, local)
        if np.linalg.norm(local[:2]) > 0.10 or abs(local[2]) > math.radians(6):
            self.origin = pose.copy()
            self.seed = np.zeros(3)
            self.reference = cloud
        return pose


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=120, help="Recording time after the baseline")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be positive and finite")

    cv2.setNumThreads(1)
    tracker = Tracker()
    rclpy.init(args=[])
    node = rclpy.create_node("kenny_lidar_reference")
    pub = node.create_publisher(PoseStamped, "/kenny/lidar_reference", 10)
    start = pose = report_pose = None
    last_valid = time.monotonic()
    last_stamp = None
    failure = "no /scan received"
    frames = rejected = 0

    def scan(message):
        nonlocal start, pose, report_pose, last_valid, last_stamp, failure, frames, rejected
        if message.header.frame_id != "laser_frame":
            failure = f"unexpected scan frame {message.header.frame_id!r}"
            return
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if last_stamp is not None and stamp <= last_stamp:
            failure = "scan timestamps did not advance"
            return
        last_stamp = stamp
        try:
            cloud = laser_cloud(message.ranges, message.angle_min, message.angle_increment,
                                message.range_min, message.range_max)
            pose = tracker.update(cloud)
        except MatchError as exc:
            rejected += 1
            failure = str(exc)
            return
        last_valid = time.monotonic()
        frames += 1
        result = PoseStamped()
        result.header.stamp = message.header.stamp
        result.header.frame_id = "lidar_start"
        result.pose.position.x, result.pose.position.y = map(float, pose[:2])
        result.pose.orientation.z = math.sin(pose[2] / 2)
        result.pose.orientation.w = math.cos(pose[2] / 2)
        pub.publish(result)
        if start is None:
            start = last_valid
            report_pose = pose
            print(f"READY: LiDAR-only baseline captured; recording for {args.seconds:g} seconds.", flush=True)
        elif (np.linalg.norm(pose[:2] - report_pose[:2]) >= 0.04 or
              abs(math.remainder(pose[2] - report_pose[2], math.tau)) >= math.radians(5)):
            report_pose = pose
            print(f"Live: X={pose[0]:+.3f} m, Y={pose[1]:+.3f} m, turn={math.degrees(pose[2]):+.2f}°", flush=True)

    node.create_subscription(LaserScan, "/scan", scan, qos_profile_sensor_data)
    deadline = time.monotonic() + 12
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.15)
            now = time.monotonic()
            if start is None:
                if now > deadline:
                    raise MatchError(f"no usable baseline: {failure}")
                continue
            if now - last_valid > 0.6:
                raise MatchError(f"scan tracking lost: {failure}; trial not valid")
            if now - start >= args.seconds:
                print(f"Final LiDAR-only: X={pose[0]:+.3f} m, Y={pose[1]:+.3f} m, "
                      f"shift={np.linalg.norm(pose[:2]):.3f} m, turn={math.degrees(pose[2]):+.2f}° "
                      f"({frames} matched, {rejected} rejected).")
                return 0
    except MatchError as exc:
        print(f"LiDAR reference stopped: {exc}", flush=True)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
