"""Check a path on a recorded map. Sends a planning request, never a driving goal."""
import argparse
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


class MapCheck:
    def __init__(self, pixels, resolution, origin, free_threshold, negate, clearance):
        if pixels.ndim != 2 or pixels.dtype != np.uint8:
            raise ValueError("expected an 8-bit grayscale occupancy image")
        self.res = resolution
        self.ox, self.oy = origin
        self.clearance = clearance
        p_occ = pixels / 255.0 if negate else 1 - pixels / 255.0
        self.free = p_occ < free_threshold
        free = np.pad(self.free.astype(np.uint8), 1)
        self.distance = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1] * resolution
        self.height, self.width = pixels.shape

    def conservative_clearance(self, xy):
        x, y = xy
        if not (math.isfinite(x) and math.isfinite(y)):
            return 0.0
        col = math.floor((x - self.ox) / self.res)
        row = self.height - 1 - math.floor((y - self.oy) / self.res)
        if 0 <= row < self.height and 0 <= col < self.width:
            # Account for both the blocked cell's extent and the query's offset
            # from its own cell center.
            return max(0.0, float(self.distance[row, col]) - math.sqrt(2) * self.res)
        return 0.0

    def endpoint(self, point, name):
        distance = self.conservative_clearance(point)
        if distance < self.clearance:
            raise ValueError(f"{name} {point} has only {distance:.2f} m conservative clearance "
                             f"from unknown or occupied cells; need {self.clearance:.2f} m")

    def path(self, points):
        if len(points) < 2 or not all(math.isfinite(v) for point in points for v in point):
            raise ValueError("path needs at least two finite points")
        length = 0.0
        minimum = math.inf
        for a, b in zip(points, points[1:]):
            span = math.dist(a, b)
            steps = max(1, math.ceil(span / (self.res / 4)))
            for i in range(steps + 1):
                point = tuple(x + (y - x) * i / steps for x, y in zip(a, b))
                # The true minimum between samples may be lower by half a step.
                gap = self.conservative_clearance(point) - span / (2 * steps)
                minimum = min(gap, minimum)
                if gap < self.clearance:
                    raise ValueError(f"route approaches unknown or occupied cells near "
                                     f"({point[0]:.2f}, {point[1]:.2f})")
            length += span
        return length, minimum


def load_map(map_file, clearance):
    data = yaml.safe_load(map_file.read_text())
    if data.get("mode", "trinary") != "trinary":
        raise ValueError("only trinary maps are supported")
    resolution, origin = float(data["resolution"]), list(map(float, data["origin"]))
    if (not math.isfinite(resolution) or resolution <= 0 or len(origin) != 3
            or not all(map(math.isfinite, origin)) or origin[2] != 0):
        raise ValueError("expected positive resolution and an axis-aligned map origin")
    threshold, negate = float(data["free_thresh"]), int(data["negate"])
    if not 0 < threshold < 1 or negate not in (0, 1):
        raise ValueError("invalid occupancy thresholds or negate flag")
    pixels = cv2.imread(str(map_file.parent / data["image"]), cv2.IMREAD_UNCHANGED)
    if pixels is None:
        raise ValueError("could not read occupancy image")
    return MapCheck(pixels, resolution, origin[:2], threshold, negate, clearance)


def configure(source, destination, clearance):
    params = yaml.safe_load(source.read_text())
    planner = params["planner_server"]["ros__parameters"]["GridBased"]
    planner.update(allow_unknown=False, tolerance=0.0)
    for scope in ("global_costmap", "local_costmap"):
        costmap = params[scope][scope]["ros__parameters"]
        costmap["robot_radius"] = clearance
        costmap["track_unknown_space"] = True
    destination.write_text(yaml.safe_dump(params))


def request_path(start, goal):
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    import rclpy
    from rclpy.action import ActionClient

    def pose(point):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y = point
        msg.pose.orientation.w = 1.0
        return msg

    rclpy.init(args=[])
    node = rclpy.create_node("kenny_saved_map_check")
    client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    try:
        if not client.wait_for_server(timeout_sec=8.0):
            raise ValueError("Nav2 planner action is unavailable")
        request = ComputePathToPose.Goal(start=pose(start), goal=pose(goal), use_start=True, planner_id="GridBased")
        sent = client.send_goal_async(request)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=5.0)
        if not sent.done() or not sent.result().accepted:
            raise ValueError("Nav2 did not accept the planning request")
        received = sent.result().get_result_async()
        rclpy.spin_until_future_complete(node, received, timeout_sec=10.0)
        if not received.done():
            raise ValueError("Nav2 did not return a path in time")
        from action_msgs.msg import GoalStatus

        reply = received.result()
        if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code:
            raise ValueError(f"Nav2 failed to plan (error {reply.result.error_code})")
        path = reply.result.path
        if path.header.frame_id != "map" or len(path.poses) < 2:
            raise ValueError("Nav2 did not return a usable map-frame path")
        return [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--start", nargs=2, type=float, required=True)
    parser.add_argument("--goal", nargs=2, type=float, required=True)
    parser.add_argument("--clearance", type=float, default=0.30)
    parser.add_argument("--configure", nargs=2, type=Path, metavar=("BASE", "OUTPUT"))
    parser.add_argument("--nav2", action="store_true")
    args = parser.parse_args()
    if not all(map(math.isfinite, [*args.start, *args.goal, args.clearance])) or args.clearance <= 0:
        parser.error("coordinates and clearance must be finite; clearance must be positive")
    if math.dist(args.start, args.goal) < 0.05:
        parser.error("start and goal must be at least 5 cm apart")
    try:
        check = load_map(args.map, args.clearance)
        start, goal = tuple(args.start), tuple(args.goal)
        check.endpoint(start, "start")
        check.endpoint(goal, "goal")
        if args.configure:
            configure(*args.configure, args.clearance)
        if args.nav2:
            points = request_path(start, goal)
            if max(math.dist(start, points[0]), math.dist(goal, points[-1])) > 1.5 * check.res:
                raise ValueError("Nav2 path did not reach the requested endpoints")
            length, minimum = check.path([start, *points, goal])
            print(f"Plan only: {length:.2f} m, minimum conservative map clearance {minimum:.2f} m. No motion sent.")
    except (ValueError, OSError, KeyError, yaml.YAMLError) as exc:
        parser.exit(1, f"Saved-map check: {exc}\n")


if __name__ == "__main__":
    main()
