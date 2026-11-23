"""Exercise NavigateToPose on a virtual base in a network-isolated container."""
import argparse
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time

import numpy as np
import yaml

from pi5_map_plan_check import configure, load_map


def sim_params(source, output, clearance):
    configure(source, output, clearance)
    params = yaml.safe_load(output.read_text())
    controller = params["controller_server"]["ros__parameters"]
    controller["progress_checker"].update(required_movement_radius=0.04, movement_time_allowance=5.0)
    controller["general_goal_checker"].update(xy_goal_tolerance=0.055, yaw_goal_tolerance=0.18)
    controller["FollowPath"] = {
        "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        "desired_linear_vel": 0.10, "lookahead_dist": 0.25,
        "use_velocity_scaled_lookahead_dist": False,
        "use_rotate_to_heading": True, "rotate_to_heading_angular_vel": 0.35,
        "min_approach_linear_velocity": 0.03, "approach_velocity_scaling_dist": 0.25,
        "allow_reversing": False,
    }
    params["velocity_smoother"]["ros__parameters"].update(
        max_velocity=[0.10, 0.0, 0.35], min_velocity=[0.0, 0.0, -0.35],
        max_accel=[0.25, 0.0, 0.60], max_decel=[-0.45, 0.0, -0.70],
    )
    for name in ("controller_server", "behavior_server", "velocity_smoother", "collision_monitor"):
        params[name]["ros__parameters"]["enable_stamped_cmd_vel"] = True
    # The saved grid supplies global obstacles. A virtual range scan still
    # feeds the local obstacles and the collision monitor.
    params["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"] = ["static_layer", "inflation_layer"]
    output.write_text(yaml.safe_dump(params))


def run(args, directory):
    from action_msgs.msg import GoalStatus
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import TransformStamped, TwistStamped
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import LaserScan
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    grid = load_map(args.map, args.clearance)
    grid.endpoint(args.start, "start")
    grid.endpoint(args.goal, "goal")
    params = directory / "params.yaml"
    base = Path(get_package_share_directory("nav2_bringup")) / "params/nav2_params.yaml"
    sim_params(base, params, args.clearance)
    log = directory / "nav2.log"
    with log.open("w") as out:
        worker = subprocess.Popen(
            ["ros2", "launch", "nav2_bringup", "navigation_launch.py",
             "use_composition:=False", f"params_file:={params}"],
            stdout=out, stderr=subprocess.STDOUT, start_new_session=True,
        )

    rclpy.init(args=[])
    node = rclpy.create_node("kenny_virtual_base")
    world_map = node.create_publisher(OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    odom_pub = node.create_publisher(Odometry, "/odom", 10)
    scan_pub = node.create_publisher(LaserScan, "/scan", 10)
    static = StaticTransformBroadcaster(node)
    tf = TransformBroadcaster(node)
    x, y = args.start
    yaw = math.atan2(args.goal[1] - y, args.goal[0] - x)
    initial_yaw = yaw
    pose_trace = [(x, y)]
    velocity, rotation, command_at = 0.0, 0.0, -math.inf
    moved, received_zero = 0, False
    last_tick, last_scan = time.monotonic(), -math.inf
    blocked = False
    angles = np.arange(360) * (math.tau / 360) - math.pi
    ranges = np.arange(0.05, 3.02, 0.025)

    def transform(parent, child, stamp, px=0., py=0., heading=0., z=0.):
        msg = TransformStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = parent
        msg.child_frame_id = child
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = px, py, z
        msg.transform.rotation.z = math.sin(heading/2)
        msg.transform.rotation.w = math.cos(heading/2)
        return msg

    def cmd(message):
        nonlocal velocity, rotation, command_at, received_zero
        dx, dz = message.twist.linear.x, message.twist.angular.z
        if not (math.isfinite(dx) and math.isfinite(dz)):
            return
        velocity, rotation = min(max(dx, 0.0), 0.10), min(max(dz, -0.35), 0.35)
        command_at = time.monotonic()
        if moved and abs(dx) < 1e-6 and abs(dz) < 1e-6:
            received_zero = True

    def tick():
        nonlocal x, y, yaw, last_tick, last_scan, moved, blocked
        now = time.monotonic()
        duration = min(now - last_tick, 0.04)
        last_tick = now
        v, w = (velocity, rotation) if now - command_at <= 0.20 else (0.0, 0.0)
        px = x + v * duration * math.cos(yaw + w * duration / 2)
        py = y + v * duration * math.sin(yaw + w * duration / 2)
        if grid.conservative_clearance((px, py)) < args.clearance:
            blocked = True
            v, w, px, py = 0.0, 0.0, x, y
        x, y, yaw = px, py, math.remainder(yaw + w * duration, math.tau)
        if v > 0 or abs(w) > 1e-6:
            moved += 1
            pose_trace.append((x, y))
        stamp = node.get_clock().now().to_msg()
        t = transform("odom", "base_link", stamp, x, y, yaw)
        tf.sendTransform(t)
        odom = Odometry(header=t.header, child_frame_id=t.child_frame_id)
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation = t.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = v, w
        odom_pub.publish(odom)
        if now-last_scan >= .09:
            last_scan = now
            cols = np.floor((x + np.cos(yaw + angles[:, None]) * ranges - grid.ox) / grid.res).astype(int)
            rows = grid.height - 1 - np.floor((y + np.sin(yaw + angles[:, None]) * ranges - grid.oy) / grid.res).astype(int)
            inside = (cols >= 0) & (rows >= 0) & (cols < grid.width) & (rows < grid.height)
            hit = ~inside | ~grid.free[np.clip(rows, 0, grid.height-1), np.clip(cols, 0, grid.width-1)]
            values = np.where(hit.any(axis=1), ranges[hit.argmax(axis=1)], math.inf)
            scan = LaserScan(angle_min=-math.pi, angle_max=math.pi - math.tau/360,
                             angle_increment=math.tau/360, range_min=0.05, range_max=3.05,
                             ranges=values.tolist())
            scan.header.stamp, scan.header.frame_id = stamp, "laser_frame"
            scan_pub.publish(scan)

    node.create_subscription(TwistStamped, "/cmd_vel", cmd, 10)
    node.create_timer(0.02, tick)
    stamp = node.get_clock().now().to_msg()
    static.sendTransform([transform("map", "odom", stamp), transform("base_link", "base_footprint", stamp),
                          transform("base_link", "laser_frame", stamp, z=.22)])
    occupancy = OccupancyGrid()
    occupancy.header.frame_id, occupancy.header.stamp = "map", stamp
    occupancy.info.width, occupancy.info.height, occupancy.info.resolution = grid.width, grid.height, grid.res
    occupancy.info.origin.position.x, occupancy.info.origin.position.y = grid.ox, grid.oy
    occupancy.info.origin.orientation.w = 1.0
    # In the simulation only, unknown is also an obstacle. The virtual
    # robot never reveals or treats it as traversable.
    occupancy.data = np.where(grid.free[::-1], 0, 100).astype(np.int8).ravel().tolist()
    world_map.publish(occupancy)
    client = ActionClient(node, NavigateToPose, "/navigate_to_pose")

    def wait(predicate, seconds):
        end = time.monotonic() + seconds
        while not predicate():
            if blocked:
                raise RuntimeError("virtual base reached its map-clearance limit")
            if time.monotonic() >= end or worker.poll() is not None:
                raise RuntimeError("Nav2 service or action timed out")
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        wait(lambda: client.server_is_ready() and "Managed nodes are active" in log.read_text(), 30)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = args.goal
        goal.pose.pose.orientation.z = math.sin(initial_yaw/2)
        goal.pose.pose.orientation.w = math.cos(initial_yaw/2)
        send = client.send_goal_async(goal)
        wait(send.done, 5)
        accepted = send.result()
        if not accepted.accepted:
            raise RuntimeError("Nav2 declined the virtual goal")
        result = accepted.get_result_async()
        wait(result.done, 25)
        reply = result.result()
        if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code:
            raise RuntimeError(f"virtual goal failed, status={reply.status}: {reply.result.error_msg}")
        endpoint = (x, y)
        end = time.monotonic() + 0.5
        wait(lambda: time.monotonic() >= end, 1)
        if not moved or not received_zero or math.dist(endpoint, (x, y)) > .005:
            raise RuntimeError("virtual base did not demonstrate movement and a clean stop")
        travel, minimum = grid.path(pose_trace)
        print(f"NavigateToPose SUCCEEDED (simulation only): drove {travel:.2f} m, "
              f"ended {math.dist((x, y), args.goal):.3f} m from goal, then received zero velocity. "
              f"Minimum conservative clearance {minimum:.2f} m. No hardware was connected.")
    except RuntimeError:
        print("\n".join(log.read_text().splitlines()[-35:]), flush=True)
        raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        if worker.poll() is None:
            os.killpg(worker.pid, signal.SIGINT)
            try:
                worker.wait(3)
            except subprocess.TimeoutExpired:
                os.killpg(worker.pid, signal.SIGKILL)
                worker.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--start", nargs=2, type=float, required=True)
    parser.add_argument("--goal", nargs=2, type=float, required=True)
    parser.add_argument("--clearance", type=float, default=.30)
    args = parser.parse_args()
    if any(name != "lo" for _, name in socket.if_nameindex()):
        parser.error("run the simulation in a Podman container with --network=none")
    if (not all(map(math.isfinite, [*args.start, *args.goal, args.clearance]))
            or args.clearance <= 0 or math.dist(args.start, args.goal) < .20):
        parser.error("provide finite coordinates at least 0.20 m apart and positive clearance")
    try:
        with tempfile.TemporaryDirectory(prefix="kenny-nav-sim-") as directory:
            run(args, Path(directory))
    except (ValueError, OSError, RuntimeError) as exc:
        parser.exit(1, f"Virtual navigation: {exc}\n")


if __name__ == "__main__":
    main()
