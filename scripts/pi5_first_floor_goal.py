"""Live planning preflight or one guarded, short physical Nav2 goal.

Run only in Kenny's isolated ROS container with the verified LiDAR and both
wheel-controller devices. On failure, cancel the goal, disable the bridge,
and terminate all three launch processes.
"""
import argparse
from collections import deque
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np

if __package__:
    from .pi5_map_plan_check import MapCheck
    from .pi5_room_nav_params import build
else:
    from pi5_map_plan_check import MapCheck
    from pi5_room_nav_params import build


DISTANCE = .23
MAX_TRAVEL = .38
MAX_SECONDS = 12.
CLEARANCE = .30  # Provisional: never claim a measured footprint.
STOP_RADIUS = .45


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--preflight", action="store_true",
                      help="plan against the live map in monitor mode, without enabling drive (default)")
    mode.add_argument("--confirm-floor", action="store_true",
                      help="operator has placed Kenny on a clear, controlled floor, at the motor cutoff")
    parser.add_argument("--footprint-radius", type=float, help="measured center-to-edge radius plus margin, in meters")
    parser.add_argument("--stop-radius", type=float, help="LiDAR collision stop radius, in meters")
    parser.add_argument("--distance", type=float, default=DISTANCE,
                        help="forward Nav2 goal distance in meters (0.15..1.50, default 0.23)")
    parser.add_argument("--log-dir", type=Path, default=Path("/tmp/kenny-floor-goal"))
    args = parser.parse_args(argv)
    if not math.isfinite(args.distance) or not 0.15 <= args.distance <= 1.50:
        parser.error("--distance must be between 0.15 and 1.50 meters")
    if args.confirm_floor and (args.footprint_radius is None or args.stop_radius is None):
        parser.error("a floor test requires measured --footprint-radius and --stop-radius")
    args.footprint_radius = CLEARANCE if args.footprint_radius is None else args.footprint_radius
    args.stop_radius = STOP_RADIUS if args.stop_radius is None else args.stop_radius
    if (not math.isfinite(args.footprint_radius) or not math.isfinite(args.stop_radius)
            or args.footprint_radius < CLEARANCE
            or args.stop_radius < max(STOP_RADIUS, args.footprint_radius + .10)):
        parser.error("keep at least 0.30 m footprint clearance and 0.45 m stopping radius, "
                     "with the stopping radius at least 0.10 m outside the footprint")
    return args


def bridge_command(physical):
    args = ["python3", "-u", "scripts/pi5_nav2_drive.py"]
    return args + ["--drive"] if physical else args


def checked_grid(message, clearance=CLEARANCE, *, clear_origin=None, clear_radius=0.0):
    """Convert ROS occupancy (bottom-up) to MapCheck's image (top-down)."""
    info = message.info
    if (info.width < 2 or info.height < 2 or not 0 < info.resolution < .3 or
            abs(info.origin.orientation.z) > 1e-3 or
            abs(info.origin.orientation.w - 1.) > 1e-3 or
            len(message.data) != info.width * info.height):
        raise RuntimeError("invalid or rotated live occupancy map")
    cells = np.asarray(message.data, dtype=np.int16).reshape(info.height, info.width)
    pixels = np.full(cells.shape, 205, dtype=np.uint8)  # unknown: not traversable
    pixels[(cells >= 0) & (cells < 20)] = 254
    pixels[cells >= 20] = 0
    if clear_origin is not None and clear_radius > 0:
        # Only clear unknown (-1) speckles inside the live-LiDAR-verified clear
        # circle around the robot; never overwrite any occupied cell.
        ys, xs = np.indices(cells.shape)
        wx = info.origin.position.x + (xs + 0.5) * info.resolution
        wy = info.origin.position.y + (ys + 0.5) * info.resolution
        inside = (wx - clear_origin[0])**2 + (wy - clear_origin[1])**2 <= clear_radius**2
        pixels[(cells < 0) & inside] = 254
    return MapCheck(pixels[::-1].copy(), info.resolution,
                    (info.origin.position.x, info.origin.position.y), .196, 0, clearance)


def check_goal(grid, start, yaw, distance=DISTANCE):
    goal = (start[0] + distance * math.cos(yaw), start[1] + distance * math.sin(yaw))
    grid.endpoint(start, "live start")
    grid.endpoint(goal, "first goal")
    grid.path([start, goal])
    return goal


def stop_processes(workers):
    for name in reversed(list(workers)):
        process = workers[name]
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(2)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(2)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()


def main():
    args = parse_args()
    physical = args.confirm_floor
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import JointState, LaserScan
    from std_srvs.srv import SetBool
    from tf2_ros import Buffer, TransformListener

    for port in ("/dev/kenny-wheel-left", "/dev/kenny-wheel-right", "/dev/kenny-lidar"):
        if not Path(port).is_char_device():
            raise SystemExit(f"{port} is missing; use the verified container wrapper")
    args.log_dir.mkdir(parents=True, exist_ok=True)
    base = Path(get_package_share_directory("nav2_bringup")) / "params/nav2_params.yaml"
    params = args.log_dir / "nav2-params.yaml"
    build(base, params, args.footprint_radius, args.stop_radius)
    workers = {}
    rclpy.init()
    node = rclpy.create_node("kenny_first_floor_goal")
    tf_buffer = Buffer()
    listener = TransformListener(tf_buffer, node, spin_thread=False)
    scans, odoms, maps, wheels = (deque(maxlen=n) for n in (12, 30, 2, 30))
    node.create_subscription(LaserScan, "/scan", lambda m: scans.append((time.monotonic(), m)),
                             qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom", lambda m: odoms.append((time.monotonic(), m)), 10)
    node.create_subscription(OccupancyGrid, "/map", lambda m: maps.append((time.monotonic(), m)),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(JointState, "/kenny/drive/wheel_states",
                             lambda m: wheels.append((time.monotonic(), m)), 10)
    drive = node.create_client(SetBool, "/kenny/drive/enable")
    action = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    enable_requested = False
    handle = None
    result_future = None

    def wait_future(future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            if any(worker.poll() is not None for worker in workers.values()):
                raise RuntimeError("a launch process exited")
            rclpy.spin_once(node, timeout_sec=.04)
        if not future.done():
            raise RuntimeError("ROS action/service timed out")
        return future.result()

    def enable(value):
        response = wait_future(drive.call_async(SetBool.Request(data=value)), 2.)
        if not response.success:
            raise RuntimeError(f"bridge rejected enable={value}: {response.message}")
        print(f"Bridge enable={value}: {response.message}", flush=True)

    def timestamp_age(stamp):
        return (node.get_clock().now().nanoseconds -
                stamp.sec * 10**9 - stamp.nanosec) / 1e9

    def current():
        now = time.monotonic()
        if (not scans or not odoms or not wheels or not maps or
                now - scans[-1][0] > .30 or now - odoms[-1][0] > .30 or
                now - wheels[-1][0] > .30 or now - maps[-1][0] > 8.):
            raise RuntimeError("live LiDAR, map, or encoder odometry is stale")
        scan = scans[-1][1]
        odom, wheel = odoms[-1][1], wheels[-1][1]
        if (odom.header.frame_id != "odom" or odom.child_frame_id != "base_link"
                or not -.03 <= timestamp_age(odom.header.stamp) <= .30
                or not -.03 <= timestamp_age(wheel.header.stamp) <= .30
                or list(wheel.name) != ["left_m1", "left_m2", "right_m1", "right_m2"]
                or len(wheel.position) != 4 or not all(map(math.isfinite, wheel.position))):
            raise RuntimeError("invalid or stale wheel odometry; check the drive bridge")
        valid = [v for v in scan.ranges if math.isfinite(v) and scan.range_min <= v <= scan.range_max]
        age = timestamp_age(scan.header.stamp)
        minimum_range = max(.55, args.stop_radius + .10)
        if (scan.header.frame_id != "laser_frame" or len(valid) < 16 or
                not -.03 <= age <= .30 or min(valid) < minimum_range):
            raise RuntimeError(f"LiDAR preflight: age={age:.3f}s, frame={scan.header.frame_id}, "
                               f"valid={len(valid)}, nearest={min(valid, default=math.inf):.3f}m "
                               f"(need {minimum_range:.2f}m for this first-goal preflight)")
        return odom, wheel, maps[-1][1], min(valid)

    try:
        commands = (
            ("bridge", bridge_command(physical)),
            ("mapping", ["ros2", "launch", "scripts/pi5_mapping.launch.py",
                         "laser_x:=0", "laser_y:=0", "laser_z:=0.27",
                         "laser_roll:=0", "laser_pitch:=0", "laser_yaw:=0"]),
            ("nav2", ["ros2", "launch", "nav2_bringup", "navigation_launch.py",
                      "use_composition:=False", f"params_file:={params}"]),
        )
        for name, command in commands:
            with (args.log_dir / (name + ".log")).open("w") as output:
                workers[name] = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                                 start_new_session=True)
        deadline = time.monotonic() + 22.
        while time.monotonic() < deadline:
            if any(worker.poll() is not None for worker in workers.values()):
                raise RuntimeError("startup component exited")
            rclpy.spin_once(node, timeout_sec=.05)
            if (len(scans) >= 12 and len(odoms) >= 30 and len(maps) >= 2 and
                    len(wheels) >= 30 and drive.service_is_ready() and
                    action.server_is_ready() and planner.server_is_ready() and
                    "Managed nodes are active" in (args.log_dir / "nav2.log").read_text()):
                break
        else:
            raise RuntimeError(f"startup preflight timed out; read logs in {args.log_dir}")
        current()
        if not action.server_is_ready() or not planner.server_is_ready() or not drive.service_is_ready():
            raise RuntimeError("Nav2 or real drive service is not active")
        publishers = node.get_publishers_info_by_topic("/kenny/drive/cmd_vel")
        if (len(publishers) != 1 or publishers[0].node_name != "collision_monitor" or
                publishers[0].topic_type != "geometry_msgs/msg/TwistStamped"):
            raise RuntimeError("velocity command is not owned by Collision Monitor")
        tf = tf_buffer.lookup_transform("map", "base_link", Time())
        if not -.03 <= timestamp_age(tf.header.stamp) <= .50:
            raise RuntimeError("map-to-robot transform is stale")
        px, py = tf.transform.translation.x, tf.transform.translation.y
        orientation = tf.transform.rotation
        yaw = math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                         1 - 2 * (orientation.y**2 + orientation.z**2))
        _, _, live_map, live_nearest = current()
        grid = checked_grid(live_map, args.footprint_radius,
                            clear_origin=(px, py),
                            clear_radius=max(0.0, min(1.80, live_nearest - 0.15)))
        goal_xy = check_goal(grid, (px, py), yaw, args.distance)
        def pose(point):
            message = PoseStamped()
            message.header.frame_id = "map"
            message.header.stamp = node.get_clock().now().to_msg()
            message.pose.position.x, message.pose.position.y = point
            message.pose.orientation = orientation
            return message

        planning = ComputePathToPose.Goal(start=pose((px, py)), goal=pose(goal_xy),
                                          use_start=True, planner_id="GridBased")
        plan_handle = wait_future(planner.send_goal_async(planning), 3.)
        if not plan_handle.accepted:
            raise RuntimeError("Nav2 rejected first-goal planning")
        plan_result = wait_future(plan_handle.get_result_async(), 6.)
        if plan_result.status != GoalStatus.STATUS_SUCCEEDED or plan_result.result.error_code:
            raise RuntimeError(f"Nav2 could not plan in the known-free area: {plan_result.result.error_msg}")
        path = [(p.pose.position.x, p.pose.position.y) for p in plan_result.result.path.poses]
        if len(path) < 2:
            raise RuntimeError("Nav2 returned no physical route")
        length, clearance = grid.path([(px, py), *path, goal_xy])
        if length > max(.42, args.distance + .35) or clearance < args.footprint_radius:
            raise RuntimeError("Nav2 path too long or lacks known-free clearance")
        print(f"Live start=({px:.2f},{py:.2f}), short goal={tuple(round(v,2) for v in goal_xy)}; "
              f"path={length:.2f} m, conservative clearance={clearance:.2f} m", flush=True)
        if not physical:
            print("PREFLIGHT PASSED: live LiDAR, odometry, SLAM and Nav2 plan. "
                  "Drive stayed disabled; no navigation goal was sent.", flush=True)
            return

        initial_odom, initial_wheels, _, _ = current()
        x0 = initial_odom.pose.pose.position.x
        y0 = initial_odom.pose.pose.position.y
        initial_positions = list(initial_wheels.position)
        # A lost enable reply does not prove that the bridge stayed disabled.
        enable_requested = True
        enable(True)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = goal_xy
        goal.pose.pose.orientation = orientation
        handle = wait_future(action.send_goal_async(goal), 3.)
        if not handle.accepted:
            raise RuntimeError("Nav2 rejected the first physical goal")
        result_future = handle.get_result_async()
        max_travel = max(MAX_TRAVEL, args.distance + .25)
        max_seconds = max(MAX_SECONDS, args.distance * 25. + 8.)
        began = time.monotonic()
        while not result_future.done():
            rclpy.spin_once(node, timeout_sec=.04)
            odom, wheel, _, _ = current()
            travel = math.hypot(odom.pose.pose.position.x - x0, odom.pose.pose.position.y - y0)
            changed = [abs(a - b) * 1320 / math.tau for a, b in zip(wheel.position, initial_positions)]
            if travel > max_travel:
                raise RuntimeError(f"odometry exceeded {max_travel:.2f} m bound")
            if time.monotonic() - began > max_seconds:
                raise RuntimeError(f"floor goal exceeded {max_seconds:.0f} s")
            if time.monotonic() - began > 2. and min(changed) < 5:
                raise RuntimeError(f"all four wheels did not move (ticks: {[round(v) for v in changed]})")
            if any(worker.poll() is not None for worker in workers.values()):
                raise RuntimeError("live Nav2, SLAM, or bridge exited")
        reply = result_future.result()
        if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code:
            raise RuntimeError(f"Nav2 goal failed, status={reply.status}, code={reply.result.error_code}")
        enable(False)
        enable_requested = False
        odom, wheel, _, _ = current()
        print(f"PHYSICAL GOAL SUCCEEDED: odom shift "
              f"{math.hypot(odom.pose.pose.position.x-x0, odom.pose.pose.position.y-y0):.3f} m; "
              f"per-wheel encoder ticks "
              f"{[round(abs(a-b)*1320/math.tau) for a,b in zip(wheel.position,initial_positions)]}",
              flush=True)
    except BaseException as exc:
        print(f"{'Physical goal' if physical else 'Preflight'} stopped/blocked: {exc}", flush=True)
        raise
    finally:
        if enable_requested and drive.service_is_ready():
            try:
                enable(False)
            except Exception as exc:
                print(f"Disable was not acknowledged; terminating the bridge: {exc}", flush=True)
        if handle is not None and result_future is not None and not result_future.done():
            try:
                wait_future(handle.cancel_goal_async(), 1.)
            except Exception:
                pass
        stop_processes(workers)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
