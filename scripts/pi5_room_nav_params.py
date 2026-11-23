"""Create conservative Jazzy Nav2 parameters for Kenny's one-room bringup.

Generates configuration only. It does not launch Nav2 or enable the motors.
"""
import argparse
import math
from pathlib import Path

import yaml

if __package__:
    from .pi5_map_plan_check import configure
else:
    from pi5_map_plan_check import configure


def build(source, destination, radius, stop_radius):
    if (not all(map(math.isfinite, (radius, stop_radius))) or radius <= 0
            or stop_radius < max(.35, radius + .10)):
        raise ValueError("stop radius must be at least 0.35 m and 0.10 m outside robot radius")
    configure(source, destination, radius)
    params = yaml.safe_load(destination.read_text())
    controller = params["controller_server"]["ros__parameters"]
    controller["progress_checker"].update(required_movement_radius=.04, movement_time_allowance=8.)
    controller["general_goal_checker"].update(xy_goal_tolerance=.07, yaw_goal_tolerance=.20)
    controller["FollowPath"] = {
        "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        "desired_linear_vel": .08,
        "lookahead_dist": .25,
        "use_velocity_scaled_lookahead_dist": False,
        "use_rotate_to_heading": True,
        "rotate_to_heading_angular_vel": .25,
        "min_approach_linear_velocity": .03,
        "approach_velocity_scaling_dist": .25,
        "allow_reversing": False,
    }
    params["velocity_smoother"]["ros__parameters"].update(
        max_velocity=[.08, 0., .25], min_velocity=[0., 0., -.25],
        max_accel=[.20, 0., .40], max_decel=[-.35, 0., -.55],
    )
    for name in ("controller_server", "behavior_server", "velocity_smoother", "collision_monitor"):
        params[name]["ros__parameters"]["enable_stamped_cmd_vel"] = True
    monitor = params["collision_monitor"]["ros__parameters"]
    monitor.update(base_frame_id="base_link", odom_frame_id="odom",
                   cmd_vel_in_topic="cmd_vel_smoothed",
                   cmd_vel_out_topic="/kenny/drive/cmd_vel",
                   source_timeout=.35, polygons=["KennyStop"])
    monitor["KennyStop"] = {
        "type": "circle", "radius": stop_radius, "action_type": "stop",
        "min_points": 1, "visualize": True, "enabled": True,
    }
    monitor["scan"].update(topic="/scan", source_timeout=.35, enabled=True)
    # Disable Nav2's generic Spin/BackUp recovery commands on unvalidated
    # physical hardware. A failed route must stop, not reverse blindly.
    params["behavior_server"]["ros__parameters"]["behavior_plugins"] = ["wait"]
    navigator = params["bt_navigator"]["ros__parameters"]
    navigator["navigators"] = ["navigate_to_pose"]
    navigator["default_nav_to_pose_bt_xml"] = str(
        Path(__file__).resolve().parents[1] / "configs/pi5-room-navigate.xml"
    )
    for name in ("global_costmap", "local_costmap"):
        costmap = params[name][name]["ros__parameters"]
        costmap["robot_base_frame"] = "base_link"
        costmap["track_unknown_space"] = True
    params["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"] = ["static_layer", "obstacle_layer", "inflation_layer"]
    destination.write_text(yaml.safe_dump(params))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="installed Jazzy nav2_params.yaml")
    parser.add_argument("destination", type=Path)
    parser.add_argument("--robot-radius", type=float, required=True,
                        help="measured body radius plus margin in meters")
    parser.add_argument("--stop-radius", type=float, required=True,
                        help="LiDAR stop circle radius in meters")
    args = parser.parse_args()
    try:
        build(args.source, args.destination, args.robot_radius, args.stop_radius)
    except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
        parser.exit(1, f"Room Nav2 config: {exc}\n")


if __name__ == "__main__":
    main()
