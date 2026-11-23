"""Kenny's LiDAR and SLAM Toolbox only; no velocity publishers or motor I/O."""
import math
import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


LASER_AXES = ("x", "y", "z", "roll", "pitch", "yaw")


def _mapping_nodes(context):
    port = os.environ.get("KENNY_LIDAR_PORT")
    use_existing = LaunchConfiguration("use_existing_scan").perform(context).lower()
    if use_existing not in ("true", "false"):
        raise RuntimeError("use_existing_scan must be true or false.")
    if use_existing == "false" and (port != "/dev/kenny-lidar" or not Path(port).is_char_device()):
        raise RuntimeError("Use the container wrapper with --lidar and the verified LiDAR USB path.")

    offset_args = []
    for axis in LASER_AXES:
        value = LaunchConfiguration(f"laser_{axis}").perform(context)
        try:
            if not math.isfinite(float(value)):
                raise ValueError
        except ValueError:
            raise RuntimeError(f"laser_{axis} must be a finite measured value.") from None
        offset_args.extend([f"--{axis}", value])

    repo = Path(__file__).resolve().parents[1]
    slam = Path(get_package_share_directory("slam_toolbox"))
    params = RewrittenYaml(
        source_file=str(slam / "config/mapper_params_online_async.yaml"),
        param_rewrites={"base_frame": "base_link", "scan_topic": "/scan_slam", "max_laser_range": "8.0"},
        convert_types=True,
    )
    return [
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="kenny_laser_transform", output="screen",
            arguments=[*offset_args, "--frame-id", "base_link", "--child-frame-id", "laser_frame"],
        ),
        *([] if use_existing == "true" else [Node(
            package="ydlidar_ros2_driver", executable="ydlidar_ros2_driver_node",
            name="ydlidar_ros2_driver_node", output="screen",
            parameters=[str(repo / "configs/pi5-lidar.yaml"), {"port": port}],
        )]),
        ExecuteProcess(
            cmd=[sys.executable, str(repo / "scripts/pi5_slam_scan.py")],
            name="kenny_slam_scan", output="screen",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam / "launch/online_async_launch.py")),
            launch_arguments={"use_sim_time": "false", "slam_params_file": params}.items(),
        ),
    ]


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            f"laser_{axis}",
            description=f"Measured LiDAR {axis} relative to base_link, in "
                        f"{'meters' if axis in ('x', 'y', 'z') else 'radians'}.",
        )
        for axis in LASER_AXES
    ]
    return LaunchDescription([
        *args,
        DeclareLaunchArgument("use_existing_scan", default_value="false",
                              description="Use an already running /scan driver without opening its port"),
        OpaqueFunction(function=_mapping_nodes),
    ])
