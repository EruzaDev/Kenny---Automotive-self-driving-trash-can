"""LiDAR, Astra RGB-D and SLAM for the local mapping debugger; no motor I/O."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    repo = Path(__file__).resolve().parents[1]
    camera = Path(get_package_share_directory("astra_camera")) / "launch/astra_pro.launch.xml"
    arguments = [DeclareLaunchArgument(f"laser_{axis}") for axis in
                 ("x", "y", "z", "roll", "pitch", "yaw")]
    return LaunchDescription([
        *arguments,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(repo / "scripts/pi5_mapping.launch.py")),
            launch_arguments={f"laser_{axis}": LaunchConfiguration(f"laser_{axis}") for axis in
                              ("x", "y", "z", "roll", "pitch", "yaw")}.items(),
        ),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(camera)),
            launch_arguments={"enable_ir": "false", "depth_registration": "false",
                              "enable_colored_point_cloud": "false"}.items(),
        ),
    ])
