"""Launch the installed mapping resource under GDB without RViz by default."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Include the production launch with the frozen GDB prefix."""
    share = Path(get_package_share_directory("fast_lio_ros2"))
    mapping = share / "launch" / "mapping_mid360.launch.py"
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(mapping)),
            launch_arguments={
                "rviz": LaunchConfiguration("rviz"),
                "launch_prefix": "gdb -ex run --args",
            }.items(),
        ),
    ])
