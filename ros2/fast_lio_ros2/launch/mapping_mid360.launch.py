"""Launch the installed FAST-LIO ROS 2 node with optional RViz 2.

This resource only assembles the adapter node, its frozen parameter file, an
optional debugger prefix, and optional RViz 2. Driver2 lifecycle and component
containers remain outside the FAST-LIO package boundary.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Return the minimal installed MID-360 mapping launch composition."""
    share = Path(get_package_share_directory("fast_lio_ros2"))
    rviz = LaunchConfiguration("rviz")
    launch_prefix = LaunchConfiguration("launch_prefix")
    mapping = Node(
        package="fast_lio_ros2",
        executable="fastlio_mapping",
        name="laserMapping",
        output="screen",
        prefix=launch_prefix,
        parameters=[str(share / "config" / "mid360.yaml")],
    )
    visualization = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz",
        output="screen",
        arguments=["-d", str(share / "rviz" / "loam_livox.rviz")],
        condition=IfCondition(rviz),
    )
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("launch_prefix", default_value=""),
        mapping,
        visualization,
    ])
