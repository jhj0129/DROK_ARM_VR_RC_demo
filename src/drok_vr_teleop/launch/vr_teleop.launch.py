from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = str(
        Path(get_package_share_directory("drok_vr_teleop"))
        / "config"
        / "vr_teleop.yaml"
    )

    config_file = LaunchConfiguration("config_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Path to the VR teleoperation parameter file",
            ),
            Node(
                package="drok_vr_teleop",
                executable="vr_teleop_node",
                name="drok_vr_teleop",
                output="screen",
                parameters=[config_file],
            ),
        ]
    )
