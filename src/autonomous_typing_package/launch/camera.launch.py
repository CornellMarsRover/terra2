"""USB wrist camera with ArUco detection and depth."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package = "autonomous_typing_package"
    config = os.path.join(get_package_share_directory(package), "config", "typing.yaml")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "camera",
                default_value=(
                    "/dev/v4l/by-id/"
                    "usb-Arducam_Technology_Co.__Ltd._Arducam_8mp_SN0001-video-index0"
                ),
            ),
            DeclareLaunchArgument(
                "window", default_value="false", description="show the feed on this screen"
            ),
            Node(
                package=package,
                executable="wrist_camera",
                name="wrist_camera",
                output="screen",
                parameters=[
                    config,
                    {
                        "camera_device": ParameterValue(
                            LaunchConfiguration("camera"), value_type=str
                        ),
                        "show_window": ParameterValue(
                            LaunchConfiguration("window"), value_type=bool
                        ),
                    },
                ],
            ),
        ]
    )
