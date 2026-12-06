"""IK for the physical arm. direct_arm_teleop must be running separately."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("moveit_servo"), "config", "arm.yaml"
    )
    return LaunchDescription(
        [
            Node(
                package="moveit_servo",
                executable="servo_node_main",
                name="servo_node",
                parameters=[config],
                output="screen",
            )
        ]
    )
