"""IK with a simulated arm. No motors. Do not run alongside teleop or armnet."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    servo = os.path.join(
        get_package_share_directory("moveit_servo"), "launch", "hardware_servo.launch.py"
    )
    return LaunchDescription(
        [
            Node(package="moveit_servo", executable="sim_arm", output="screen"),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(servo)),
        ]
    )
