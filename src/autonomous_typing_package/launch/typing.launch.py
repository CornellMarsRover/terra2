"""Autonomous typing. Keep direct_arm_teleop and camera.launch.py running.

sim:=true uses a simulated arm and keyboard instead. Do not run that alongside
teleop or armnet.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    package = "autonomous_typing_package"
    sim = LaunchConfiguration("sim").perform(context).lower() == "true"
    config = os.path.join(get_package_share_directory(package), "config", "typing.yaml")
    servo = os.path.join(
        get_package_share_directory("moveit_servo"), "launch", "hardware_servo.launch.py"
    )
    typing = Node(
        package=package,
        executable="autonomous_typing",
        name="autonomous_typing",
        output="screen",
        parameters=[
            config,
            {
                "text": ParameterValue(LaunchConfiguration("text"), value_type=str),
                "press": ParameterValue(LaunchConfiguration("press"), value_type=bool),
            },
        ],
    )
    actions = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(servo)),
        typing,
        RegisterEventHandler(
            OnProcessExit(target_action=typing, on_exit=[EmitEvent(event=Shutdown())])
        ),
    ]
    if sim:
        actions += [
            Node(
                package="moveit_servo",
                executable="sim_arm",
                parameters=[{"start_deg": [17.0, -12.0, -88.0, 0.0, 0.0, 0.0]}],
            ),
            Node(
                package=package,
                executable="wrist_camera",
                name="wrist_camera",
                output="screen",
                parameters=[config, {"image_topic": "/sim/image"}],
            ),
            Node(
                package=package,
                executable="sim_keyboard",
                name="sim_keyboard",
                output="screen",
                parameters=[config],
            ),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("text", default_value="CMR"),
            DeclareLaunchArgument(
                "press", default_value="false", description="false only hovers over keys"
            ),
            DeclareLaunchArgument("sim", default_value="false"),
            OpaqueFunction(function=start),
        ]
    )
