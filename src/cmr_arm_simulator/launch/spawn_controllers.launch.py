from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    end_effector_only = LaunchConfiguration('end_effector_only')
    return LaunchDescription([
        DeclareLaunchArgument('end_effector_only', default_value='false',
                              description='Activate the wrist controller instead of the arm.'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster']),
        Node(package='controller_manager', executable='spawner',
             arguments=['main_arm_controller'], condition=UnlessCondition(end_effector_only)),
        Node(package='controller_manager', executable='spawner',
             arguments=['end_effector_controller'], condition=IfCondition(end_effector_only)),
    ])
