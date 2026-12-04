from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_parameters = {'real': False, 'use_sim_time': True}
    overrides = {
        'state_machine': {'publish_local_target': False},
        'local_planner': {
            'visualize': ParameterValue(LaunchConfiguration('visualize'), value_type=bool)
        },
    }
    executables = (
        'localization_sim', 'state_machine', 'object_detection', 'costmap',
        'global_planner', 'local_planner', 'controller',
    )
    return LaunchDescription([
        DeclareLaunchArgument('visualize', default_value='false'),
        DeclareLaunchArgument('with_led', default_value='false'),
        *[
            Node(
                package='autonomous_navigation', executable=executable,
                name=executable, output='screen',
                parameters=[sim_parameters, overrides.get(executable, {})],
            )
            for executable in executables
        ],
        Node(
            package='autonomous_navigation', executable='led_node', name='led_node',
            output='screen', condition=IfCondition(LaunchConfiguration('with_led')),
        ),
    ])
