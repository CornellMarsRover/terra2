import launch
import launch_ros.actions
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    sim_parameters = {'real': False, 'use_sim_time': True}
    visualize = ParameterValue(LaunchConfiguration('visualize'), value_type=bool)
    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument('visualize', default_value='false'),
        launch.actions.DeclareLaunchArgument('with_led', default_value='false'),
        # Start state_machine & object detection nodes first
        launch_ros.actions.Node(
            package='autonomous_navigation',
            executable='state_machine',
            name='state_machine',
            output='screen',
            parameters=[{'real': False, 'use_sim_time': True}]
        ),
        launch_ros.actions.Node(
            package='autonomous_navigation',
            executable='object_detection',
            name='object_detection',
            output='screen',
            parameters=[{'real': False, 'use_sim_time': True}]
        ),
        launch_ros.actions.Node(
            package='autonomous_navigation',
            executable='led_node',
            name='led_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('with_led')),
        ),

        # Start localization after state_machine starts
        launch.actions.TimerAction(
            period=1.0,
            actions=[
                launch_ros.actions.Node(
                    package='autonomous_navigation',
                    executable='localization_sim',
                    name='localization_sim',
                    output='screen',
                    parameters=[{'real': False, 'use_sim_time': True}]
                ),
            ],
        ),

        # Start costmap_sim after localization_sim starts
        launch.actions.TimerAction(
            period=2.0,
            actions=[
                launch_ros.actions.Node(
                    package='autonomous_navigation',
                    executable='costmap',
                    name='costmap',
                    output='screen',
                    parameters=[{'real': False, 'use_sim_time': True}]
                ),
            ],
        ),

        # Start planners after costmap starts
        launch.actions.TimerAction(
            period=4.0,
            actions=[
                launch_ros.actions.Node(
                    package='autonomous_navigation',
                    executable='local_planner',
                    name='local_planner',
                    output='screen',
                    parameters=[sim_parameters, {'visualize': visualize}]
                ),
            ],
        ),
        launch.actions.TimerAction(
            period=4.0,
            actions=[
                launch_ros.actions.Node(
                    package='autonomous_navigation',
                    executable='global_planner',
                    name='global_planner',
                    output='screen',
                    parameters=[sim_parameters]
                ),
            ],
        ),

        # Start controller after planner starts
        launch.actions.TimerAction(
            period=6.0,
            actions=[
                launch_ros.actions.Node(
                    package='autonomous_navigation',
                    executable='controller',
                    name='controller',
                    output='screen',
                    parameters=[sim_parameters]
                ),
            ],
        ),
    ])
