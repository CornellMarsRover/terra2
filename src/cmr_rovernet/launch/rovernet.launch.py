from cmr_fabric_launch import fabric_composition
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

composition_ns = "rover"


def generate_launch_description():
    enable_arm = LaunchConfiguration("enable_arm")
    enable_drives = LaunchConfiguration("enable_drives")
    enable_debug = LaunchConfiguration("enable_debug")
    enable_controller = LaunchConfiguration("enable_controller")

    launch_switches = {
        "armnet": IfCondition(enable_arm),
        "drivesnet": IfCondition(enable_drives),
        "debug": IfCondition(enable_debug),
        "controller_connect": IfCondition(enable_controller),
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "enable_arm",
                default_value="true",
                description="Launch the armnet hardware bridge",
            ),
            DeclareLaunchArgument(
                "enable_drives",
                default_value="true",
                description="Launch the drives hardware bridge",
            ),
            DeclareLaunchArgument(
                "enable_debug",
                default_value="true",
                description="Launch rovernet debug node",
            ),
            DeclareLaunchArgument(
                "enable_controller",
                default_value="true",
                description="Launch controller UDP bridge",
            ),
            *fabric_composition('cmr_rovernet', composition_ns, conditions=launch_switches),
        ]
    )
