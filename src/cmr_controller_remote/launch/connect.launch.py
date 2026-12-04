from cmr_fabric_launch import fabric_composition
from launch import LaunchDescription


def generate_launch_description():
    return LaunchDescription(fabric_composition('cmr_controller_remote', 'base'))
