from pathlib import Path
import sys
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    package = root / "arm_0596_description"
    urdf = (package / "urdf" / "arm_0596.urdf").read_text(encoding="utf-8")
    # Resolve local meshes without requiring a separate colcon build for this demo.
    uri = (package / "meshes").as_uri() + "/"
    urdf = urdf.replace("package://arm_0596_description/meshes/", uri)
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}],
             remappings=[("joint_states", "/arm0596_ik/joint_states")]),
        ExecuteProcess(cmd=[sys.executable, str(root / "arm_0596_ik.py"),
                            str(package / "urdf" / "arm_0596.urdf")],
                       name="arm0596_ik_gui", output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(root / "config" / "arm.rviz")]),
    ])
