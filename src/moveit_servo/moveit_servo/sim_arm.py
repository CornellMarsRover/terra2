"""Stand-in for direct_arm_teleop: follows joint commands and publishes /joint_states.

Starts near the taught typing pose. Never run this alongside teleop or armnet.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from moveit_servo.kinematics import JOINT_NAMES

PERIOD = 0.02
MAX_STEP = math.radians(18.0) * PERIOD


class SimArm(Node):
    def __init__(self):
        super().__init__("sim_arm")
        start = self.declare_parameter("start_deg", [0.0, -22.0, -91.0, 0.0, 0.0, 0.0])
        self.position = [math.radians(v) for v in start.value]
        self.target = list(self.position)
        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.create_subscription(
            JointTrajectory, "/main_arm_controller/joint_trajectory", self.on_command, 10
        )
        self.create_timer(PERIOD, self.step)
        self.create_timer(0.1, self.publish)  # same rate as teleop

    def on_command(self, message):
        self.target = list(message.points[0].positions)

    def step(self):
        self.position = [
            p + max(-MAX_STEP, min(MAX_STEP, t - p))
            for p, t in zip(self.position, self.target)
        ]

    def publish(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(JOINT_NAMES)
        message.position = self.position
        self.pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = SimArm()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
