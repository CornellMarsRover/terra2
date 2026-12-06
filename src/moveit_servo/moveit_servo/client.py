"""Blocking helper for programs that move the arm through servo_node."""

import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from moveit_servo.kinematics import matrix_from_quaternion, quaternion

FINISHED = ("REACHED", "REJECTED", "FAILED", "STOPPED")


class MoveFailed(RuntimeError):
    """The arm did not get where it was told to go."""


def show(point):
    return "x={:+.3f} y={:+.3f} z={:+.3f} m".format(*point)


class ArmClient(Node):
    def __init__(self, name):
        super().__init__(name)
        self.position = None  # measured tip position
        self.rotation = None  # measured tool rotation matrix
        self.pose_count = 0
        self.status = []
        self.point_pub = self.create_publisher(PointStamped, "/ik_target", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "/ik_target_pose", 10)
        self.create_subscription(PoseStamped, "/servo_node/tip_pose", self.on_tip, 10)
        self.create_subscription(
            String, "/servo_node/status", lambda m: self.status.append(m.data), 10
        )
        self.stop_client = self.create_client(Trigger, "/servo_node/stop_servo")

    def on_tip(self, message):
        p, o = message.pose.position, message.pose.orientation
        self.position = np.array([p.x, p.y, p.z])
        self.rotation = matrix_from_quaternion((o.x, o.y, o.z, o.w))
        self.pose_count += 1

    def wait(self, condition, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
        return False

    def connect(self, timeout=10.0):
        if not self.wait(
            lambda: self.position is not None
            and self.point_pub.get_subscription_count() > 0
            and self.pose_pub.get_subscription_count() > 0
            and self.count_publishers("/servo_node/status") > 0,
            timeout,
        ):
            raise MoveFailed(
                "No arm position. Are servo_node and direct_arm_teleop (or sim_arm) running?"
            )

    def move_to(self, point, tool_rotation=None, guard=None):
        """Move the tip and wait until it arrives. Raises MoveFailed otherwise.

        guard is called while moving; a string from it stops the arm.
        """
        self.status.clear()
        message = PointStamped() if tool_rotation is None else PoseStamped()
        message.header.frame_id = "base_link"
        message.header.stamp = self.get_clock().now().to_msg()
        target = message.point if tool_rotation is None else message.pose.position
        target.x, target.y, target.z = map(float, point)
        if tool_rotation is None:
            self.point_pub.publish(message)
        else:
            o = message.pose.orientation
            o.x, o.y, o.z, o.w = map(float, quaternion(tool_rotation))
            self.pose_pub.publish(message)

        if not self.wait(lambda: self.status, 3.0):
            raise MoveFailed("servo_node did not answer")
        problem = []

        def finished():
            if guard is not None and not problem:
                problem.extend(filter(None, [guard()]))
            return problem or any(s.startswith(FINISHED) for s in self.status)

        if not self.wait(finished, 120.0):
            problem.append("timed out")
        if problem:
            self.stop()
            raise MoveFailed(problem[0])
        result = next(s for s in self.status if s.startswith(FINISHED))
        if not result.startswith("REACHED"):
            raise MoveFailed(result)
        return result

    def stop(self):
        """Freeze the arm. Returns whether servo_node confirmed it."""
        if not self.stop_client.service_is_ready():
            return False
        future = self.stop_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        return future.done()
