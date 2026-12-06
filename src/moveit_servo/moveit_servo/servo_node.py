"""Moves the arm tip in a straight line to the targets it is sent.

In:  /ik_target (PointStamped): move the tip, wrist joints locked
     /ik_target_pose (PoseStamped): move the tip and point the tool
     /joint_states, /arm/manual_override (joystick moved: let go at once)
Out: /main_arm_controller/joint_trajectory (followed by direct_arm_teleop),
     ~/status (String), ~/tip_pose (PoseStamped, measured)
Targets are in base_link, in meters.
Srv: ~/stop_servo freezes the arm where it is.

Nothing is sent to the motors until the first valid target. After that the node
keeps sending the last position so that the arm holds itself up.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from moveit_servo.kinematics import (
    JOINT_NAMES,
    ArmGeometry,
    ArmKinematics,
    IKError,
    LineMove,
    matrix_from_quaternion,
    quaternion,
)

PERIOD = 0.034
STATE_TIMEOUT = 0.5
SETTLE_TIMEOUT = 4.0


class ServoNode(Node):
    def __init__(self):
        super().__init__("servo_node")
        defaults = ArmGeometry()
        geometry = ArmGeometry(
            **{
                name: float(self.declare_parameter(name, getattr(defaults, name)).value)
                for name in ArmGeometry.__dataclass_fields__
            }
        )
        lower = self.declare_parameter("lower_limits_deg", [-60.0, -75.0, -135.0, -170.0, -100.0, -170.0]).value
        upper = self.declare_parameter("upper_limits_deg", [60.0, 15.0, -20.0, 170.0, 100.0, 170.0]).value
        self.linear_speed = self.positive_parameter("linear_speed", 0.03)
        self.max_joint_speed = math.radians(
            self.positive_parameter("max_joint_speed_deg", 8.0)
        )
        self.max_error = math.radians(
            self.positive_parameter("max_tracking_error_deg", 8.0)
        )
        self.goal_tolerance = self.positive_parameter("goal_tolerance", 0.003)
        if len(lower) != len(JOINT_NAMES) or len(upper) != len(JOINT_NAMES):
            raise ValueError("limits need one value for each of the six joints")
        self.arm = ArmKinematics(
            geometry, [math.radians(v) for v in lower], [math.radians(v) for v in upper]
        )

        self.measured = None
        self.measured_at = 0.0
        self.command = None  # joint angles being sent; None means send nothing
        self.move = None
        self.move_started = 0.0

        self.trajectory_pub = self.create_publisher(
            JointTrajectory, "/main_arm_controller/joint_trajectory", 10
        )
        self.status_pub = self.create_publisher(String, "~/status", 10)
        self.tip_pub = self.create_publisher(PoseStamped, "~/tip_pose", 10)
        self.create_subscription(JointState, "/joint_states", self.on_joint_state, 10)
        self.create_subscription(PointStamped, "/ik_target", self.on_point, 10)
        self.create_subscription(PoseStamped, "/ik_target_pose", self.on_pose, 10)
        self.create_subscription(Bool, "/arm/manual_override", self.on_override, 10)
        self.create_service(Trigger, "~/stop_servo", self.on_stop)
        self.create_timer(PERIOD, self.tick)
        self.get_logger().info("IK ready; waiting for /joint_states and /ik_target")

    def positive_parameter(self, name, default):
        value = float(self.declare_parameter(name, default).value)
        if not value > 0.0:
            raise ValueError(f"{name} must be positive")
        return value

    def report(self, text):
        self.status_pub.publish(String(data=text))
        if text.startswith(("REJECTED", "FAILED")):
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)

    def state_is_fresh(self):
        return (
            self.measured is not None
            and time.monotonic() - self.measured_at < STATE_TIMEOUT
        )

    def on_joint_state(self, message):
        positions = dict(zip(message.name, message.position))
        if not all(math.isfinite(positions.get(n, math.nan)) for n in JOINT_NAMES):
            return
        self.measured = [positions[name] for name in JOINT_NAMES]
        self.measured_at = time.monotonic()

        tip = PoseStamped()
        tip.header.stamp = self.get_clock().now().to_msg()
        tip.header.frame_id = "base_link"
        p, o = tip.pose.position, tip.pose.orientation
        p.x, p.y, p.z = self.arm.forward(self.measured)
        o.x, o.y, o.z, o.w = map(float, quaternion(self.arm.orientation(self.measured)))
        self.tip_pub.publish(tip)

    def on_point(self, message):
        self.start_move(message.header.frame_id, message.point)

    def on_pose(self, message):
        self.start_move(
            message.header.frame_id, message.pose.position, message.pose.orientation
        )

    def on_override(self, _message):
        if self.command is None and self.move is None:
            return
        self.move = None
        self.command = None
        self.report("FAILED: joystick moved, so the IK let go of the arm")

    def start_move(self, frame, position, orientation=None):
        target = (position.x, position.y, position.z)
        try:
            if frame not in ("", "base_link"):
                raise IKError(f"target frame is {frame}, not base_link")
            if self.move is not None:
                raise IKError("still moving to the previous target")
            if not self.state_is_fresh():
                raise IKError("no recent /joint_states; is direct_arm_teleop running?")
            # Continue from the held command so that the arm does not jump.
            start = self.command or self.measured
            tool_rotation = None
            if orientation is not None:
                tool_rotation = matrix_from_quaternion(
                    (orientation.x, orientation.y, orientation.z, orientation.w)
                )
            self.move = LineMove(
                self.arm,
                start,
                target,
                self.linear_speed,
                self.max_joint_speed,
                tool_rotation,
            )
        except IKError as exc:
            self.report(f"REJECTED: {exc}")
            return
        self.move_started = time.monotonic()
        self.report(f"MOVING: {self.move.duration:.1f} s")

    def on_stop(self, _request, response):
        self.move = None
        response.success = True
        response.message = "Motion stopped; holding position."
        self.report("STOPPED")
        return response

    def tick(self):
        if self.command is None and self.move is None:
            return

        if not self.state_is_fresh():
            self.move = None
            self.command = None
            self.report("FAILED: lost /joint_states; no longer commanding the arm")
            return

        if self.command is not None:
            errors = [abs(a - b) for a, b in zip(self.command, self.measured)]
            worst = max(range(len(errors)), key=errors.__getitem__)
            if errors[worst] > self.max_error:
                self.move = None
                self.command = list(self.measured)
                self.report(
                    f"FAILED: {JOINT_NAMES[worst]} was "
                    f"{math.degrees(errors[worst]):.1f} deg off; holding here"
                )

        if self.move is not None:
            elapsed = time.monotonic() - self.move_started
            self.command = self.move.sample(elapsed)
            if elapsed >= self.move.duration:
                self.check_arrival(elapsed - self.move.duration)

        self.publish_command()

    def check_arrival(self, settling):
        error = math.dist(self.arm.forward(self.measured), self.move.target)
        joint_error = max(abs(a - b) for a, b in zip(self.command, self.measured))
        if error <= self.goal_tolerance and joint_error < math.radians(1.0):
            self.move = None
            self.report(f"REACHED: {error * 1000:.1f} mm from target")
        elif settling > SETTLE_TIMEOUT:
            self.move = None
            self.report(f"FAILED: stopped {error * 1000:.1f} mm from target")

    def publish_command(self):
        message = JointTrajectory()
        message.joint_names = list(JOINT_NAMES)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in self.command]
        point.time_from_start.nanosec = int(PERIOD * 1e9)
        message.points = [point]
        self.trajectory_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ServoNode()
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
