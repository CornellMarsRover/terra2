"""ROS 2 boundary for the standalone simulator. Imported only in ROS mode."""

import math
from collections import OrderedDict
from time import perf_counter

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration, Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, TwistStamped, WrenchStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import UInt32
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from arm_sim_camera import pinhole_matrix
from arm_sim_current import JOINTS, MOTORS
from arm_sim_jog_input import JogInput
from arm_sim_model import JOG_AZIMUTH_SPEED, JOG_LINEAR_SPEED


class RosBridge(Node):
    def __init__(self, width, height, camera, arm, tag_size=.075):
        super().__init__("desktop", namespace="arm0596_sim")
        self.width, self.height = width, height
        self.tag_size = tag_size
        self.camera_k = pinhole_matrix(width, height, camera.fov, camera.horizontal_fov)
        self.links = arm.links
        self.prefix = self.declare_parameter("frame_prefix", "arm0596_sim/").value
        self.jog_input = JogInput()
        self.capture_stamps = OrderedDict()
        self.upright = False
        self.clutch = None
        self.state = self.create_publisher(JointState, "joint_states", 5)
        self.currents = self.create_publisher(DiagnosticArray, "motor_currents", qos_profile_sensor_data)
        self.wrench = self.create_publisher(WrenchStamped, "estimated_external_wrench", qos_profile_sensor_data)
        self.presses = self.create_publisher(UInt32, "practice_button/press_count", 5)
        self.image = self.create_publisher(Image, "camera/image_raw", qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, "camera/camera_info", qos_profile_sensor_data)
        self.tags = self.create_publisher(MarkerArray, "camera/tags", 5)
        self.tf = TransformBroadcaster(self)
        command_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(TwistStamped, "jog", self.on_jog, command_qos)
        self.create_service(Trigger, "stand_upright", self.on_upright)
        self.create_service(SetBool, "set_clutch", self.on_clutch)

    def on_jog(self, message):
        linear, angular = message.twist.linear, message.twist.angular
        data = np.array([linear.x / JOG_LINEAR_SPEED, angular.z / JOG_AZIMUTH_SPEED,
                         linear.z / JOG_LINEAR_SPEED, angular.x / math.radians(70.)])
        age = self.get_clock().now().nanoseconds - (
            message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec)
        self.jog_input.receive(data, age, perf_counter())

    def on_upright(self, request, response):
        if self.read() is not None:
            response.message = "Release jog input before moving upright"
        else:
            self.upright = True
            response.success = True
            response.message = "Upright preset requested"
        return response

    def on_clutch(self, request, response):
        self.clutch = request.data
        response.success = True
        return response

    def read(self):
        command = self.jog_input.read(perf_counter())
        if command is None:
            return None
        return np.asarray(command[:3]), command[3]

    def spin(self):
        rclpy.spin_once(self, timeout_sec=0.)

    def stamp(self, captured=None):
        if captured is not None and captured in self.capture_stamps:
            return self.capture_stamps[captured]
        elapsed = 0 if captured is None else int((perf_counter() - captured) * 1e9)
        now = max(0, self.get_clock().now().nanoseconds - elapsed)
        seconds, nanos = divmod(now, 1_000_000_000)
        message = Time(sec=seconds, nanosec=nanos)
        if captured is not None:
            self.capture_stamps[captured] = message
            if len(self.capture_stamps) > 64:
                self.capture_stamps.popitem(last=False)
        return message

    def transform(self, parent, child, position, rotation, stamp):
        message = TransformStamped()
        message.header.stamp = stamp
        message.header.frame_id = self.prefix + parent
        message.child_frame_id = self.prefix + child
        translation = message.transform.translation
        translation.x, translation.y, translation.z = map(float, position)
        quaternion = message.transform.rotation
        quaternion.x, quaternion.y, quaternion.z, quaternion.w = map(
            float, Rotation.from_matrix(rotation).as_quat())
        return message

    def send_state(self, q, links, presses, sample_at=None, velocity=None):
        stamp = self.stamp(sample_at)
        state = JointState()
        state.header.stamp = stamp
        state.header.frame_id = self.prefix + self.links[0]
        state.name = [f"joint_{i}" for i in range(1, 7)]
        state.position = q.tolist()
        if velocity is not None:
            state.velocity = velocity.tolist()
        self.state.publish(state)
        self.presses.publish(UInt32(data=presses))
        transforms = []
        for i, (parent, child) in enumerate(zip(links[:-1], links[1:])):
            inverse = parent[:3, :3].T
            transforms.append(self.transform(self.links[i], self.links[i + 1],
                              inverse @ (child[:3, 3] - parent[:3, 3]),
                              inverse @ child[:3, :3], stamp))
        self.tf.sendTransform(transforms)

    def send_currents(self, sample, electrical=None, feedforward=None, force=None, observer_sample=None, estimator=None):
        message = DiagnosticArray()
        message.header.stamp = self.stamp(sample.stamp)
        message.header.frame_id = self.prefix + self.links[0]
        deflection = estimator.deflection if estimator else None
        sigma = estimator.sigma if estimator else None
        observer_bias = observer_sample.expected_iq - sample.expected_iq if observer_sample is not None else None
        filtered = observer_sample.residual if observer_sample is not None else None
        for i, (joint, motor) in enumerate(zip(JOINTS, MOTORS)):
            status = DiagnosticStatus()
            status.name = f"joint_{i + 1}/{joint}"
            status.hardware_id = motor
            status.level = DiagnosticStatus.OK
            status.message = "Simulated current"
            status.values = [KeyValue(key=key, value=str(float(value))) for key, value in
                             (("iq_a", sample.iq[i]), ("id_a", sample.id[i]),
                              ("expected_iq_a", sample.expected_iq[i]), ("residual_iq_a", sample.residual[i]))]
            if electrical is not None:
                values = (("bus_v", electrical.bus_v), ("bus_a", electrical.bus_a),
                          ("motor_c", electrical.motor_c[i]), ("driver_c", electrical.driver_c[i]),
                          ("capacity", electrical.capacity[i]), ("feedforward_nm", feedforward[i]))
                status.values.extend(KeyValue(key=key, value=str(float(value))) for key, value in values)
            if force is not None:
                status.values.append(KeyValue(key="wrench_confidence", value=str(force.confidence)))
            if deflection is not None:
                status.values.extend([KeyValue(key="estimated_deflection_rad", value=str(float(deflection[i]))),
                                      KeyValue(key="position_sigma_rad", value=str(float(sigma[i])))])
            if observer_bias is not None:
                status.values.extend([KeyValue(key="observer_bias_a", value=str(float(observer_bias[i]))),
                                      KeyValue(key="filtered_residual_a", value=str(float(filtered[i])))])
            message.status.append(status)
        self.currents.publish(message)
        if force is not None:
            wrench = WrenchStamped()
            wrench.header.stamp = self.stamp(force.stamp)
            wrench.header.frame_id = message.header.frame_id
            wrench.wrench.force.x, wrench.wrench.force.y, wrench.wrench.force.z = map(float, force.wrench[:3])
            wrench.wrench.torque.x, wrench.wrench.torque.y, wrench.wrench.torque.z = map(float, force.wrench[3:])
            self.wrench.publish(wrench)

    def send_image(self, packet, publish_transform=True):
        captured, pixels, lens, camera = packet
        stamp = self.stamp(captured)
        header = self.prefix + "camera_optical"
        message = Image()
        message.header.stamp, message.header.frame_id = stamp, header
        message.width, message.height = self.width, self.height
        message.encoding, message.step, message.data = "rgb8", self.width * 3, pixels
        info = CameraInfo()
        info.header = message.header
        info.width, info.height = self.width, self.height
        info.distortion_model, info.d = "plumb_bob", [0.] * 5
        fx, cx = self.camera_k[0, 0], self.camera_k[0, 2]
        fy, cy = self.camera_k[1, 1], self.camera_k[1, 2]
        info.k = [fx, 0., cx, 0., fy, cy, 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.]
        right, down, forward = -camera[:, 1], -camera[:, 2], camera[:, 0]
        if publish_transform:
            self.tf.sendTransform(self.transform(self.links[0], "camera_optical", lens,
                                                 np.column_stack((right, down, forward)), stamp))
        self.info.publish(info)
        self.image.publish(message)

    def send_tags(self, packet):
        captured, tags = packet
        stamp = self.stamp(captured)
        markers = []
        for tag_id, position, rotation in tags:
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = self.prefix + self.links[0]
            marker.ns, marker.id = "aruco", tag_id
            marker.type, marker.action = Marker.CUBE, Marker.ADD
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, position)
            marker.pose.orientation.x, marker.pose.orientation.y, marker.pose.orientation.z, marker.pose.orientation.w = map(
                float, Rotation.from_matrix(rotation).as_quat())
            marker.scale.x, marker.scale.y, marker.scale.z = self.tag_size, self.tag_size, .002
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = .2, .9, .6, .9
            marker.lifetime = Duration(nanosec=350_000_000)
            markers.append(marker)
        self.tags.publish(MarkerArray(markers=markers))

    def close(self):
        self.destroy_node()
        rclpy.try_shutdown()
