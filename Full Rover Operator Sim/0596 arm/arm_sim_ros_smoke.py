"""Exercise the installed sim ROS 2 interfaces without a desktop or hardware."""

from time import perf_counter

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_ros import Buffer, TransformListener

from arm_sim_backlash import ShoulderBacklash
from arm_sim_camera import ArmCamera, DEFAULT_CAMERA_LINK
from arm_sim_ma600 import MA600Channel, MA600Feedback
from arm_sim_model import Arm0596, cylindrical_jog
from arm_sim_ros import RosBridge


def until(executor, condition, message, timeout=4.):
    deadline = perf_counter() + timeout
    while perf_counter() < deadline:
        executor.spin_once(timeout_sec=.02)
        if condition():
            return
    raise AssertionError(message)


def main():
    rclpy.init()
    arm, camera = Arm0596(), ArmCamera()
    plant = ShoulderBacklash(arm, np.deg2rad(.55), feedback=MA600Feedback(), channel=MA600Channel())
    bridge = RosBridge(320, 240, camera, arm)
    observer = Node("arm0596_smoke")
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(observer)
    messages = {}
    topics = "/arm0596_sim/"
    def save(key):
        return lambda msg: messages.__setitem__(key, msg)

    observer.create_subscription(JointState, topics + "joint_states", save("state"), 5)
    observer.create_subscription(Image, topics + "camera/image_raw", save("image"), qos_profile_sensor_data)
    observer.create_subscription(CameraInfo, topics + "camera/camera_info", save("info"), qos_profile_sensor_data)
    publisher = observer.create_publisher(TwistStamped, topics + "jog", 5)
    buffer = Buffer()
    listener = TransformListener(buffer, observer)
    try:
        until(executor, lambda: publisher.get_subscription_count()
              and bridge.state.get_subscription_count() and bridge.image.get_subscription_count()
              and bridge.info.get_subscription_count() and bridge.count_subscribers("/tf"),
              "ROS discovery did not finish")
        message = TwistStamped()
        message.twist.linear.x = .025
        stamp = bridge.stamp()
        message.header.stamp = stamp
        publisher.publish(message)
        until(executor, lambda: bridge.read() is not None, "Fresh jog was not delivered")

        previous_q = plant.refresh(perf_counter())
        plant.allow_jog(False)
        axes, _ = bridge.read()
        point = arm.forward(previous_q)[1]
        target = cylindrical_jog(point, arm.offsets[0, :2], axes, .06)
        motion = arm.solve(target, previous_q, locked=(3, 5))
        measured, blocked = plant.move(motion.q, .06)
        assert motion.converged and not blocked
        revision = perf_counter()
        measured = plant.refresh(revision)
        assert np.linalg.norm(measured - previous_q) > 0.
        links = arm.forward(measured)[0]
        lens, frame = camera.pose(links[arm.links.index(DEFAULT_CAMERA_LINK)])
        width, height = 320, 240
        bridge.send_state(measured, links, 0, sample_at=revision)
        bridge.send_image((revision, bytes(width * height * 3), lens, frame))
        until(executor, lambda: len(messages) == 3, "Measured state, RGB and CameraInfo did not arrive")
        image_stamp = Time.from_msg(messages["image"].header.stamp)
        assert messages["image"].header == messages["info"].header
        assert messages["state"].header.stamp == messages["image"].header.stamp
        np.testing.assert_allclose(messages["state"].position, measured, atol=1e-12)
        optical_id = messages["image"].header.frame_id
        base_id = messages["state"].header.frame_id
        until(executor, lambda: buffer.can_transform(base_id, optical_id, image_stamp),
              "Camera TF did not match the image timestamp")
        result = buffer.lookup_transform(base_id, optical_id, image_stamp).transform.translation
        np.testing.assert_allclose([result.x, result.y, result.z], lens, atol=1e-12)

        until(executor, lambda: bridge.read() is None, "The jog watchdog did not stop motion", .75)
        message.header.stamp = bridge.stamp(perf_counter() - 1.)
        publisher.publish(message)
        executor.spin_once(timeout_sec=.10)
        executor.spin_once(timeout_sec=.10)
        assert bridge.read() is None, "A replayed stale jog restarted motion"
        print("0596 ROS 2 smoke passed: jog, measured joints, RGB, CameraInfo, TF and command timeout")
    finally:
        listener.unregister()
        executor.remove_node(observer)
        executor.remove_node(bridge)
        observer.destroy_node()
        bridge.close()
        executor.shutdown()


if __name__ == "__main__":
    main()
