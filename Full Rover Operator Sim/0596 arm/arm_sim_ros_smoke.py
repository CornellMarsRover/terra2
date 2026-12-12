"""Exercise the arm sim over ROS 2; optionally run the full renderer."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
from time import perf_counter

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped, WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import UInt32
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray

from arm_sim_backlash import ShoulderBacklash
from arm_sim_current import CurrentModel
from arm_sim_dynamics import ActuatorConfig
from arm_sim_advanced_control import estimate_force
from arm_sim_camera import ArmCamera, BOARD_Y, BUTTON_START, BUTTON_Z, DEFAULT_CAMERA_LINK
from arm_sim_ma600 import MA600Channel, MA600Feedback
from arm_sim_model import Arm0596, JOG_AZIMUTH_SPEED, JOG_LINEAR_SPEED, cylindrical_jog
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
    observer.create_subscription(DiagnosticArray, topics + "motor_currents", save("current"), qos_profile_sensor_data)
    observer.create_subscription(WrenchStamped, topics + "estimated_external_wrench", save("wrench"), qos_profile_sensor_data)
    observer.create_subscription(Image, topics + "camera/image_raw", save("image"), qos_profile_sensor_data)
    observer.create_subscription(CameraInfo, topics + "camera/camera_info", save("info"), qos_profile_sensor_data)
    publisher = observer.create_publisher(TwistStamped, topics + "jog", 5)
    buffer = Buffer()
    listener = TransformListener(buffer, observer)
    try:
        until(executor, lambda: publisher.get_subscription_count()
              and bridge.state.get_subscription_count() and bridge.image.get_subscription_count()
              and bridge.info.get_subscription_count() and bridge.currents.get_subscription_count()
              and bridge.wrench.get_subscription_count() and bridge.count_subscribers("/tf"),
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
        model = CurrentModel(arm, actuator=ActuatorConfig.load())
        current = model.sample(revision, measured)
        force = estimate_force(arm.kinematics(measured)[-1], current, model.config, revision)
        bridge.send_currents(current, model.electrical.state, model.torque_feedforward, force)
        until(executor, lambda: len(messages) == 5, "Measured state, RGB, current, wrench and CameraInfo did not arrive")
        statuses = messages["current"].status
        assert len(statuses) == 6
        assert messages["current"].header.stamp == messages["state"].header.stamp
        assert messages["wrench"].header.stamp == messages["state"].header.stamp
        assert "motor_c" in {value.key for value in statuses[0].values}
        np.testing.assert_allclose([messages["wrench"].wrench.force.x, messages["wrench"].wrench.force.y,
                                    messages["wrench"].wrench.force.z], force.wrench[:3])
        np.testing.assert_allclose([float(entry.values[0].value) for entry in statuses], current.iq)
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


def rendered(ekf=False, feedback_rearm=False):
    """Run the stock render loop and verify it with a separate DDS node."""
    if not sys.platform.startswith("linux"):
        raise SystemExit("--rendered requires Linux (or WSL) with a display.")
    if (os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" or
            not os.environ.get("ROS_DOMAIN_ID") or os.environ.get("ROS_STATIC_PEERS")):
        raise SystemExit("Use a dedicated ROS_DOMAIN_ID, LOCALHOST discovery and no ROS_STATIC_PEERS.")
    rclpy.init(args=[])
    observer = Node("arm0596_rendered_smoke")
    executor = SingleThreadedExecutor()
    executor.add_node(observer)
    topics = "/arm0596_sim/"
    messages, images, infos = {}, {}, {}
    tags, pixels = set(), set()

    def key(header):
        return header.stamp.sec, header.stamp.nanosec

    def image(msg):
        sample = bytes(msg.data[::503])
        if msg.encoding == "rgb8" and len(msg.data) == msg.step * msg.height and len(set(sample)) > 3:
            images[key(msg.header)] = msg.header
            pixels.add(sample)

    def info(msg):
        if (msg.width, msg.height) == (320, 240) and msg.k[0] > 0.:
            infos[key(msg.header)] = msg.header.frame_id

    def tag(msg):
        tags.update(marker.id for marker in msg.markers)

    observer.create_subscription(Image, topics + "camera/image_raw", image, qos_profile_sensor_data)
    observer.create_subscription(CameraInfo, topics + "camera/camera_info", info, qos_profile_sensor_data)
    observer.create_subscription(JointState, topics + "joint_states",
                                 lambda msg: messages.__setitem__("state", msg), 5)
    observer.create_subscription(UInt32, topics + "practice_button/press_count",
                                 lambda msg: messages.__setitem__("button", msg), 5)
    observer.create_subscription(MarkerArray, topics + "camera/tags", tag, 5)
    if ekf:
        def diagnostics(msg):
            keys = {"estimated_deflection_rad", "position_sigma_rad", "observer_bias_a", "filtered_residual_a"}
            fields = [{pair.key: float(pair.value) for pair in row.values if pair.key in keys}
                      for row in msg.status]
            if len(fields) == 6 and all(field.keys() == keys and np.isfinite(list(field.values())).all()
                                        and field["position_sigma_rad"] > 0. for field in fields):
                messages["ekf"] = msg

        observer.create_subscription(DiagnosticArray, topics + "motor_currents", diagnostics,
                                     qos_profile_sensor_data)
    pub = observer.create_publisher(TwistStamped, topics + "jog", 5)
    buffer = Buffer()
    listener = TransformListener(buffer, observer)

    def spin_for(seconds, action=lambda: None):
        deadline = perf_counter() + seconds
        while perf_counter() < deadline:
            action()
            executor.spin_once(timeout_sec=.02)

    def send_jog(stale=False, rates=(-.02, .15, 0.)):
        command = TwistStamped()
        command.header.stamp = observer.get_clock().now().to_msg()
        if stale:
            command.header.stamp.sec -= 1
        radial, azimuth, vertical = map(float, rates)
        command.twist.linear.x = radial
        command.twist.angular.z = azimuth
        command.twist.linear.z = vertical
        pub.publish(command)

    def check_button():
        arm = Arm0596()
        # These are known virtual fixture coordinates, not camera measurements.
        standoff = np.array([BUTTON_START - .035, BOARD_Y, BUTTON_Z])
        press = np.array([BUTTON_START + .009, BOARD_Y, BUTTON_Z])
        pivot = arm.offsets[0, :2]
        limits = np.array([JOG_LINEAR_SPEED, JOG_AZIMUTH_SPEED, JOG_LINEAR_SPEED])

        def move_to(target, expected_count):
            deadline, next_send = perf_counter() + 12., 0.
            while perf_counter() < deadline:
                assert process.poll() is None, "Simulator exited during the button test."
                point = arm.forward(np.asarray(messages["state"].position))[1]
                count = messages["button"].data
                assert count <= expected_count, f"Unexpected practice button count: {count}."
                if np.linalg.norm(point - target) <= .0005 and count == expected_count:
                    send_jog(rates=(0., 0., 0.))
                    return
                now = perf_counter()
                if now >= next_send:
                    current, goal = point[:2] - pivot, target[:2] - pivot
                    angle = np.arctan2(current[0] * goal[1] - current[1] * goal[0], current @ goal)
                    error = np.array([np.linalg.norm(goal) - np.linalg.norm(current),
                                      angle, target[2] - point[2]])
                    send_jog(rates=np.clip(5. * error, -limits, limits))
                    next_send = now + 1. / 60
                executor.spin_once(timeout_sec=.01)
            raise AssertionError(f"Button waypoint {target} not reached: tip {point}, count {count}.")

        move_to(standoff, 0)
        move_to(press, 1)
        stamp = key(messages["state"].header)
        spin_for(.6)
        assert key(messages["state"].header) != stamp, "Joint feedback stopped during button hold."
        assert messages["button"].data == 1, "Holding the button counted more than once."
        move_to(standoff, 1)
        move_to(press, 2)
        move_to(standoff, 2)

    def check_feedback_rearm(process):
        # Keep publishing a fresh jog while the local child process is stopped.
        # The feedback watchdog, not the command timeout, must disarm the jog.
        def active():
            send_jog(rates=(0., -.22, 0.))

        before = np.array(messages["state"].position)
        stamp = key(messages["state"].header)
        process.send_signal(signal.SIGSTOP)
        try:
            spin_for(.22, active)
        finally:
            process.send_signal(signal.SIGCONT)
        spin_for(.60, active)
        assert key(messages["state"].header) != stamp, "Joint feedback did not recover."
        held = np.array(messages["state"].position)
        np.testing.assert_allclose(held, before, atol=.0015, rtol=0.,
                                   err_msg="Held jog resumed after feedback loss without neutral input.")
        spin_for(.35, lambda: send_jog(rates=(0., 0., 0.)))
        spin_for(.90, active)
        resumed = np.linalg.norm(np.array(messages["state"].position) - held)
        held_error = np.linalg.norm(held - before)
        assert resumed > .015, "Neutral did not rearm jog."
        print(f"Feedback rearm: held joint drift {held_error:.5f} rad; resumed motion {resumed:.5f} rad.")

    process = None
    try:
        spin_for(.4)
        if pub.get_subscription_count() or observer.count_publishers(topics + "joint_states"):
            raise AssertionError("The test domain already has an arm simulator.")
        sim = Path(__file__).with_name("arm_sim.py")
        command = [sys.executable, str(sim), "--ros", "--vision", "--joint-feedback", "ma600", "--skeleton"]
        if ekf:
            command.extend(["--ekf", "--ma600-delay-ms", "60",
                            "--tuning-config", str(sim.with_name("config") / "pressure_tuning.json")])
        process = subprocess.Popen(command)
        until(executor, lambda: {"state", "button"} <= messages.keys() and images and pub.get_subscription_count(),
              "The desktop did not deliver rendered RGB, joints and button count.", timeout=12.)
        assert len(messages["state"].position) == 6 and messages["button"].data == 0
        if ekf:
            until(executor, lambda: "ekf" in messages and len(messages["state"].velocity) == 6,
                  "Estimator and observer diagnostics or joint velocities did not arrive.")
        base = messages["state"].header.frame_id

        def synchronized_camera():
            for stamp, header in list(images.items())[-20:]:
                if (infos.get(stamp) == header.frame_id and
                        buffer.can_transform(base, header.frame_id, Time.from_msg(header.stamp))):
                    return True
            return False

        until(executor, synchronized_camera, "No matching CameraInfo and TF at the RGB capture time.")
        initial = np.array(messages["state"].position)
        spin_for(1.4, send_jog)
        spin_for(.45)
        settled = np.array(messages["state"].position)
        assert np.linalg.norm(settled - initial) > .002, "Fresh jog did not move the simulated arm."
        spin_for(.40)
        np.testing.assert_allclose(messages["state"].position, settled, atol=.0015, rtol=0.)
        spin_for(.60, lambda: send_jog(stale=True))
        np.testing.assert_allclose(messages["state"].position, settled, atol=.0015, rtol=0.)
        assert len(pixels) > 1, "Rendered camera did not change during the jog."
        assert {12, 27, 42} <= tags, f"Practice tags missing from rendered pixels: {sorted(tags)}."
        if feedback_rearm:
            check_feedback_rearm(process)
        if not ekf:
            check_button()
        process.terminate()
        assert process.wait(timeout=5.) == 0, "The desktop did not shut down cleanly."
        detail = "estimator/observer diagnostics" if ekf else "virtual button"
        print(f"0596 rendered ROS 2 smoke passed: RGB/TF, ArUco, joints, timeout, {detail}, and clean shutdown.")
    finally:
        if process is not None and process.poll() is None:
            process.kill()
            process.wait()
        listener.unregister()
        executor.remove_node(observer)
        observer.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rendered", action="store_true", help="Linux: launch and exercise the real desktop renderer")
    parser.add_argument("--ekf", action="store_true", help="exercise state fusion with delayed MA600 feedback")
    parser.add_argument("--feedback-rearm", action="store_true",
                        help="pause the local sim child and test delayed feedback rearm")
    args = parser.parse_args()
    if args.feedback_rearm and not args.ekf:
        parser.error("--feedback-rearm requires --ekf")
    if args.ekf and not args.rendered:
        parser.error("--ekf requires --rendered")
    rendered(args.ekf, args.feedback_rearm) if args.rendered else main()
