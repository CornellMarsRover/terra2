#!/usr/bin/env python3
"""USB wrist camera: video feed, ArUco detection and tag depth.

Out: /wrist_camera/tags (PoseArray): tag centers in meters, x right, y down,
         z depth from the camera. Published for every frame, empty if no tags.
     /wrist_camera/debug (Image): the feed with tags and depths drawn on it

Reopens the camera if it is unplugged or stops sending frames.
"""

import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from autonomous_typing_package.vision import TagDetector, annotate

WIDTH, HEIGHT = 640, 480  # must match the calibration


def open_camera(device):
    """device is a number such as 0 or a path such as /dev/video0."""
    source = int(device) if str(device).isdigit() else str(device)
    capture = cv2.VideoCapture(source)
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return capture


class WristCamera(Node):
    def __init__(self):
        super().__init__("wrist_camera")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.device = str(param("camera_device", "/dev/video0"))
        self.window = bool(param("show_window", False))
        self.detector = TagDetector(
            float(param("marker_size", 0.02)),
            param("camera_matrix", [518.08, 0.0, 345.59, 0.0, 524.63, 259.48, 0.0, 0.0, 1.0]),
            param("distortion", [0.0, 0.0, 0.0, 0.0, 0.0]),
        )
        self.tags_pub = self.create_publisher(PoseArray, "/wrist_camera/tags", 10)
        self.debug_pub = self.create_publisher(Image, "/wrist_camera/debug", 2)
        image_topic = str(param("image_topic", ""))
        if image_topic:
            self.create_subscription(
                Image, image_topic, self.on_image, qos_profile_sensor_data
            )
        else:
            threading.Thread(target=self.read_camera, daemon=True).start()

    def on_image(self, message):
        """Images from another node, used by the simulation."""
        if message.encoding not in ("mono8", "bgr8"):
            self.get_logger().error(
                f"Unsupported encoding {message.encoding}", throttle_duration_sec=5.0
            )
            return
        rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
        if message.encoding == "mono8":
            frame = cv2.cvtColor(rows[:, : message.width].copy(), cv2.COLOR_GRAY2BGR)
        else:
            frame = rows[:, : message.width * 3].reshape(message.height, message.width, 3)
            frame = frame.copy()
        self.process(frame)

    def read_camera(self):
        while rclpy.ok():
            capture = open_camera(self.device)
            if capture.isOpened():
                self.get_logger().info(f"Camera {self.device} is open")
                misses = 0
                while rclpy.ok() and misses < 10:
                    ok, frame = capture.read()
                    misses = 0 if ok else misses + 1
                    if ok:
                        self.process(frame, rotate=True)
            capture.release()
            if rclpy.ok():
                self.get_logger().error(
                    f"No video from {self.device}; trying again in 1 s",
                    throttle_duration_sec=5.0,
                )
                time.sleep(1.0)

    def process(self, frame, rotate=False):
        if frame.shape[:2] != (HEIGHT, WIDTH):
            self.get_logger().error(
                f"Camera gives {frame.shape[1]}x{frame.shape[0]}, but the calibration is "
                f"for {WIDTH}x{HEIGHT}. Depths would be wrong, so frames are ignored.",
                throttle_duration_sec=5.0,
            )
            return
        stamp = self.get_clock().now().to_msg()
        # Detect in the original image so the camera calibration still applies.
        tags = self.detector.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        camera_matrix = self.detector.camera_matrix
        if rotate:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
            image_corner = np.array([WIDTH - 1, HEIGHT - 1])
            tags = [
                (number, position * [-1, -1, 1], image_corner - corners)
                for number, position, corners in tags
            ]
            camera_matrix = camera_matrix.copy()
            camera_matrix[:2, 2] = image_corner - camera_matrix[:2, 2]
        message = PoseArray()
        message.header.stamp = stamp
        message.header.frame_id = "wrist_camera"
        for _, position, _ in tags:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, position)
            message.poses.append(pose)
        self.tags_pub.publish(message)

        if not self.window and self.debug_pub.get_subscription_count() == 0:
            return
        annotate(frame, tags, camera_matrix)
        debug = Image(height=HEIGHT, width=WIDTH, encoding="bgr8", step=WIDTH * 3)
        debug.header = message.header
        debug.data = frame.tobytes()
        self.debug_pub.publish(debug)
        if self.window:
            cv2.imshow("wrist camera", frame)
            cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = WristCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
