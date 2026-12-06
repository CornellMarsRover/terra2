#!/usr/bin/env python3
"""Simulated tilted keyboard: camera images and key presses."""

import json
import math
import os

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from autonomous_typing_package.vision import Board
from moveit_servo.kinematics import matrix_from_quaternion, rotation


class SimKeyboard(Node):
    def __init__(self):
        super().__init__("sim_keyboard")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.camera_offset = np.array(param("camera_offset", [0.0, 0.0, 0.0]))
        self.camera_matrix = np.array(
            param("camera_matrix", [518.08, 0.0, 345.59, 0.0, 524.63, 259.48, 0.0, 0.0, 1.0])
        ).reshape(3, 3)
        self.marker_size = param("marker_size", 0.02)
        self.key_height = param("key_height", 0.0)
        wide, tall = param("tag_spacing", [0.36, 0.13])
        yaw, pitch, roll = map(math.radians, param("tilt_deg", [6.0, 8.0, 2.0]))
        ahead = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
        self.board = Board(
            np.array(param("center", [0.06, 0.68, 0.27])),
            rotation((0, 0, 1), yaw) @ rotation((1, 0, 0), pitch)
            @ rotation((0, 1, 0), roll) @ ahead,
        )
        self.tags = [
            np.array([sx * wide / 2, sy * tall / 2, 0.0])
            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        ]
        path = os.path.join(
            get_package_share_directory("autonomous_typing_package"), "key_position.json"
        )
        with open(path, encoding="utf-8") as stream:
            self.keys = {
                name: np.array([key["x"], key["y"]]) * 0.01
                for name, key in json.load(stream).items()
            }

        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
        self.marker_images = [
            cv2.copyMakeBorder(
                draw(dictionary, i + 1, 480), 80, 80, 80, 80, cv2.BORDER_CONSTANT, value=255
            )
            for i in range(4)
        ]
        self.pressed = None
        self.image_pub = self.create_publisher(Image, "/sim/image", 5)
        self.key_pub = self.create_publisher(String, "/sim/key_pressed", 10)
        self.create_subscription(PoseStamped, "/servo_node/tip_pose", self.on_tip, 10)

    def on_tip(self, message):
        p, o = message.pose.position, message.pose.orientation
        tip = np.array([p.x, p.y, p.z])
        tool = matrix_from_quaternion((o.x, o.y, o.z, o.w))
        self.publish_image(tip + tool @ self.camera_offset, tool)
        self.check_press(tip)

    def on_board(self, point):
        return self.board.rotation.T @ (point - self.board.center)

    def publish_image(self, camera, tool):
        scale = 3  # draw large, then shrink, so that tag edges are not jagged
        image = np.full((480 * scale, 640 * scale), 150, np.uint8)
        half = self.marker_size / 2.0 * 640 / 480  # includes the white border
        for tag, marker in zip(self.tags, self.marker_images):
            corners = [tag + [x * half, y * half, 0] for x, y in
                       ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            seen = [tool.T @ (self.board.center + self.board.rotation @ c - camera)
                    for c in corners]
            if min(c[2] for c in seen) < 0.01:
                continue
            pixels = np.array(
                [((self.camera_matrix @ c / c[2])[:2] + 0.5) * scale - 0.5 for c in seen],
                np.float32,
            )
            source = np.array([[0, 0], [639, 0], [639, 639], [0, 639]], np.float32)
            warp = cv2.getPerspectiveTransform(source, pixels)
            cv2.warpPerspective(
                marker, warp, (640 * scale, 480 * scale), dst=image, flags=cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_TRANSPARENT,
            )
        image = cv2.resize(image, (640, 480), interpolation=cv2.INTER_AREA)
        noise = np.random.normal(0, 3, image.shape)
        image = np.clip(image + noise, 0, 255).astype(np.uint8)
        message = Image(height=480, width=640, encoding="mono8", step=640)
        message.data = image.tobytes()
        self.image_pub.publish(message)

    def check_press(self, tip):
        spot = self.on_board(tip)
        depth = spot[2] + self.key_height
        if depth < 0.0:
            self.pressed = None
        elif depth > 0.002 and self.pressed is None:
            name, miss = min(
                ((k, np.linalg.norm(spot[:2] - at)) for k, at in self.keys.items()),
                key=lambda item: item[1],
            )
            self.pressed = name if miss < 0.008 else "MISS"
            self.key_pub.publish(String(data=self.pressed))
            self.get_logger().info(
                f"KEY {self.pressed} ({miss * 1000:.1f} mm from the center of {name})"
            )


def main(args=None):
    rclpy.init(args=args)
    node = SimKeyboard()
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
