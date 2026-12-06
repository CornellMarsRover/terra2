#!/usr/bin/env python3
"""Type a word on the URC keyboard.

Start with the camera roughly in front of the top-left tag. The arm then:
  1. centers on the top-left, top-right and bottom-right tags and measures depth
     (depth comes from the camera: the apparent size of each tag)
  2. finds the keyboard plane from those three points
  3. points the tool straight into the keyboard
  4. revisits the tags; equal depths mean that it really is perpendicular
  5. moves in front of each key, presses straight in to the measured plane, backs out

Every arm motion goes through moveit_servo. Moving a joystick stops everything.
"""

import json
import math
import os
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray
from autonomous_typing_package.vision import Board, nearest_to_center
from moveit_servo.client import ArmClient, MoveFailed, show

# Tool pointing straight ahead of the rover with the camera upright.
STRAIGHT_AHEAD = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
SAMPLES = 20
SETTLE_SEC = 0.4


class TypingFailed(RuntimeError):
    """The sequence cannot safely continue."""


class AutonomousTyping(ArmClient):
    def __init__(self):
        super().__init__("autonomous_typing")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.text = str(param("text", "CMR")).upper()
        self.press = bool(param("press", False))
        self.camera_offset = np.array(param("camera_offset", [0.0, 0.0, 0.0]))
        self.tag_spacing = param("tag_spacing", [0.36, 0.13])
        self.key_height = float(param("key_height", 0.0))
        self.hover = float(param("hover_distance", 0.05))
        self.view_distance = float(param("view_distance", 0.15))
        self.press_travel = float(param("press_travel", 0.004))
        self.center_tolerance = float(param("center_tolerance", 0.002))
        self.depth_tolerance = float(param("depth_tolerance", 0.004))
        self.min_start_clearance = float(param("min_start_clearance", 0.15))
        self.min_clearance = float(param("min_clearance", 0.03))
        if self.view_distance + self.camera_offset[2] < self.min_clearance + 0.02:
            raise ValueError("view_distance would put the tool too close to the keyboard")

        path = os.path.join(
            get_package_share_directory("autonomous_typing_package"), "key_position.json"
        )
        with open(path, encoding="utf-8") as stream:
            self.keys = json.load(stream)
        unknown = sorted(set(self.text) - set(self.keys))
        if not self.text or unknown:
            raise ValueError(f"Cannot type {self.text!r}; unknown keys: {unknown}")

        self.tags = []
        self.frame_count = 0
        self.tags_time = -math.inf
        self.create_subscription(PoseArray, "/wrist_camera/tags", self.on_tags, 10)

        # Where the arm was last sent. Measuring uses the encoders instead.
        self.target = None
        self.tool = None

    # ---------------------------------------------------------------- sensors

    def on_tags(self, message):
        self.tags = [
            np.array([p.position.x, p.position.y, p.position.z]) for p in message.poses
        ]
        self.frame_count += 1
        self.tags_time = time.monotonic()

    def settle(self):
        """Hold still, then make sure that the next arm pose is a new one."""
        self.wait(lambda: False, SETTLE_SEC)
        count = self.pose_count
        if not self.wait(lambda: self.pose_count > count, 2.0):
            raise TypingFailed("lost the arm position")

    def see_tag(self, choose=nearest_to_center):
        """Median camera-frame position of one tag, by default the most central."""
        self.settle()
        seen, first, last = [], self.frame_count, self.frame_count

        def collect():
            nonlocal last
            if self.frame_count != last:
                last = self.frame_count
                tag = choose(self.tags)
                if tag is not None:
                    seen.append(tag)
            return len(seen) >= SAMPLES

        if not self.wait(collect, 4.0):
            if last == first:
                raise TypingFailed("no camera frames; is wrist_camera running?")
            raise TypingFailed(
                f"tag seen in only {len(seen)} of {last - first} frames, with the tool at "
                f"{show(self.position)} pointing {self.rotation[:, 2].round(2).tolist()}"
            )
        middle = np.median(seen, axis=0)
        if np.abs(np.array(seen) - middle).max() > 0.02:
            raise TypingFailed(
                "tag position is jumping around; put the tag near the middle of the image"
            )
        return middle

    # ----------------------------------------------------------------- motion

    def go(self, position, tool=None, guard=None):
        self.target = np.array(position, dtype=float)
        self.tool = self.tool if tool is None else tool
        self.move_to(self.target, self.tool, guard)

    def too_close(self):
        """Stop a move if a tag in view shows the tool getting near the keyboard."""
        if time.monotonic() - self.tags_time < 0.3 and any(
            tag[2] + self.camera_offset[2] < self.min_clearance for tag in self.tags
        ):
            return "tool is too close to the keyboard"
        return None

    # --------------------------------------------------------------- sequence

    def measure_tag(self, name):
        """Center on the tag in view. Returns its 3D position and its depth."""
        for _ in range(8):
            tag = self.see_tag()
            if np.hypot(tag[0], tag[1]) < self.center_tolerance:
                break
            self.go(self.target + self.tool @ [tag[0], tag[1], 0.0], guard=self.too_close)
        else:
            raise TypingFailed(f"could not center on the {name} tag")

        point = self.position + self.rotation @ (self.camera_offset + tag)
        depth = float(tag[2]) + self.camera_offset[2]
        self.get_logger().info(f"{name} tag: {depth * 1000:.1f} mm in front of the tool")
        return point, depth

    def face_first_tag(self):
        """Level the tool, aim it straight ahead, and stay in front of the tag."""
        # The tool may start out pointing down, with a lower tag nearer the middle.
        tag = self.see_tag(lambda tags: min(tags, key=lambda t: t[0] + t[1], default=None))
        clearance = tag[2] + self.camera_offset[2]
        if clearance < self.min_start_clearance:
            raise TypingFailed(
                f"tool is {clearance * 100:.0f} cm from the tag; back off to at least "
                f"{self.min_start_clearance * 100:.0f} cm"
            )
        point = self.position + self.rotation @ (self.camera_offset + tag)
        in_front = self.camera_offset + [0.0, 0.0, tag[2]]
        self.go(point - STRAIGHT_AHEAD @ in_front, STRAIGHT_AHEAD)

    def survey(self):
        """Step 1: visit three tags without changing where the tool points."""
        wide, tall = self.tag_spacing
        top_left, _ = self.measure_tag("top-left")
        self.go(self.target + self.tool @ [wide, 0.0, 0.0], guard=self.too_close)
        top_right, _ = self.measure_tag("top-right")
        self.go(self.target + self.tool @ [0.0, tall, 0.0], guard=self.too_close)
        bottom_right, _ = self.measure_tag("bottom-right")
        return self.check_tags([top_left, top_right, bottom_right])

    def check_tags(self, tags):
        for a, b, expected in zip(tags, tags[1:], self.tag_spacing):
            distance = np.linalg.norm(b - a)
            if abs(distance - expected) > 0.03:
                raise TypingFailed(
                    f"tags are {distance * 100:.1f} cm apart but tag_spacing says "
                    f"{expected * 100:.1f} cm"
                )
        return tags

    def find_board(self):
        """Steps 1 to 4. Returns a Board that the tool is perpendicular to."""
        self.face_first_tag()
        tags = self.survey()
        for _ in range(3):
            board = Board.from_tags(*tags)
            tilt = math.degrees(math.acos(np.clip(board.into @ STRAIGHT_AHEAD[:, 2], -1, 1)))
            self.get_logger().info(f"Keyboard is tilted {tilt:.1f} deg from straight ahead")
            if tilt > 25.0:
                raise TypingFailed("keyboard tilt is too large to be right")

            # Closer than the survey: camera depth is more accurate from near.
            in_front = self.camera_offset + [0.0, 0.0, self.view_distance]
            measured = []
            # Bottom-right first, because the arm is already there.
            for name, tag in zip(
                ("bottom-right", "top-right", "top-left"), reversed(tags)
            ):
                self.go(tag - board.rotation @ in_front, board.rotation, self.too_close)
                measured.append(self.measure_tag(name))
            tags = self.check_tags([point for point, _ in reversed(measured)])
            depths = [depth for _, depth in measured]
            spread = max(depths) - min(depths)
            self.get_logger().info(f"Depths agree to {spread * 1000:.1f} mm")
            if spread <= self.depth_tolerance:
                return Board.from_tags(*tags)
        raise TypingFailed("depths at the three tags never matched")

    def type_key(self, board, letter):
        """Step 5 for one key."""
        key = board.key(self.keys[letter])
        above = key - board.into * self.hover
        depth = self.hover - self.key_height
        self.go(above, board.rotation)
        if not self.press:
            self.get_logger().info(f"In front of {letter} (press is off)")
            self.wait(lambda: False, 1.0)
            return
        try:
            self.go(above + board.into * (depth + self.press_travel), board.rotation)
        finally:
            # Back out even if the key stopped the arm short.
            if not any("joystick" in s or s == "STOPPED" for s in self.status):
                self.go(above, board.rotation)
        self.get_logger().info(f"Pressed {letter}")

    def run(self):
        self.connect()
        self.target, self.tool = self.position, self.rotation
        self.get_logger().warning(
            f"Typing {self.text} starts in 3 s. Move a joystick to stop."
        )
        self.wait(lambda: False, 3.0)
        board = self.find_board()
        for letter in self.text:
            self.type_key(board, letter)
        self.get_logger().info(f"Finished typing {self.text}")


def main(args=None):
    rclpy.init(args=args)
    node = AutonomousTyping()
    try:
        node.run()
    except (TypingFailed, MoveFailed) as exc:
        node.get_logger().error(f"Typing stopped: {exc}")
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
