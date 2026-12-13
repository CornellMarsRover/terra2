#!/usr/bin/env python3
"""Loopback browser controls backed by actual Gazebo joint/odometry feedback."""
import argparse
import math
import os
import sys
from pathlib import Path
from threading import Thread
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from arm_0610_sdf import ContactProfile
from compose_model import ARM_JOINTS, COMMANDS, STEER_JOINTS, WHEEL_JOINTS
from gripper_operator import tool_target
from drive_ramp import ramp_wheels
from position_reset import reset_pose
from suspension_feedback import suspension_state
from suspension_force import Profile
from suspension_tuning import SuspensionTuning

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "operator-station" / "ros_sim"))
from gateway import make_server, Gateway
from model import Sim, RADII


class Controls(Node):
    def __init__(self, gateway, pilot=False, gripper_profile=None, compliant_drive=False):
        super().__init__("terra_gazebo_controls")
        self.gateway = gateway
        self.sim = Sim()  # target generation; never authoritative for position or velocity
        self.last_tick = monotonic()
        self.last_joint = self.last_odom = -1e9
        self.joints, self.velocities = {}, {}
        self.odom = None
        self.was_ready = False
        self.last_mode = None
        self.drive_speed = [0.] * len(WHEEL_JOINTS)
        self.compliant_drive = compliant_drive
        self.command_pub = {j: self.create_publisher(Float64, f"/terra_gz/cmd/{j}", 5)
                           for j in COMMANDS}
        self.gripper_profile = gripper_profile
        self.gripper_last_jog = -1e9
        self.gripper_cmd = (self.create_publisher(Float64, "/terra_gz/gripper/travel_m", 5)
                            if gripper_profile else None)
        self.head_cmd = (self.create_publisher(Float64, "/terra_gz/gripper/head_rad", 5)
                         if gripper_profile else None)
        self.jaw_load = None
        if gripper_profile is not None:
            from ros_gz_interfaces.msg import Contacts
            from gripper_load import JawLoadFeedback

            self.jaw_load = JawLoadFeedback()
            load_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            for side in ("left", "right"):
                self.create_subscription(Contacts, f"/terra_gz/gripper/contact/{side}",
                    lambda msg, side=side: self.jaw_load.update(side, msg, received_at=monotonic()), load_qos)
        self.create_subscription(JointState, "/terra_gz/joints", self.read_joints,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, "/terra_gz/odom", self.read_odom,
                                 qos_profile_sensor_data)
        self.create_timer(.025, self.tick)
        self.pilot_seq = 0
        if pilot:
            self.create_subscription(Twist, "/terra_gz/pilot_input", self.pilot, qos_profile_sensor_data)

    def pilot(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(map(math.isfinite, values)):
            return
        self.pilot_seq += 1
        # Use the browser command validator and watchdog without starting its HTTP server.
        self.gateway.accept(dict(client="native-pilot-local", seq=self.pilot_seq,
                                 mode="drive" if any(values) else "stop",
                                 motion=dict(zip(("x", "y", "w"), values)), events=[]))

    def read_joints(self, msg):
        p = dict(zip(msg.name, msg.position))
        if not all(j in p and math.isfinite(p[j]) for j in COMMANDS):
            return
        self.joints = p
        self.velocities = dict(zip(msg.name, msg.velocity))
        self.last_joint = monotonic()

    def read_odom(self, msg):
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        t = msg.twist.twist
        v = [p.x, p.y, p.z, o.x, o.y, o.z, o.w, t.linear.x, t.linear.y, t.angular.z]
        if all(map(math.isfinite, v)):
            self.odom = msg
            self.last_odom = monotonic()

    def send(self, name, value):
        self.command_pub[name].publish(Float64(data=float(value)))

    def tick(self):
        now = monotonic()
        dt = now - self.last_tick
        self.last_tick = now
        mode, raw, events, _ = self.gateway.take(now)
        ready = now - min(self.last_joint, self.last_odom) < .5
        if not ready:
            self.drive_speed = [0.] * len(WHEEL_JOINTS)
            for name in WHEEL_JOINTS:
                self.send(name, 0.)
            with self.gateway.lock:
                self.gateway.state = {}
            self.was_ready = False
            return

        if not self.was_ready or (mode == "arm" and self.last_mode != "arm"):
            for i, j in enumerate(ARM_JOINTS):
                self.sim.q[i] = min(self.sim.hi[i], max(self.sim.lo[i], self.joints[j]))
        self.was_ready = True
        self.last_mode = mode
        # Start the first jog from measured jaw travel, including after ROS commands.
        grip_feedback = None
        if self.gripper_profile is not None:
            left = self.joints.get("arm_0610_left_slide", math.nan)
            right = self.joints.get("arm_0610_right_slide", math.nan)
            if math.isfinite(left) and math.isfinite(right):
                lo, hi = self.gripper_profile.min_jaw_m, self.gripper_profile.max_jaw_m
                grip_feedback = max(0., min(1., (hi - (left + right) / 2) / (hi - lo)))
                if now - self.gripper_last_jog > .2:
                    self.sim.grip = grip_feedback
        old_grip = self.sim.grip
        absolute_grip = False
        for event in events:
            tool = tool_target(event) if mode == "arm" and grip_feedback is not None else None
            if tool is None:
                self.sim.event(event)
            elif tool[0] == "head":
                self.head_cmd.publish(Float64(data=tool[1]))
            else:
                self.sim.grip = tool[1]
                absolute_grip = True
        for m, j in zip(self.sim.modules, STEER_JOINTS, strict=True):
            m["angle"] = self.joints[j]
        self.sim.tick(raw, mode, dt)
        if grip_feedback is not None and (absolute_grip or self.sim.grip != old_grip):
            # Open/close in arm mode, or use explicit arm nudge events.
            self.gripper_last_jog = now
            self.gripper_cmd.publish(Float64(data=lo + (hi - lo) * (1. - self.sim.grip)))
        targets, steer_targets, feedback = [], [], []
        for m, steer, roll, radius in zip(
                self.sim.modules, STEER_JOINTS, WHEEL_JOINTS, RADII, strict=True):
            a = self.joints[steer]
            error = math.remainder(m["angle"] - a, math.tau)
            # Taper wheel speed while the measured steering catches up.
            targets.append(m["speed"] * max(0., math.cos(error))**3)
            steer_targets.append(a + error)
            v = self.velocities.get(roll, 0.)
            feedback.append({"angle": a, "roll": self.joints[roll],
                             "speed": v * radius if math.isfinite(v) else 0.})
        self.drive_speed = (ramp_wheels(self.drive_speed, targets, dt, mode == "drive")
                            if self.compliant_drive else targets)
        for steer, roll, angle, speed, radius in zip(
                STEER_JOINTS, WHEEL_JOINTS, steer_targets, self.drive_speed, RADII, strict=True):
            self.send(steer, angle)
            self.send(roll, speed / radius)
        # Keep the last arm target in drive/stop instead of feeding measured jitter
        # back through a servo. Synchronize on first fresh data and on mode changes.
        for j, target in zip(ARM_JOINTS, self.sim.q, strict=True):
            self.send(j, target)
        p, o = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        twist = self.odom.twist.twist
        contact = None
        if self.jaw_load is not None:
            sample = self.jaw_load.sample(now)
            contact = {"valid": bool(sample.has_contact), "force_n": float(max(sample.left_n, sample.right_n)),
                       "current_a": float(sample.load_current_a), "rumble": float(sample.rumble)}
        head_rad = self.joints.get("arm_0610_head_tilt", math.nan) if self.gripper_profile else math.nan
        state = {
            "head_rad": float(head_rad) if math.isfinite(head_rad) else None,
            "jaw_slide_m": [float(left), float(right)] if grip_feedback is not None else None,
            "contact": contact,
            "suspension": suspension_state(self.joints, self.velocities),
            "x": p.x, "y": p.y, "z": p.z,
            "body_roll": math.atan2(2*(o.w*o.x + o.y*o.z), 1-2*(o.x*o.x + o.y*o.y)),
            "body_pitch": math.asin(max(-1., min(1., 2*(o.w*o.y - o.z*o.x)))),
            "terrain": os.environ.get("TERRA_GZ_TERRAIN", "flat"),
            "heading": math.atan2(2*(o.w*o.z + o.x*o.y), 1-2*(o.y*o.y+o.z*o.z)),
            "q": [self.joints[j] for j in ARM_JOINTS],
            "wheels": feedback, "twist": [twist.linear.x, twist.linear.y, twist.angular.z],
            "grip": self.sim.grip if grip_feedback is None else grip_feedback, "limited": bool(self.sim.limited),
            "cameras": False, "backend": "gazebo",
        }
        with self.gateway.lock:
            self.gateway.state = state


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=4174)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--gripper-profile", type=Path)
    parser.add_argument("--suspension-profile", type=Path)
    parser.add_argument("--spawn", type=float, nargs=4, default=(0.,0.,.025,0.))
    args = parser.parse_args()
    if args.pilot and os.environ.get("ROS_DOMAIN_ID") != "181":
        raise SystemExit("Native pilot requires isolated ROS domain 181.")
    if os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise SystemExit("Run via the isolated Gazebo launcher.")
    gateway = Gateway({})
    server = None
    if not args.pilot:
        tuning = SuspensionTuning(Profile.read(args.suspension_profile)) if args.suspension_profile else None
        server = make_server(gateway, args.port, suspension=tuning,
                             reset=lambda: reset_pose(args.spawn, gateway.latest))
        Thread(target=server.serve_forever, daemon=True).start()
    rclpy.init()
    profile = ContactProfile.read(args.gripper_profile) if args.gripper_profile else None
    node = Controls(gateway, pilot=args.pilot, gripper_profile=profile,
                    compliant_drive=args.suspension_profile is not None)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if server is not None:
            server.shutdown()
            server.server_close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
