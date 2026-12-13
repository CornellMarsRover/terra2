"""Validate both opt-in camera streams and their Gazebo projection metadata."""
import json
import math
import unittest
import xml.etree.ElementTree as ET

from gripper_cameras import PROFILE, configure


class GripperCameraSetupTests(unittest.TestCase):
    def setUp(self):
        self.profile = json.loads(PROFILE.read_text(encoding="utf-8"))
        self.model = ET.fromstring('<model><link name="wrist_flange"/><joint name="joint_6"/></model>')
        self.arena = ET.fromstring("<world/>")

    def test_both_cameras_have_distinct_optical_frames_and_preserve_arm(self):
        configure(self.model, self.arena, "both", 640, self.profile)
        self.assertIsNotNone(self.model.find("./joint[@name='joint_6']"))
        self.assertEqual(len(self.arena.findall("plugin")), 1)
        sensors = self.model.findall("./link[@name='wrist_flange']/sensor")
        self.assertEqual(len(sensors), 2)
        self.assertNotEqual(sensors[0].findtext("pose"), sensors[1].findtext("pose"))
        for i, sensor in enumerate(sensors, start=1):
            self.assertEqual(sensor.findtext("topic"), f"/terra_gz/gripper/camera_{i}/image_raw")
            self.assertEqual(sensor.findtext("gz_frame_id"), f"gripper_camera_{i}_optical")
            self.assertEqual(sensor.findtext("camera/image/width"), "640")
            self.assertEqual(sensor.findtext("camera/image/height"), "360")
            self.assertAlmostEqual(float(sensor.findtext("camera/clip/near")), .001)
            fx = float(sensor.findtext("camera/lens/intrinsics/fx"))
            fy = float(sensor.findtext("camera/lens/intrinsics/fy"))
            self.assertAlmostEqual(2*math.degrees(math.atan(320/fx)), 66.)
            self.assertAlmostEqual(2*math.degrees(math.atan(180/fy)), 41.)

    def test_single_camera_reuses_sensor_system_and_duplicate_is_rejected(self):
        configure(self.model, self.arena, "2", 320, self.profile)
        configure(self.model, self.arena, "1", 320, self.profile)
        self.assertEqual(len(self.arena.findall("plugin")), 1)
        with self.assertRaisesRegex(ValueError, "Duplicate camera"):
            configure(self.model, self.arena, "1", 320, self.profile)

    def test_articulated_head_carries_camera(self):
        head = ET.SubElement(self.model, "link", name="arm_0610_head")
        configure(self.model, self.arena, "1", 320, self.profile)
        self.assertIsNotNone(head.find("sensor"))
        self.assertIsNone(self.model.find("./link[@name='wrist_flange']/sensor"))
