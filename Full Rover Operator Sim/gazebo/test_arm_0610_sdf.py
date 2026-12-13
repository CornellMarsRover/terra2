"""Verify the opt-in Gazebo model keeps the wrist and six arm joints intact."""
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from arm_0610_sdf import ContactProfile, install_gripper

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / "0596 arm" / "arm_0596_description" / "meshes" / "arm_0610_contact"


class GripperSdfTests(unittest.TestCase):
    def setUp(self):
        self.model = ET.fromstring("""
          <model><link name="wrist_flange"><visual name="legacy">
            <geometry><mesh><uri>/tmp/arm_arm_0610_gripper.stl</uri></mesh></geometry>
          </visual></link>
          <joint name="joint_6" type="revolute"><parent>wrist_link</parent><child>wrist_flange</child></joint>
          </model>
        """)
        self.profile = ContactProfile.read(HERE / "gripper_contact_trial.example.json")

    def test_gripper_uses_two_contact_pads_and_preserves_wrist(self):
        original = ET.tostring(self.model.find("joint[@name='joint_6']"))
        with tempfile.TemporaryDirectory() as tmp:
            install_gripper(self.model, Path(tmp), SOURCE, self.profile, True)
            self.assertEqual(ET.tostring(self.model.find("joint[@name='joint_6']")), original)
            self.assertIsNone(self.model.find("link[@name='wrist_flange']/visual[@name='legacy']"))
            axes = []
            for side in ("left","right"):
                name = f"arm_0610_{side}"
                link=self.model.find(f"link[@name='{name}']")
                joint=self.model.find(f"joint[@name='{name}_slide']")
                self.assertEqual(joint.findtext("parent"), "arm_0610_head")
                self.assertEqual(joint.get("type"), "prismatic")
                self.assertEqual(link.find("pose").get("relative_to"), "arm_0610_head")
                self.assertEqual(float(joint.findtext("axis/limit/upper")), .04)
                dims=list(map(float, link.findtext("collision/geometry/box/size").split()))
                np.testing.assert_allclose(dims, (.048895,.008,.03835), atol=1e-6)
                axes.append(np.fromstring(joint.findtext("axis/xyz"), sep=" "))
                self.assertTrue(Path(link.findtext("visual/geometry/mesh/uri")).is_file())
            np.testing.assert_allclose(axes[0], -axes[1], atol=1e-12)
            self.assertAlmostEqual(np.linalg.norm(axes[0]),1.)
            head = self.model.find("joint[@name='arm_0610_head_tilt']")
            self.assertEqual(head.findtext("parent"), "wrist_flange")
            self.assertEqual(head.get("type"),"revolute")
            self.assertAlmostEqual(float(head.findtext("axis/limit/lower")), -np.pi/2)
            self.assertEqual(float(head.findtext("axis/limit/upper")), 0.)
            self.assertIsNotNone(self.model.find("plugin[@name='gz::sim::systems::Contact']"))
            for side in ("left","right"):
                contact = self.model.find(f"link[@name='arm_0610_{side}']/sensor/contact")
                self.assertEqual(contact.findtext("collision"),f"arm_0610_{side}_pad")
                self.assertEqual(contact.findtext("topic"),f"/terra_gz/gripper/contact/{side}")
            self.assertEqual({x.findtext("topic") for x in self.model.findall("plugin") if x.find("topic") is not None},
                             {"/terra_gz/gripper/travel_m","/terra_gz/gripper/head_rad"})

    def test_disabled_for_static_terrain(self):
        with self.assertRaises(ValueError):
            install_gripper(self.model, Path("not used"), SOURCE, self.profile, False)
