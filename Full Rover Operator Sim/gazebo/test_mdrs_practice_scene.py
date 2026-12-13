"""Guard survey provenance, obstacle geometry, and the flat-world separation."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

from mdrs_practice import DATA, enable_elevation, make


class MdrsPracticeScene(unittest.TestCase):
    def test_ground_and_rocks_share_visual_and_physical_geometry(self):
        spec = json.loads((DATA / "practice.json").read_text())
        with TemporaryDirectory() as directory:
            destination = Path(directory) / "world.sdf"
            make(destination)
            world = ET.parse(destination).getroot().find("world")
            self.assertIsNone(world.find("model[@name='floor']"))
            models = world.findall("model")
            self.assertEqual(len(models), len(spec["rocks"])+1)
            for model in models:
                self.assertEqual(model.findtext("static"), "true")
                visual = model.find("./link/visual/geometry/mesh")
                collision = model.find("./link/collision/geometry/mesh")
                lines = Path(visual.findtext("uri")).read_text().splitlines()
                vertex_count = sum(l.startswith("v ") for l in lines)
                self.assertGreater(vertex_count, 5)
                self.assertEqual(sum(l.startswith("vn ") for l in lines), vertex_count)
                self.assertEqual(ET.tostring(visual), ET.tostring(collision))
                siblings = model.findall("./link/*")
                self.assertEqual(len(siblings), len({child.get("name") for child in siblings}))
            self.assertEqual([float(x) for x in models[1].findtext("pose").split()[:3]],
                             spec["rocks"][0]["xyz"])

    def test_browser_receives_3d_odometry(self):
        with TemporaryDirectory() as directory:
            model = Path(directory) / "rover.sdf"
            model.write_text('<sdf><model><plugin name="gz::sim::systems::OdometryPublisher"/>'
                             '</model></sdf>', encoding="utf-8")
            enable_elevation(model)
            self.assertEqual(ET.parse(model).getroot().findtext(".//plugin/dimensions"), "3")
