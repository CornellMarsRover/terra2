#!/usr/bin/env python3
"""Generate the fixed-pose DRV-0706 + 0596 Gazebo model for a spawn smoke test."""
import argparse
import json
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "drives" / "rover_base_description"
ARM = ROOT / "0596 arm" / "arm_0596_description"


def compose(output: Path) -> None:
    if any(output.iterdir()):
        raise ValueError("Use an empty output directory")
    base = ET.parse(BASE / "rover_base.urdf").getroot()
    arm = ET.parse(ARM / "urdf" / "arm_0596.urdf").getroot()
    base.set("name", "terra_rover")
    # Keep one rigid mount and reuse the seated position measured for the operator station.
    base.remove(base.find("./link[@name='arm_mount']"))
    mount = base.find("./joint[@name='arm_mount_joint']")
    mount.find("child").set("link", "base_link")
    pose = json.loads((BASE / "rover_base.json").read_text(encoding="utf-8"))
    mount.find("origin").attrib.update(
        xyz=" ".join(map(str, pose["arm_mount"])),
        rpy=f"0 0 {pose['arm_mount_yaw']}",
    )

    for tree, root, prefix in [(base, BASE, "chassis"), (arm, ARM, "arm")]:
        for mesh in tree.findall(".//mesh"):
            filename = mesh.get("filename").removeprefix("package://arm_0596_description/")
            src = (root / filename).resolve()
            if not src.is_relative_to(root.resolve()) or not src.is_file():
                raise ValueError(f"Missing/invalid mesh: {src}")
            link = output / f"{prefix}_{src.name}"
            link.symlink_to(src)
            mesh.set("filename", str(link))

    for part in arm:
        base.append(part)
    shoulder = base.find("./joint[@name='joint_2']")
    shoulder.set("type", "revolute")
    ET.SubElement(shoulder, "limit", lower=str(math.radians(-76.62)),
                  upper=str(math.radians(103.38)), effort="1", velocity="1")

    # SDFormat's URDF converter discards dynamic links with no inertial. These
    # placeholders are only for conversion; the smoke fixture is made static.
    for link in base.findall("./link"):
        if link.find("inertial") is None:
            inertial = ET.SubElement(link, "inertial")
            ET.SubElement(inertial, "mass", value="1")
            ET.SubElement(inertial, "inertia", ixx="0.01", iyy="0.01", izz="0.01",
                          ixy="0", ixz="0", iyz="0")

    source = output / "terra_rover.urdf"
    ET.ElementTree(base).write(source, encoding="utf-8", xml_declaration=True)
    converted = subprocess.run(["gz", "sdf", "-p", str(source)], check=True,
                               text=True, stdout=subprocess.PIPE)
    sdf = ET.fromstring(converted.stdout)
    model = sdf.find("./model")
    static = model.find("static")
    if static is None:
        static = ET.SubElement(model, "static")
    static.text = "true"
    visual_count = sum(visual.find("geometry/mesh") is not None
                       for visual in model.findall(".//visual"))
    if visual_count != 22 or len(model.findall("./joint")) != 14:
        raise RuntimeError("Gazebo conversion lost rover meshes or movable joints")
    final = output / "terra_rover.sdf"
    ET.indent(sdf)
    ET.ElementTree(sdf).write(final, encoding="utf-8", xml_declaration=True)
    print(f"{final}: {visual_count} CAD visuals, 14 movable joints declared")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    compose(cli.parse_args().output.resolve(strict=True))
