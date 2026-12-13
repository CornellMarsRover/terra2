#!/usr/bin/env python3
"""Generate the fixed-pose DRV-0706 + 0596 Gazebo model for a spawn smoke test."""
import argparse
import json
import math
import os
import struct
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "drives" / "rover_base_description"
ARM = ROOT / "0596 arm" / "arm_0596_description"


MODULES = ("front_left", "front_right", "rear_left", "rear_right")
ARM_JOINTS = tuple(f"joint_{i}" for i in range(1, 7))
STEER_JOINTS = tuple(f"{s}_steer_joint" for s in MODULES)
WHEEL_JOINTS = tuple(f"{s}_wheel_joint" for s in MODULES)
COMMANDS = {**dict.fromkeys(ARM_JOINTS + STEER_JOINTS, "position"),
            **dict.fromkeys(WHEEL_JOINTS, "velocity")}
HOME = (0., -.35, .7, 0., -.4, 0.)


def plugin(model, name, filename, tags):
    system = ET.SubElement(model, "plugin", name="gz::sim::systems::" + name,
                           filename="gz-sim-" + filename + "-system")
    for key, value in tags.items():
        ET.SubElement(system, key).text = str(value)


def add_control_systems(model):
    for i, key in enumerate(ARM_JOINTS + STEER_JOINTS):
        plugin(model, "JointPositionController", "joint-position-controller",
               {"joint_name": key, "topic": f"/terra_gz/cmd/{key}",
                "initial_position": HOME[i] if i < len(HOME) else 0.,
                "use_velocity_commands": "true", "cmd_max": 2., "cmd_min": -2.})
    for key in WHEEL_JOINTS:
        plugin(model, "JointController", "joint-controller",
               {"joint_name": key, "topic": f"/terra_gz/cmd/{key}"})
    plugin(model, "JointStatePublisher", "joint-state-publisher",
           {"topic": "/terra_gz/joints", "update_rate": float(os.getenv("TERRA_GZ_JOINT_HZ", "100"))})
    plugin(model, "OdometryPublisher", "odometry-publisher",
           {"odom_topic": "/terra_gz/odom", "odom_frame": "sim_odom",
            "robot_base_frame": "sim_chassis", "odom_publish_frequency": 30})


def approximate_inertia(link, dynamic):
    name = link.get("name")
    # Low-order estimates for a controls preview, not measurements.
    props = {
        "sim_chassis": (42, (0., 0., .49), (.72, .72, .26)),
        "base_link": (2.2, (0.04, 0., .02), (.19, .19, .05)),
        "base_yaw_link": (2.0, (0., 0., .06), (.15, .15, .15)),
        "lower_arm_link": (3.0, (-.04, .01, .17), (.12, .12, .36)),
        "elbow_link": (1.7, (.03, 0., .05), (.14, .13, .15)),
        "upper_arm_link": (2.3, (.13, 0., .04), (.28, .10, .10)),
        "wrist_link": (1.1, (.06, 0., 0.), (.14, .10, .10)),
        "wrist_flange": (.6, (0., 0., 0.), (.09, .09, .07)),
    }
    defaults = ((3., (0., 0., 0.), (.28, .115, .28)) if name.endswith("_wheel")
                else (1.5, (0., 0., .017), (.11, .12, .15)))
    mass, xyz, (x, y, z) = props.get(name, defaults) if dynamic else (
        1., (0., 0., 0.), (.245, .245, .245))
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "origin", xyz=" ".join(map(str, xyz)))
    ET.SubElement(inertial, "mass", value=str(mass))
    ET.SubElement(inertial, "inertia", ixx=str(mass * (y*y + z*z) / 12),
                  iyy=str(mass * (x*x + z*z) / 12), izz=str(mass * (x*x + y*y) / 12),
                  ixy="0", ixz="0", iyz="0")


def render_stl(src, out):
    # The CAD OBJ exports are already triangulated. STL prevents the renderer
    # from overriding the SDF colors with the OBJ loader's plain white default.
    points = []
    triangle = struct.Struct("<12fH")
    with src.open("rb") as stream, out.open("wb") as mesh:
        mesh.write(bytes(84))
        count = 0
        for line in stream:
            if line.startswith(b"v "):
                points.append(tuple(map(float, line.split()[1:4])))
            elif line.startswith(b"f "):
                tokens = line.split()[1:]
                if len(tokens) != 3:
                    raise ValueError(f"Non-triangular CAD face: {src}")
                a, b, c = (points[int(v.split(b"/")[0])-1] for v in tokens)
                u = tuple(y-x for x, y in zip(a, b))
                v = tuple(y-x for x, y in zip(a, c))
                n = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0])
                scale = math.sqrt(sum(q*q for q in n)) or 1.
                mesh.write(triangle.pack(*(q/scale for q in n), *a, *b, *c, 0))
                count += 1
        if not count:
            raise ValueError(f"Empty CAD mesh: {src}")
        mesh.seek(80)
        mesh.write(struct.pack("<I", count))


def compose(output: Path, dynamic=False, gripper_profile: Path | None = None,
            suspension_profile: Path | None = None) -> None:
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

    colors = {}
    for tree, root, prefix in [(base, BASE, "chassis"), (arm, ARM, "arm")]:
        for visual in tree.findall(".//visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            filename = mesh.get("filename").removeprefix("package://arm_0596_description/")
            src = (root / filename).resolve()
            if not src.is_relative_to(root.resolve()) or not src.is_file():
                raise ValueError(f"Missing/invalid mesh: {src}")
            link = output / f"{prefix}_{src.stem}.stl"
            mesh.set("filename", str(link))
            material = visual.find("material/color")
            if material is not None:
                colors[link.name] = material.get("rgba")
            else:
                colors[link.name] = ("0.74 0.42 0.16 1" if src.stem in {"wrist_flange", "base_yaw_link"}
                                     else "0.46 0.52 0.57 1")
            if src.suffix == ".obj":
                render_stl(src, link)
            else:
                link.symlink_to(src)

    for part in arm:
        base.append(part)
    # CAD zero is not vertical: +13.38 degrees is the center of the +/-90-degree travel.
    shoulder = base.find("./joint[@name='joint_2']")
    shoulder.set("type", "revolute")
    ET.SubElement(shoulder, "limit", lower=str(math.radians(-76.62)),
                  upper=str(math.radians(103.38)), effort="120", velocity="2.0")

    for link in base.findall("./link"):
        if link.find("inertial") is None:
            approximate_inertia(link, dynamic)

    source = output / "terra_rover.urdf"
    ET.ElementTree(base).write(source, encoding="utf-8", xml_declaration=True)
    converted = subprocess.run(["gz", "sdf", "-p", str(source)], check=True,
                               text=True, stdout=subprocess.PIPE)
    sdf = ET.fromstring(converted.stdout)
    model = sdf.find("./model")
    for visual in model.findall(".//visual"):
        uri = visual.findtext("geometry/mesh/uri")
        if not uri:
            continue
        material = visual.find("material")
        if material is not None:
            visual.remove(material)
        material = ET.SubElement(visual, "material")
        rgba = colors[Path(uri).name]
        ET.SubElement(material, "ambient").text = rgba
        ET.SubElement(material, "diffuse").text = rgba
        ET.SubElement(material, "specular").text = "0.06 0.06 0.06 1"
    static = model.find("static")
    if static is None:
        static = ET.SubElement(model, "static")
    static.text = "false" if dynamic else "true"
    if dynamic:
        add_control_systems(model)
    visual_count = sum(visual.find("geometry/mesh") is not None
                       for visual in model.findall(".//visual"))
    # gz sdf may rewrite the URDF visual name; the mesh and parent must survive.
    gripper = any(Path(uri).name == "arm_arm_0610_gripper.stl" for uri in
                  (mesh.text for mesh in model.findall(
                      "./link[@name='wrist_flange']/visual/geometry/mesh/uri")))
    if visual_count != 23 or not gripper or len(model.findall("./joint")) != 14:
        raise RuntimeError("Gazebo conversion lost rover meshes or movable joints")
    if gripper_profile is not None:
        from arm_0610_sdf import ContactProfile, install_gripper

        install_gripper(model, output, ARM / "meshes" / "arm_0610_contact",
                        ContactProfile.read(gripper_profile), dynamic)
        visual_count += 3  # Replaces one fixed visual with four split ones.
    if suspension_profile is not None:
        from suspension_sdf import install_suspension

        install_suspension(model, output, pose, suspension_profile, dynamic)
    joints = len(model.findall("./joint"))
    final = output / "terra_rover.sdf"
    ET.indent(sdf)
    ET.ElementTree(sdf).write(final, encoding="utf-8", xml_declaration=True)
    print(f"{final}: {visual_count} CAD visuals, {joints} movable joints declared")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("--dynamic", action="store_true")
    cli.add_argument("--gripper-profile", type=Path,
                     help="opt-in uncalibrated ARM-0610 jaw-contact trial")
    cli.add_argument("--suspension-profile", type=Path,
                     help="opt-in CAD-derived sprung wheel and tire contact dynamics")
    args = cli.parse_args()
    compose(args.output.resolve(strict=True), args.dynamic, args.gripper_profile, args.suspension_profile)
