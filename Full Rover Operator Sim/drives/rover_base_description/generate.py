"""Generate the non-arm rover URDF. No external Python packages required."""
import argparse
import json
import math
import re
from hashlib import sha1
from pathlib import Path
from xml.etree import ElementTree as ET


def fmt(values):
    return " ".join(f"{v:.12g}" for v in values)


def child(node, tag, **attrs):
    return ET.SubElement(node, tag, attrs)


def origin(node, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    child(node, "origin", xyz=fmt(xyz), rpy=fmt(rpy))


def vect(data, n):
    if len(data) != n or not all(math.isfinite(float(v)) for v in data):
        raise ValueError(f"Expected {n} finite numbers, got {data}")
    return tuple(map(float, data))


def shape(link, kind, name, attrs, xyz=(0, 0, 0), rpy=(0, 0, 0), color=None):
    node = child(link, kind)
    origin(node, xyz, rpy)
    child(child(node, "geometry"), name, **attrs)
    if color:
        rgba = {"body": ".34 .41 .46 1", "rubber": ".10 .12 .13 1",
                "metal": ".50 .55 .59 1"}.get(color, color)
        rgba = fmt(vect(rgba.split(), 4))
        child(child(node, "material", name="cad_" + sha1(rgba.encode()).hexdigest()[:10]),
              "color", rgba=rgba)
    return node


def joint(robot, name, kind, parent, link, xyz, axis=None, rpy=(0, 0, 0)):
    node = child(robot, "joint", name=name, type=kind)
    child(node, "parent", link=parent)
    child(node, "child", link=link)
    origin(node, xyz, rpy)
    if axis:
        child(node, "axis", xyz=fmt(axis))


def build(cfg, out_dir):
    robot = ET.Element("robot", name="rover_base")
    robot.append(ET.Comment("Simulation geometry only. No calibrated inertials or hardware control."))
    base = child(robot, "link", name="sim_chassis")
    links = {"sim_chassis": (base, (0, 0, 0), "body")}
    mount = vect(cfg["arm_mount"], 3)
    child(robot, "link", name="arm_mount")
    joint(robot, "arm_mount_joint", "fixed", "sim_chassis", "arm_mount", mount,
          rpy=vect((0, 0, cfg.get("arm_mount_yaw", 0)), 3))
    for box in cfg["body_boxes"]:
        pos, dim = vect(box["xyz"], 3), vect(box["size"], 3)
        if min(dim) <= 0:
            raise ValueError("Body box dimensions must be positive")
        shape(base, "collision", "box", {"size": fmt(dim)}, pos)
    # Fitted to the visible suspension pieces. Keep open gaps instead of
    # enclosing the entire wheelbase in a box so appropriately low rocks clear.
    for proxy in cfg.get("suspension_collision", ()):
        pos = vect(proxy["xyz"], 3)
        kind = proxy["kind"]
        if kind == "box":
            dims = vect(proxy["size"], 3)
            attrs = {"size": fmt(dims)}
        elif kind == "cylinder":
            dims = vect((proxy["radius"], proxy["length"]), 2)
            attrs = dict(zip(("radius", "length"), map(lambda x: fmt((x,)), dims), strict=True))
        else:
            raise ValueError(f"Unsupported suspension collision: {kind}")
        if min(dims) <= 0:
            raise ValueError("Suspension collision dimensions must be positive")
        yaw = vect((0, 0, proxy.get("yaw", 0)), 3)
        shape(base, "collision", kind, attrs, pos, yaw).set("name", "guard_" + proxy["name"])
    corners = {"front_left", "front_right", "rear_left", "rear_right"}
    if set(cfg["corners"]) != corners:
        raise ValueError("Provide four distinct named corners")
    for side, spec in cfg["corners"].items():
        steer_xyz = vect(spec["steer_xyz"], 3)
        hub_xyz = vect(spec["hub_from_steer"], 3)
        radius, width = vect([spec["radius"], spec["width"]], 2)
        if min(radius, width) <= 0:
            raise ValueError(f"{side}: radius and width must be positive")
        steer, tire = side + "_steer", side + "_wheel"
        steer_link = child(robot, "link", name=steer)
        wheel = child(robot, "link", name=tire)
        joint(robot, steer + "_joint", "continuous", "sim_chassis", steer, steer_xyz, (0, 0, 1))
        joint(robot, tire + "_joint", "continuous", steer, tire, hub_xyz, (0, 1, 0))
        links[steer] = (steer_link, steer_xyz, "metal")
        links[tire] = (wheel, tuple(a+b for a, b in zip(steer_xyz, hub_xyz)), "rubber")
        attrs = {"radius": fmt((radius,)), "length": fmt((width,))}
        # URDF cylinders point along local +Z; rotate onto the wheel's +Y axle.
        shape(wheel, "collision", "cylinder", attrs, rpy=(-math.pi/2, 0, 0))
        for interface in spec.get("sim_interface", ()):
            kind = interface["kind"]
            dims = ({"size": fmt(vect(interface["size"], 3))} if kind == "box" else
                    {"radius": fmt((interface["radius"],)),
                     "length": fmt((interface["length"],))})
            shape(steer_link, "visual", kind, dims, vect(interface["xyz"], 3), color="metal")
        if tire not in cfg["meshes"]:
            shape(wheel, "visual", "cylinder", attrs, rpy=(-math.pi/2, 0, 0), color="rubber")

    unknown = set(cfg["meshes"]) - links.keys()
    if unknown:
        raise ValueError(f"Unknown links in meshes: {sorted(unknown)}")
    if not cfg["meshes"].get("sim_chassis"):
        raise ValueError("Provide at least one chassis visual mesh")
    for name, items in cfg["meshes"].items():
        link, link_at_zero, color = links[name]
        if not items:
            raise ValueError(f"{name}: use an omitted entry for an unavailable mesh")
        for item in items:
            path = item["file"]
            if not re.fullmatch(r"meshes/[a-zA-Z0-9_./-]+\.(?:stl|obj|dae)", path, flags=re.I):
                raise ValueError(f"Unsupported mesh path: {path}")
            base_dir = (out_dir / "meshes").resolve()
            mesh = (out_dir / path).resolve()
            if not mesh.is_relative_to(base_dir) or not mesh.is_file() or not mesh.stat().st_size:
                raise ValueError(f"Place a nonempty {path} next to the output URDF")
            scale = float(item.get("metres_per_unit", 1))
            if not math.isfinite(scale) or scale <= 0:
                raise ValueError(f"Invalid mesh units: {path}")
            frame = item["frame"]
            xyz = vect(item.get("xyz", (0, 0, 0)), 3)
            rpy = vect(item.get("rpy", (0, 0, 0)), 3)
            if frame == "assembly":
                xyz = tuple(a-b for a, b in zip(xyz, link_at_zero))
            elif frame != "link":
                raise ValueError(f"Unknown mesh frame {frame!r}")
            shape(link, "visual", "mesh", {"filename": path, "scale": fmt([scale]*3)}, xyz, rpy, item.get("rgba", color))
    ET.indent(robot)
    return ET.ElementTree(robot)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("config", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    config = json.loads(args.config.read_text())
    build(config, args.output.parent).write(args.output, encoding="utf-8", xml_declaration=True)
