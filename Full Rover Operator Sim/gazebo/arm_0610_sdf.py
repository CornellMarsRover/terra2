"""Opt-in CAD gripper contact model for Gazebo; all plant settings are explicit."""

from dataclasses import dataclass
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class ContactProfile:
    min_jaw_m: float
    max_jaw_m: float
    jaw_mass_kg: float
    max_speed_m_s: float
    force_per_jaw_n: float
    friction: float
    head_mass_kg: float
    head_max_speed_rad_s: float
    head_torque_limit_nm: float
    calibrated: bool

    @classmethod
    def read(cls, path):
        cfg = cls(**json.loads(path.read_text(encoding="utf-8")))
        data = (cfg.min_jaw_m, cfg.max_jaw_m, cfg.jaw_mass_kg,
                cfg.max_speed_m_s, cfg.force_per_jaw_n, cfg.friction,
                cfg.head_mass_kg, cfg.head_max_speed_rad_s, cfg.head_torque_limit_nm)
        if not all(math.isfinite(v) for v in data):
            raise ValueError("Nonfinite ARM-0610 contact profiles are invalid")
        if not (0. <= cfg.min_jaw_m < cfg.max_jaw_m <= .04394):
            raise ValueError("Travel exceeds the model's provisional geometry envelope")
        if not (min(data[2:5]+data[6:]) > 0 and cfg.friction >= 0):
            raise ValueError("Use positive mass, speed and force, and nonnegative friction")
        if cfg.calibrated is not False:
            raise ValueError("This gripper setup is not a calibrated hardware model")
        return cfg


def add(parent, tag, value=None, **attrs):
    out = ET.SubElement(parent, tag, **attrs)
    if value is not None:
        out.text = str(value)
    return out


def values(v):
    return " ".join(f"{x:.12g}" for x in v)


def euler_zyx(rotation):
    # SDF pose angles are roll, pitch, yaw.
    return (math.atan2(rotation[2, 1], rotation[2, 2]),
            math.asin(-rotation[2, 0]),
            math.atan2(rotation[1, 0], rotation[0, 0]))


def mesh_visual(parent, name, path):
    visual = add(parent, "visual", name=name)
    add(add(add(visual, "geometry"), "mesh"), "uri", path)
    material = add(visual, "material")
    add(material, "ambient", ".12 .27 .69 1")
    add(material, "diffuse", ".14 .30 .72 1")


def install_gripper(model, output, source, profile, dynamic):
    """Append joint and collision semantics without changing the six-joint arm API."""
    if not dynamic:
        raise ValueError("Movable gripper requires a dynamic rover model")
    geometry = json.loads((source / "geometry.json").read_text(encoding="utf-8"))
    origin = np.asarray(geometry["origin_m"])
    frame = np.asarray(geometry["axes_flange"])
    assets = {}
    for side in ("base", "head", "left", "right"):
        file = (source / f"arm_0610_{side}.stl").resolve(strict=True)
        target = output / file.name
        target.symlink_to(file)
        assets[side] = target
    flange = model.find("./link[@name='wrist_flange']")
    original = [v for v in flange.findall("visual")
                if Path(v.findtext("geometry/mesh/uri", default="")).name == "arm_arm_0610_gripper.stl"]
    if len(original) != 1:
        raise ValueError("Expected one original fixed gripper visual")
    flange.remove(original[0])
    mesh_visual(flange, "arm_0610_base", assets["base"])

    head_name = "arm_0610_head"
    head = add(model, "link", name=head_name)
    add(head, "pose", "0 0 0 0 0 0", relative_to="wrist_flange")
    mesh_visual(head, head_name, assets["head"])
    add_box_inertia(head, profile.head_mass_kg, *geometry["head"]["bounds_m"])
    joint = add(model, "joint", name=head_name+"_tilt", type="revolute")
    add(joint, "parent", "wrist_flange")
    add(joint, "child", head_name)
    add(joint, "pose", values([*geometry["head_pivot_wrist_m"],0,0,0]), relative_to=head_name)
    axis = add(joint, "axis")
    add(axis, "xyz", values(geometry["head_axis_wrist"]))
    add_limits(axis, *geometry["head_limit_rad"], profile.head_torque_limit_nm, profile.head_max_speed_rad_s)
    add_controller(model, head_name+"_tilt", "/terra_gz/gripper/head_rad", profile.head_torque_limit_nm,
                   kp=40., kd=2.)

    # The opt-in model needs the Contact system when spawned in empty.sdf.
    add(model, "plugin", name="gz::sim::systems::Contact",
        filename="gz-sim-contact-system")
    for side, sign in (("left", -1), ("right", 1)):
        name = f"arm_0610_{side}"
        link = add(model, "link", name=name)
        add(link, "pose", "0 0 0 0 0 0", relative_to=head_name)
        mesh_visual(link, name, assets[side])
        # One compact flat pad per jaw. The pose and contact footprint come
        # from the registered STEP faces; soft-pad deformation is not modeled.
        (x0,z0), (x1,z1) = geometry[side]["pad_face_bounds_xz_m"]
        thickness = .008  # Effective proxy behind the CAD face, not a pad specification.
        face = geometry[side]["pad_face_m"]
        center = origin + frame @ [(x0+x1)*.5, face + sign*thickness*.5, (z0+z1)*.5]
        pose = values([*center, *euler_zyx(frame)])
        dimensions = (x1-x0, thickness, z1-z0)
        add_box_inertia(link, profile.jaw_mass_kg, *geometry[side]["bounds_m"])
        collision = add(link, "collision", name=name+"_pad")
        add(collision, "pose", pose)
        add(add(add(collision, "geometry"), "box"), "size", values(dimensions))
        friction = add(add(add(collision, "surface"), "friction"), "ode")
        add(friction, "mu", profile.friction)
        add(friction, "mu2", profile.friction)
        sensor = add(link, "sensor", name=f"{name}_contact", type="contact")
        add(sensor, "always_on", "true")
        contact = add(sensor, "contact")
        add(contact, "collision", name+"_pad")
        # Harmonic Contact reads the nested topic, not sensor/topic.
        add(contact, "topic", f"/terra_gz/gripper/contact/{side}")

        joint = add(model, "joint", name=name+"_slide", type="prismatic")
        add(joint, "parent", head_name)
        add(joint, "child", name)
        add(joint, "pose", "0 0 0 0 0 0", relative_to=name)
        axis = add(joint, "axis")
        add(axis, "xyz", values(-sign*frame[:, 1]))
        add_limits(axis, profile.min_jaw_m, profile.max_jaw_m,
                   profile.force_per_jaw_n, profile.max_speed_m_s)
        # Matching targets are symmetric commands, not proof of rigid rack coupling under load.
        add_controller(model, name+"_slide", "/terra_gz/gripper/travel_m", profile.force_per_jaw_n,
                       kp=1000., kd=6.)


def add_box_inertia(link, mass, lo, hi):
    # Bounds-based inertia is a trial estimate; replace with material-assigned CAD props.
    lo, hi = np.asarray(lo), np.asarray(hi)
    x,y,z = hi-lo
    inertial = add(link, "inertial")
    add(inertial, "pose", values([*(lo+hi)/2, 0,0,0]))
    add(inertial, "mass", mass)
    inertia = add(inertial, "inertia")
    for tag, term in (("ixx",y*y+z*z),("iyy",x*x+z*z),("izz",x*x+y*y)):
        add(inertia, tag, mass*term/12.)


def add_limits(axis, lower, upper, effort, velocity):
    limit = add(axis, "limit")
    for field, value in (("lower",lower),("upper",upper),("effort",effort),("velocity",velocity)):
        add(limit, field, value)


def add_controller(model, joint, topic, output_limit, *, kp, kd):
    controller = add(model, "plugin", name="gz::sim::systems::JointPositionController",
                     filename="gz-sim-joint-position-controller-system")
    for field, value in (("joint_name",joint),("topic",topic),("p_gain",kp),("d_gain",kd),
                         ("cmd_max",output_limit),("cmd_min",-output_limit),
                         ("use_velocity_commands","false")):
        add(controller, field, value)
