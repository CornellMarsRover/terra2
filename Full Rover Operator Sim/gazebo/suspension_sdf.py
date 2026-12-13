"""Install physical corner travel in a Gazebo rover, without changing steering wires."""

from dataclasses import asdict
import json
import os
import shlex
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from suspension_force import CORNERS, FourBar, Profile

PLUGIN = "terra::SuspensionSystem"

def build_plugin(output):
    """Build only in the optional simulation output, no system install."""
    source = Path(__file__).with_name("suspension_system.cpp")
    target = output/"libTerraSuspension.so"
    env = os.environ.copy()
    paths = [env.get("PKG_CONFIG_PATH", "")]
    # ROS Jazzy vendors do not add every Gazebo package to pkg-config's path.
    for prefix in env.get("AMENT_PREFIX_PATH","").split(os.pathsep):
        if prefix:
            paths.extend(str(p) for p in sorted((Path(prefix)/"opt").glob("*_vendor/lib/pkgconfig")))
    env["PKG_CONFIG_PATH"] = os.pathsep.join(filter(None,paths))
    try:
        flags = shlex.split(subprocess.check_output(
            ["pkg-config","--cflags","--libs","gz-sim8","gz-plugin2"], text=True, env=env))
        subprocess.run(["c++","-std=c++17","-O2","-shared","-fPIC",str(source),
                        "-o",str(target),*flags], check=True)
    except (OSError, subprocess.CalledProcessError) as exc:
        raise RuntimeError("Physical suspension needs a C++ compiler and gz-sim8 development files") from exc
    return target


def child(root, tag, text=None, **attrs):
    node = ET.SubElement(root, tag, attrs)
    if text is not None:
        node.text = str(text)
    return node


def vect(values):
    return " ".join(f"{float(value):.12g}" for value in values)


def resize_inertial(link, mass):
    old = float(link.findtext("inertial/mass"))
    props = link.find("inertial")
    props.find("mass").text = str(mass)
    for value in props.findall("inertia/*"):
        value.text = str(float(value.text)*mass/old)
    return old


def carrier(model, name, parent, xyz, mass, radius):
    link = child(model, "link", name=name)
    child(link, "pose", vect([*xyz,0.,0.,0.]), relative_to=parent)
    mass_node = child(link, "inertial")
    child(mass_node, "mass", mass)
    inertia = child(mass_node, "inertia")
    for axis in ("ixx","iyy","izz"):
        child(inertia, axis, .4*mass*radius**2)
    return link


def slide(model, name, parent, link, limits, *, stiffness=0., damping=0.):
    joint = child(model, "joint", name=name, type="prismatic")
    child(joint, "parent", parent)
    child(joint, "child", link.get("name"))
    child(joint, "pose", "0 0 0 0 0 0", relative_to=link.get("name"))
    axis = child(joint, "axis")
    child(axis, "xyz", "0 0 1")
    bounds = child(axis, "limit")
    child(bounds, "lower", limits[0])
    child(bounds, "upper", limits[1])
    if stiffness:
        dynamics = child(axis, "dynamics")
        child(dynamics, "spring_stiffness", stiffness)
        child(dynamics, "spring_reference", 0.)
        child(dynamics, "damping", damping)


def reparent(joint, link):
    joint.find("parent").text = link.get("name")
    joint.find("pose").text = "0 0 0 0 0 0"
    joint.find("pose").set("relative_to", link.get("name"))


def install_suspension(model, output, base_geometry, cfg_path, dynamic, *, compiler=build_plugin):
    if not dynamic:
        raise ValueError("Physical suspension requires --dynamic")
    cfg = Profile.read(cfg_path)
    linkage = FourBar.read()
    lo,hi = linkage.travel(cfg)
    base = model.find("link[@name='sim_chassis']")
    original_chassis = float(base.findtext("inertial/mass"))
    moved_mass = 0.
    for corner in CORNERS:
        prefix = corner + "_"
        spec = base_geometry["corners"][corner]
        steer = model.find(f"link[@name='{prefix}steer']")
        wheel = model.find(f"link[@name='{prefix}wheel']")
        steer_joint = model.find(f"joint[@name='{prefix}steer_joint']")
        wheel_joint = model.find(f"joint[@name='{prefix}wheel_joint']")
        # The two middle links carry small but finite inertia. Wheel and steering
        # masses replace (not stack with) the existing provisional estimates.
        total = cfg.corner_unsprung_kg
        moved_mass += resize_inertial(steer,.30*total)
        moved_mass += resize_inertial(wheel,.50*total)
        moved_mass -= total
        seat = spec["steer_xyz"]
        upper = carrier(model,prefix+"suspension_carrier","sim_chassis",seat,.10*total,.060)
        slide(model,prefix+"suspension_joint","sim_chassis",upper,(lo,hi))
        reparent(steer_joint,upper)
        # Tire radial compliance is a separate vertical DOF before the existing
        # wheel roll joint. Ground contact geometry and controller IDs stay intact.
        lower = carrier(model,prefix+"tire_carrier",prefix+"steer",
                        spec["hub_from_steer"],.10*total,.045)
        slide(model,prefix+"tire_deflection_joint",prefix+"steer",lower,
              (0.,cfg.tire_max_deflection_m),stiffness=cfg.tire_stiffness_n_m,
              damping=cfg.tire_damping_n_s_m)
        reparent(wheel_joint,lower)
        # The housing collision rides the upright. Keep the diagonal piece
        # collisions fixed at the exported pose: no unmeasured camber/rocker path.
        housing = next(c for c in base.findall("collision")
                       if "guard_"+corner+"_housing" in c.get("name",""))
        pose = list(map(float,housing.findtext("pose").split()))
        xyz, rot = pose[:3], pose[3:]
        housing.find("pose").text = vect([*(a-b for a,b in zip(xyz,seat,strict=True)),*rot])
        base.remove(housing)
        upper.append(housing)

    new_total = original_chassis+moved_mass
    if new_total <= 10.:
        raise ValueError("Unsprung allocation would leave implausibly little sprung chassis mass")
    resize_inertial(base,new_total)
    snapshot = output/"suspension_runtime.json"
    snapshot.write_text(json.dumps(asdict(cfg),indent=2)+chr(10),encoding="utf-8")
    plugin = child(model,"plugin",name=PLUGIN,filename=str(compiler(output)))
    for key in ("spring_n_m","preload_m","compression_n_s_m","rebound_n_s_m",
                "extended_m","compressed_m","max_wheel_force_n"):
        child(plugin,key,getattr(cfg,key))
    # Inline immutable solver inputs so C++ needs no JSON or extra runtime process.
    child(plugin,"curve"," ".join(vect(row) for row in linkage.rows))
