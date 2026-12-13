"""Generate the Chrome-driving Gazebo world from the shared MDRS scene asset."""
import argparse
import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np

from make_world import world


DATA = Path(__file__).with_name("terrain") / "mdrs"


def add(node, tag, value=None, **attributes):
    element = ET.SubElement(node, tag, **attributes)
    element.text = value
    return element


def mesh(node, filename, scale=None):
    element = add(add(node, "geometry"), "mesh")
    add(element, "uri", str(filename.resolve()))
    if scale:
        add(element, "scale", " ".join(map(str, scale)))


def write_mesh(filename, vertices, faces, uv=None):
    # DART requires one normal per indexed mesh vertex, even on a collider.
    points = np.asarray(vertices, dtype=float)
    faces = np.asarray(faces, dtype=int)
    triangles = points[faces]
    face_normals = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
    normals = np.zeros_like(points)
    for i in range(3):
        np.add.at(normals, faces[:, i], face_normals)
    lengths = np.linalg.norm(normals, axis=1)
    normals[lengths < 1e-12] = (0., 0., 1.)
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    with filename.open("w", encoding="ascii", newline="\n") as out:
        if uv is not None:
            out.write("mtllib mdrs-practice.mtl\no surveyed_ground\nusemtl naip_ground\n")
        for x,y,z in points:
            out.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
        if uv is not None:
            for u,v in uv:
                out.write(f"vt {u:.8f} {v:.8f}\n")
        for x,y,z in normals:
            out.write(f"vn {x:.8f} {y:.8f} {z:.8f}\n")
        for a,b,c in faces:
            refs = (f"{i}/{i}/{i}" if uv is not None else f"{i}//{i}" for i in (a+1,b+1,c+1))
            out.write("f " + " ".join(refs) + "\n")

def make(output):
    with (DATA / "practice.json").open(encoding="utf-8") as source:
        asset = json.load(source)
    sdf = ET.fromstring(world(None))
    arena = sdf.find("world")
    floor = arena.find("./model[@name='floor']")
    arena.remove(floor)
    add(arena.find("scene"), "grid", "false")
    arena.find("scene/ambient").text = ".60 .59 .58 1"
    arena.find("scene/background").text = ".66 .76 .83 1"
    arena.find("scene/shadows").text = "false"
    arena.find("light/cast_shadows").text = "false"
    ground_asset = output.parent / "mdrs-practice.obj"
    rock_asset = output.parent / "mdrs-rock.obj"
    texture = output.parent / "mdrs-practice-naip.jpg"
    shutil.copyfile(DATA/"ortho.jpg", texture)
    (output.parent/"mdrs-practice.mtl").write_text(
        "newmtl naip_ground\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nillum 1\nmap_Kd mdrs-practice-naip.jpg\n",
        encoding="ascii")
    east0,north0,east1,north1 = asset["texture_bounds_m"]
    vertices = [(x*.01,y*.01,z*.01) for x,y,z in asset["vertices_cm"]]
    uv = [((x-east0)/(east1-east0),(y-north0)/(north1-north0)) for x,y,_ in vertices]
    write_mesh(ground_asset, vertices, asset["triangles"], uv)
    write_mesh(rock_asset, asset["rock_vertices"], asset["rock_triangles"])

    model = add(arena, "model", name="mdrs_survey_ground")
    add(model, "static", "true")
    surface = add(model, "link", name="surface")
    mesh(add(surface, "visual", name="survey"), ground_asset)
    mesh(add(surface, "collision", name="survey_contact"), ground_asset)

    for i, item in enumerate(asset["rocks"]):
        model = add(arena, "model", name=f"practice_rock_{i:02d}")
        add(model, "static", "true")
        add(model, "pose", " ".join(map(str, (*item["xyz"], 0., 0., math.radians(item["yaw_deg"])))))
        link = add(model, "link", name="rock")
        visual = add(link, "visual", name="rock")
        mesh(visual, rock_asset, item["scale"])
        material = add(visual, "material")
        tone = (".57 .44 .33 1", ".63 .50 .37 1", ".47 .36 .29 1")[i % 3]
        add(material, "ambient", tone)
        add(material, "diffuse", tone)
        mesh(add(link, "collision", name="rock_contact"), rock_asset, item["scale"])
    ET.indent(sdf)
    ET.ElementTree(sdf).write(output, encoding="utf-8", xml_declaration=True)
    print(f"MDRS training area: {len(vertices)} terrain vertices, {len(asset['rocks'])} solid training rocks")


def enable_elevation(model_path):
    tree = ET.parse(model_path)
    plugin = next((p for p in tree.findall(".//plugin")
                   if p.get("name", "").endswith("::OdometryPublisher")), None)
    if plugin is None:
        raise ValueError("Terrain browser mode requires an odometry publisher")
    dimensions = plugin.find("dimensions")
    if dimensions is None:
        dimensions = ET.SubElement(plugin, "dimensions")
    dimensions.text = "3"
    ET.indent(tree)
    tree.write(model_path, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--rover", type=Path, help="Enable 3D pose on the simulated rover")
    args = parser.parse_args()
    make(args.output)
    if args.rover:
        enable_elevation(args.rover)
