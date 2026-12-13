"""Mount the ARM-0617 pair of nominal Camera Module 3 feeds in Gazebo."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from make_world import world


PROFILE = (Path(__file__).resolve().parents[1] / "0596 arm" / "arm_0596_description"
           / "urdf" / "gripper_cameras.json")


def configure(model, arena, selection, width, profile):
    if selection not in ("1", "2", "both") or width not in (320, 640):
        raise ValueError("Pick camera 1, 2, or both; use width 320 or 640")
    # The articulated profile declares a head whose neutral frame equals
    # the wrist frame. The same measured mount therefore applies to both.
    parent = model.find("./link[@name='arm_0610_head']")
    if parent is None:
        parent = model.find(f"./link[@name='{profile['parent_link']}']")
    if parent is None:
        raise ValueError("Gripper camera parent link not found")
    height = width * 9 // 16
    hfov, vfov = [math.radians(profile[f"{axis}_fov_deg"]) for axis in ("horizontal", "vertical")]
    fx, fy = width / (2 * math.tan(hfov / 2)), height / (2 * math.tan(vfov / 2))
    if arena.find("./plugin[@name='gz::sim::systems::Sensors']") is None:
        arena.append(ET.fromstring('''
          <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
            <render_engine>ogre2</render_engine></plugin>'''))

    for index in ("1", "2") if selection == "both" else (selection,):
        name = f"gripper_camera_{index}"
        if parent.find(f"./sensor[@name='{name}']") is not None:
            raise ValueError(f"Duplicate camera: {name}")
        namespace = f"/terra_gz/gripper/camera_{index}"
        mount = profile["mounts"][index]
        pose = " ".join(map(str, (*mount["xyz_m"], *map(math.radians, mount["rpy_deg"]))))
        parent.append(ET.fromstring(f'''
          <sensor name="{name}" type="camera">
            <pose>{pose}</pose><always_on>true</always_on><update_rate>15</update_rate>
            <topic>{namespace}/image_raw</topic><gz_frame_id>{name}_optical</gz_frame_id>
            <camera><camera_info_topic>{namespace}/camera_info</camera_info_topic>
              <horizontal_fov>{hfov}</horizontal_fov>
              <image><width>{width}</width><height>{height}</height><format>R8G8B8</format>
                <anti_aliasing>0</anti_aliasing></image>
              <clip><near>{profile['near_m']}</near><far>25</far></clip>
              <lens><intrinsics><fx>{fx}</fx><fy>{fy}</fy>
                <cx>{(width-1)/2}</cx><cy>{(height-1)/2}</cy><s>0</s>
              </intrinsics></lens>
            </camera>
          </sensor>'''))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("world", type=Path)
    parser.add_argument("selection", choices=("1", "2", "both"))
    parser.add_argument("--width", type=int, choices=(320, 640), default=320)
    args = parser.parse_args()
    model = ET.parse(args.model)
    arena = ET.parse(args.world) if args.world.exists() else ET.ElementTree(ET.fromstring(world(None)))
    profile = json.loads(PROFILE.read_text(encoding="utf-8"))
    configure(model.getroot().find("model"), arena.getroot().find("world"),
              args.selection, args.width, profile)
    for tree, path in ((model, args.model), (arena, args.world)):
        ET.indent(tree)
        tree.write(path, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
