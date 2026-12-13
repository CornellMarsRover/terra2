"""Put a fixed 40 mm test piece between the open ARM-0610 jaws."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from arm_0610_sdf import values


GEOMETRY = (Path(__file__).resolve().parents[1] / "0596 arm" / "arm_0596_description"
            / "meshes" / "arm_0610_contact" / "geometry.json")
POSE = re.compile(r"^\s*- Pose \[ XYZ \(m\) \] \[ RPY \(rad\) \]:[ \t]*\n"
                  r"\s*\[([^\]]+)\]\s*\n\s*\[([^\]]+)\]", re.MULTILINE)


def pose_matrix(output):
    """Parse only the live pose entry, ignoring the link inertial pose."""
    match = POSE.search(output)
    if not match:
        raise ValueError("Gazebo did not report a live pose")
    numbers = np.asarray([float(value) for row in match.groups() for value in row.split()])
    if numbers.shape != (6,) or not np.isfinite(numbers).all():
        raise ValueError("Gazebo returned an invalid pose")
    pose = np.eye(4)
    pose[:3, 3] = numbers[:3]
    pose[:3, :3] = Rotation.from_euler("xyz", numbers[3:]).as_matrix()
    return pose


def live_pose(*args):
    return pose_matrix(subprocess.run(["gz", "model", "-m", "terra_rover", *args],
                                      check=True, capture_output=True, text=True, timeout=8).stdout)


def target_pose(model, head, geometry):
    """Put the specimen at the center of the two pad faces' shared footprint."""
    frame = np.eye(4)
    frame[:3, 3] = np.asarray(geometry["origin_m"])
    frame[:3, :3] = np.asarray(geometry["axes_flange"])
    left, right = (np.asarray(geometry[side]["pad_face_bounds_xz_m"]) for side in ("left", "right"))
    low, high = np.maximum(left[0], right[0]), np.minimum(left[1], right[1])
    center = (low + high) / 2
    point = frame @ [center[0], 0., center[1], 1.]
    frame[:3, 3] = point[:3]
    return model @ head @ frame


def specimen_sdf(pose):
    rpy = Rotation.from_matrix(pose[:3, :3]).as_euler("xyz")
    return f"""<sdf version="1.9"><model name="arm0610_contact_specimen">
      <static>true</static><pose>{values([*pose[:3, 3], *rpy])}</pose>
      <link name="fixture"><collision name="block"><geometry><box>
        <size>.025 .040 .030</size></box></geometry></collision>
        <visual name="block"><geometry><box><size>.025 .040 .030</size></box></geometry>
          <material><ambient>.91 .58 .14 1</ambient><diffuse>.98 .65 .2 1</diffuse></material>
        </visual></link></model></sdf>"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    frame = target_pose(live_pose("--pose"), live_pose("-l", "arm_0610_head"),
                        json.loads(GEOMETRY.read_text(encoding="utf-8")))
    sdf = specimen_sdf(frame)
    ET.fromstring(sdf)
    args.output.write_text(sdf, encoding="utf-8")
    reply = subprocess.run(["gz", "service", "-s", "/world/empty/create",
                            "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
                            "--timeout", "5000", "--req", "sdf_filename: " + json.dumps(str(args.output))],
                           check=True, capture_output=True, text=True, timeout=8)
    if not re.search(r"\bdata: true\b", reply.stdout):
        raise RuntimeError(f"Gazebo did not create the contact specimen: {reply.stdout}")
    print("40 mm contact specimen seated in the open jaws.", flush=True)


if __name__ == "__main__":
    main()
