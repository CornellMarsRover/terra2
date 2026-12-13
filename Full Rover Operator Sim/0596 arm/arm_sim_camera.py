"""CAD-mounted arm camera pose and fixed targets for the standalone sim."""

import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


# Shared with Chrome: lens apex fitted to the STL dome beside the Pi.
_CAMERA_DIR = Path(__file__).resolve().parent / "arm_0596_description" / "urdf"
_ARM_CAMERA_PROFILE = json.loads((_CAMERA_DIR / "arm_camera.json").read_text(encoding="utf-8"))
DEFAULT_CAMERA_LINK = _ARM_CAMERA_PROFILE["parent_link"]
DEFAULT_CAMERA_XYZ = tuple(_ARM_CAMERA_PROFILE["xyz_m"])
DEFAULT_CAMERA_RPY = tuple(_ARM_CAMERA_PROFILE["rpy_deg"])
DEFAULT_CAMERA_FOV = _ARM_CAMERA_PROFILE["vertical_fov_deg"]
# ARM-0617 / ARM-0610 Camera_module_3_std_model_simple :1 and :2.
# Use the lens dome centreline at its front surface as the CAD optical origin.
# Local camera +X looks out of the lens and +Z points away from the ribbon socket.
_GRIPPER_CAMERA_PROFILE = json.loads((
    _CAMERA_DIR / "gripper_cameras.json"
).read_text(encoding="utf-8"))
GRIPPER_CAMERA_LINK = _GRIPPER_CAMERA_PROFILE["parent_link"]
GRIPPER_CAMERA_HFOV = _GRIPPER_CAMERA_PROFILE["horizontal_fov_deg"]
GRIPPER_CAMERA_VFOV = _GRIPPER_CAMERA_PROFILE["vertical_fov_deg"]
GRIPPER_CAMERA_NEAR_M = _GRIPPER_CAMERA_PROFILE["near_m"]
GRIPPER_CAMERAS = {int(k): (pose["xyz_m"], pose["rpy_deg"])
                   for k, pose in _GRIPPER_CAMERA_PROFILE["mounts"].items()}


def pinhole_matrix(width, height, vertical_fov, horizontal_fov=None):
    """Share the exact rendered projection with OpenCV and ROS CameraInfo."""
    fy = height / (2 * np.tan(np.deg2rad(vertical_fov) / 2))
    fx = fy if horizontal_fov is None else width / (2 * np.tan(np.deg2rad(horizontal_fov) / 2))
    return np.array([[fx, 0., (width - 1) / 2], [0., fy, (height - 1) / 2], [0., 0., 1.]])


def fit_feed(rect, image_size):
    """Fit a camera image to the inset without stretching its optical aspect."""
    x, y, width, height = rect
    image_width, image_height = image_size
    scale = min(width / image_width, height / image_height)
    w, h = round(image_width * scale), round(image_height * scale)
    return x + (width - w) // 2, y + (height - h) // 2, w, h

# OpenCV DICT_4X4_50 markers, including their one-cell black border.
# Keep the rendered pattern independent of OpenCV so the viewer has no CV dependency.
MARKERS = (
    (12, .10, 0., .004, ("000000", "000000", "011100", "010110", "001110", "000000")),
    (27, -.10, 0., .004, ("000000", "010100", "001010", "001010", "001000", "000000")),
    (42, 0., -.12, .024, ("000000", "000110", "000100", "010000", "011000", "000000")),
)
MARKER_SIZE = 0.075
BOARD_X = 0.55
BOARD_Y = 0.20
BOARD_Z = 0.61
BUTTON_Z = BOARD_Z - .12
BUTTON_START = BOARD_X - .024
BUTTON_TRAVEL = .010
BUTTON_CONTACT_RADIUS = .057


def stop_at_panel(point, target):
    """Stop forward tool-centre jogs at the practice panel or button travel."""
    depth = target[0] - point[0]
    if depth <= 0:
        return target
    stops = (BUTTON_START + BUTTON_TRAVEL, BOARD_X - .004)
    for index, stop in enumerate(stops):
        if target[0] <= stop:
            continue
        contact = point + np.clip((stop - point[0]) / depth, 0., 1.) * (target - point)
        lateral = contact[1] - BOARD_Y
        if index == 0:
            hits = np.hypot(lateral, contact[2] - BUTTON_Z) < BUTTON_CONTACT_RADIUS
        else:
            hits = abs(lateral) <= .199 and BOARD_Z - .203 <= contact[2] <= BOARD_Z + .078
        if hits:
            result = target.copy()
            result[0] = max(stop, point[0])
            return result
    return target


class ArmCamera:
    def __init__(self, xyz=DEFAULT_CAMERA_XYZ, rpy_deg=DEFAULT_CAMERA_RPY,
                 vertical_fov=DEFAULT_CAMERA_FOV, *, horizontal_fov=None):
        self.xyz = np.asarray(xyz, dtype=float)
        self.rotation = Rotation.from_euler("xyz", rpy_deg, degrees=True).as_matrix()
        self.fov = vertical_fov
        self.horizontal_fov = horizontal_fov

    def pose(self, mount):
        """Return the lens position and a frame with +X forward and +Z up."""
        rotation = mount[:3, :3]
        return mount[:3, 3] + rotation @ self.xyz, rotation @ self.rotation
