"""CAD-mounted arm camera pose and fixed targets for the standalone sim."""

import numpy as np
from scipy.spatial.transform import Rotation


DEFAULT_CAMERA_LINK = "upper_arm_link"
# Lens apex fitted to the STL dome beside the Pi. The positive J4 axis is
# normal to the mounting face, and the bracket's upper edge defines image up.
DEFAULT_CAMERA_XYZ = (0.07849, 0.05596, -0.00808)
DEFAULT_CAMERA_RPY = (-20.54, -12.56, -4.54)
DEFAULT_CAMERA_FOV = 66.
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
                 vertical_fov=DEFAULT_CAMERA_FOV):
        self.xyz = np.asarray(xyz, dtype=float)
        self.rotation = Rotation.from_euler("xyz", rpy_deg, degrees=True).as_matrix()
        self.fov = vertical_fov

    def pose(self, mount):
        """Return the lens position and a frame with +X forward and +Z up."""
        rotation = mount[:3, :3]
        return mount[:3, 3] + rotation @ self.xyz, rotation @ self.rotation
