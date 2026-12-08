"""Keyboard geometry and ArUco detection. No ROS in this file.

Camera and tool frames both use x right, y down, z forward, in meters.
"""

from dataclasses import dataclass

import cv2
import numpy as np


class TagDetector:
    def __init__(self, marker_size, camera_matrix, distortion):
        half = marker_size / 2.0
        self.corners = np.array(
            [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
            dtype=np.float32,
        )
        self.camera_matrix = np.asarray(camera_matrix, dtype=float).reshape(3, 3)
        self.distortion = np.asarray(distortion, dtype=float)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, "ArucoDetector"):  # OpenCV 4.7 and later
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._detect = cv2.aruco.ArucoDetector(dictionary, params).detectMarkers
        else:
            params = cv2.aruco.DetectorParameters_create()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._detect = lambda image: cv2.aruco.detectMarkers(
                image, dictionary, parameters=params
            )

    def detect(self, image):
        """Every tag in a grayscale image, as (id, position, pixel corners)."""
        corners, ids, _ = self._detect(image)
        tags = []
        for number, quad in zip([] if ids is None else ids.ravel(), corners):
            ok, _, position = cv2.solvePnP(
                self.corners,
                quad.reshape(4, 2),
                self.camera_matrix,
                self.distortion,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if ok and position[2, 0] > 0.0:
                tags.append((int(number), position.ravel(), quad.reshape(4, 2)))
        return tags


def nearest_to_center(positions):
    """The tag position closest to straight ahead, or None."""
    return min(positions, key=lambda p: np.hypot(p[0], p[1]) / p[2], default=None)


def annotate(image, tags, camera_matrix, note=""):
    """Draw tags, their depths, and the aiming point on a color image."""
    red, green, yellow = (0, 0, 255), (0, 255, 0), (0, 255, 255)
    aim = (int(round(camera_matrix[0, 2])), int(round(camera_matrix[1, 2])))
    cv2.drawMarker(image, aim, red, cv2.MARKER_CROSS, 30, 2)
    for number, position, quad in tags:
        cv2.polylines(image, [quad.astype(np.int32)], True, green, 2)
        x, y = quad.max(axis=0).astype(int)
        right, down, depth = position * 100.0
        for line, text in enumerate(
            (f"ID {number}  depth {depth:.1f} cm", f"right {right:+.1f}  down {down:+.1f} cm")
        ):
            at = (
                min(int(x) + 5, image.shape[1] - 210),
                min(max(int(y), 18), image.shape[0] - 24) + 18 * line,
            )
            cv2.putText(image, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(image, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.5, yellow, 1, cv2.LINE_AA)
    if tags:
        number, position, _ = min(
            tags, key=lambda tag: np.hypot(*tag[1][:2]) / tag[1][2]
        )
        label = f"Tag {number} near aim | Camera depth {position[2] * 100:.1f} cm"
    else:
        label = "No ArUco tag detected"
    cv2.putText(image, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 5, cv2.LINE_AA)
    cv2.putText(image, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65, yellow, 2, cv2.LINE_AA)
    if note:
        cv2.putText(image, note, (10, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.5, green, 2, cv2.LINE_AA)
    return image


@dataclass(frozen=True)
class Board:
    """The keyboard plane. Columns of rotation: right, down, straight in."""

    center: np.ndarray
    rotation: np.ndarray

    @classmethod
    def from_tags(cls, top_left, top_right, bottom_right):
        top = top_right - top_left
        into = np.cross(top, bottom_right - top_right)
        into /= np.linalg.norm(into)
        right = top / np.linalg.norm(top)
        return cls(
            (top_left + bottom_right) / 2.0,
            np.column_stack((right, np.cross(into, right), into)),
        )

    @property
    def into(self):
        return self.rotation[:, 2]

    def key(self, offset_cm):
        """Position on the board plane of a key from key_position.json."""
        offset = np.array([offset_cm["x"], offset_cm["y"], 0.0]) * 0.01
        return self.center + self.rotation @ offset
