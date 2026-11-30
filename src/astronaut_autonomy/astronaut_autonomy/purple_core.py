"""Pure purple-clothing check used to tell the astronaut from bystanders.

No ROS here, so it can be unit tested with synthetic images.
"""

from __future__ import annotations

from typing import Sequence

import cv2
import numpy as np

from astronaut_autonomy.gesture_core import (
    LEFT_HIP,
    LEFT_SHOULDER,
    RIGHT_HIP,
    RIGHT_SHOULDER,
    _point,
)

# OpenCV stores hue as 0-179 (degrees / 2), so purple (~250-310 deg) is ~125-155.
DEFAULT_HUE_RANGE = (125, 155)
DEFAULT_MIN_SATURATION = 60
DEFAULT_MIN_VALUE = 40
# Shrink the torso box so we sample the shirt, not the background at the edges.
TORSO_INSET = 0.2


def purple_fraction(
    frame_bgr: np.ndarray,
    pose: Sequence[Sequence[float]],
    min_keypoint_confidence: float = 0.5,
    hue_range: tuple[int, int] = DEFAULT_HUE_RANGE,
    min_saturation: int = DEFAULT_MIN_SATURATION,
    min_value: int = DEFAULT_MIN_VALUE,
) -> float | None:
    """Return the fraction (0-1) of torso pixels that are purple.

    Returns None when the torso keypoints are not confident enough or the torso
    region falls outside the image, so callers can tell "unknown" from "not
    purple".
    """
    points = [
        _point(pose, index, min_keypoint_confidence)
        for index in (LEFT_SHOULDER, RIGHT_SHOULDER, LEFT_HIP, RIGHT_HIP)
    ]
    if any(point is None for point in points):
        return None

    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    inset_x = (max(xs) - min(xs)) * TORSO_INSET
    inset_y = (max(ys) - min(ys)) * TORSO_INSET
    height, width = frame_bgr.shape[:2]
    left = max(0, int(min(xs) + inset_x))
    right = min(width, int(max(xs) - inset_x))
    top = max(0, int(min(ys) + inset_y))
    bottom = min(height, int(max(ys) - inset_y))
    if right <= left or bottom <= top:
        return None

    hsv = cv2.cvtColor(frame_bgr[top:bottom, left:right], cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(
        hsv,
        (hue_range[0], min_saturation, min_value),
        (hue_range[1], 255, 255),
    )
    return float(np.count_nonzero(mask)) / mask.size


def is_purple_torso(
    frame_bgr: np.ndarray,
    pose: Sequence[Sequence[float]],
    min_fraction: float = 0.4,
    **kwargs,
) -> bool:
    """True when enough of the torso is purple. Unknown counts as not purple."""
    fraction = purple_fraction(frame_bgr, pose, **kwargs)
    return fraction is not None and fraction >= min_fraction
