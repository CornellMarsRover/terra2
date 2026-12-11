"""Bounded, operator-led Cartesian assistance from camera observations."""

from dataclasses import dataclass, replace

import numpy as np

CLUTCH_SCALE = 0.1
MAX_OBSERVATION_AGE = 0.35
TAG_STANDOFF_M = 0.04
BUTTON_LABEL = "Practice button"


@dataclass(frozen=True)
class Observation:
    captured_at: float
    label: str
    origin: np.ndarray
    target: np.ndarray
    bearing_only: bool = False
    normal: np.ndarray | None = None
    lateral_deadband: float = .001
    correction_gain: float = 1.


def smooth_observation(previous, current):
    """Damp new tag measurements. Clear lost targets and pass YOLO bearings through."""
    if (previous is None or current is None or previous is current
            or current.bearing_only or previous.bearing_only or previous.label != current.label):
        return current
    elapsed = current.captured_at - previous.captured_at
    if not 0 < elapsed <= MAX_OBSERVATION_AGE:
        return current
    change = current.target - previous.target
    if np.linalg.norm(change) > .035:
        return current
    return replace(current, target=previous.target + change * (1. - np.exp(-elapsed / .08)))


def blend_jog(point, manual_target, observation, elapsed, now):
    """Add a nudge only while the operator is already moving toward a fresh target."""
    manual = manual_target - point
    manual_size = np.linalg.norm(manual)
    if observation is None or not 0 <= now - observation.captured_at <= MAX_OBSERVATION_AGE:
        return manual_target
    if manual_size == 0:
        return manual_target

    if observation.bearing_only:
        ray = observation.target
        depth = (point - observation.origin) @ ray
        if depth <= 0:
            return manual_target
        error = observation.origin + ray * depth - point
    else:
        error = observation.target - point
        distance = np.linalg.norm(error)
        standoff = .015 if observation.label == BUTTON_LABEL else TAG_STANDOFF_M
        if distance <= standoff:
            return manual_target
        if observation.normal is None:
            error *= 1. - standoff / distance
        else:
            # Align within the target plane. The operator supplies approach and push.
            normal = observation.normal
            error -= normal * (error @ normal)

    distance = np.linalg.norm(error)
    if distance < observation.lateral_deadband or manual @ error < -1e-12:
        return manual_target
    step = observation.correction_gain * min(.45 * manual_size, .03 * elapsed, .2 * distance)
    return manual_target + error * (step / distance)
