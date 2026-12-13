"""Simulation-only carriage travel, in the native CAD wheel order."""
from math import isfinite

from compose_model import MODULES


JOINTS = tuple(f"{corner}_suspension_joint" for corner in MODULES)


def suspension_state(positions, velocities):
    """Return measured positive-up wheel compression, never synthetic travel."""
    travel = [positions.get(name) for name in JOINTS]
    if any(value is None or not isfinite(value) for value in travel):
        return None
    speed = [velocities.get(name) for name in JOINTS]
    return {
        "travel_m": travel,
        "velocity_m_s": [value if value is not None and isfinite(value) else None for value in speed],
    }
