"""Motion shaping and bounded Cartesian jogging for the simulated arm."""

import numpy as np

from arm_sim_model import Solution
from arm_sim_native import bounded_step


def stick_response(value):
    """Keep full travel available and reduce sensitivity near centre."""
    return value * (.30 + .70 * abs(value))


class JogRamp:
    """Ramp starts and reversals. Neutral input drops motion on that axis immediately."""

    def __init__(self):
        self.rate = np.zeros(4)

    def update(self, command, elapsed):
        if command is None:
            self.rate.fill(0.)
            return None
        jog, roll = command
        requested = np.r_[jog, roll]
        released = (requested == 0) | (self.rate * requested < 0)
        self.rate[released] = 0.
        ramp = 9. * elapsed
        self.rate += np.clip(requested - self.rate, -ramp, ramp)
        return self.rate[:3], self.rate[3]


def solve_forearm_jog(arm, start, point, manual, nudged, elapsed):
    """Track an incremental goal under joint velocity and position constraints."""
    if elapsed <= 0.:
        return None, False, True
    aligned = arm.bound(start)
    wrist_delta = arm.forearm_aligned_wrist - aligned[4]
    if not np.isfinite(arm.lower[4]) and not np.isfinite(arm.upper[4]):
        wrist_delta = (wrist_delta + np.pi) % (2 * np.pi) - np.pi
    aligned[4] += np.clip(wrist_delta, -np.deg2rad(45) * elapsed, np.deg2rad(45) * elapsed)
    cap = np.deg2rad(100) * elapsed
    lower = np.maximum(arm.lower[:3], start[:3] - cap)
    upper = np.minimum(arm.upper[:3], start[:3] + cap)
    requested = nudged - point
    q = aligned.copy()
    # Re-linearize once to correct curvature. Reuse the original box across passes.
    for _ in range(2):
        _, _, position, _, jacobian = arm.kinematics(q)
        q[:3] += bounded_step(jacobian[:3, :3], nudged - position, lower - q[:3], upper - q[:3])
        q[:3] = np.clip(q[:3], lower, upper)
    actual = arm.kinematics(q)[2]
    residual = np.linalg.norm(nudged - actual)
    travel = actual - point
    limited = residual > max(.000005, .04 * np.linalg.norm(requested))
    if requested.any() and travel @ requested <= 0. and np.array_equal(q[3:], start[3:]):
        return None, False, True
    if not requested.any() and np.linalg.norm(travel) > .0002:
        return None, False, True
    correction = nudged - manual
    assisted = (actual - manual) @ correction > .000005 * np.linalg.norm(correction)
    return Solution(q, True, 2, residual, 0.), assisted, limited
