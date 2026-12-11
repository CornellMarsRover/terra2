"""Motion shaping and bounded Cartesian jogging for the simulated arm."""

import numpy as np

from arm_sim_model import cylindrical_jog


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


def cylindrical_alternatives(point, pivot, jog, elapsed):
    """If a combined command fails, try one of its explicitly commanded axes."""
    active = np.flatnonzero(jog)
    if len(active) < 2:
        return ()
    goals = [cylindrical_jog(point, pivot, np.eye(3)[i] * jog[i], elapsed) for i in active]
    return sorted(goals, key=lambda goal: -np.linalg.norm(goal - point))


def solve_forearm_jog(arm, start, point, manual, nudged, elapsed, alternatives=()):
    """Trim J5, then recover feasible motion from an unreachable or too-fast jog."""
    aligned = start.copy()
    wrist_delta = arm.forearm_aligned_wrist - start[4]
    if not np.isfinite(arm.lower[4]) and not np.isfinite(arm.upper[4]):
        wrist_delta = (wrist_delta + np.pi) % (2 * np.pi) - np.pi
    aligned[4] += np.clip(wrist_delta, -np.deg2rad(45) * elapsed, np.deg2rad(45) * elapsed)
    settings = dict(locked=(3, 4, 5), max_iterations=12, position_tol=.000001)
    joint_step = np.deg2rad(100) * elapsed
    destinations = (nudged, manual) if nudged is not manual else (manual,)
    for goal in destinations:
        result = arm.solve(goal, aligned, **settings)
        if result.converged and np.max(np.abs(result.q - start)) <= joint_step:
            return result, goal is not manual, False

    for fraction in (.5, .25, .125):
        backed_off = point + fraction * (manual - point)
        result = arm.solve(backed_off, aligned, **settings)
        if result.converged and np.max(np.abs(result.q - start)) <= joint_step:
            return result, False, True

    for goal in alternatives:
        for fraction in (1., .5, .25):
            result = arm.solve(point + fraction * (goal - point), aligned, **settings)
            if result.converged and np.max(np.abs(result.q - start)) <= joint_step:
                return result, False, True
    # Some numerical solutions reach the point only by exceeding the step cap.
    return None, False, True
