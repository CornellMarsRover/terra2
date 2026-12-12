"""Guarded jogging and approach planning for the virtual key fixture."""

from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation

from arm_sim_key import roll_frame, solve_key_jog
from arm_sim_model import ATTITUDE_WEIGHT


class KeyApproach:
    """Step through Cartesian waypoints without crossing the mouth sideways."""

    def __init__(self, task, point, attitude, *, retract=False, offset=(0., 0., 0.), standoff=.035):
        self.waypoints = deque()
        self.label = "Retract" if retract else "Pre-insert"
        if not task.held or (not retract and (not task.extracted or task.turned)):
            return
        tip = point + attitude @ task.nominal_tip
        lock = task.fixture.lock(task.extracted) + offset
        if retract:
            # The fixture axis is +X. Preserve tool attitude and lateral position.
            goal = point.copy()
            goal[0] -= max(0., tip[0] - (lock[0] - standoff), .020)
            self.waypoints.append((goal, attitude))
            return
        orientation = roll_frame(task.fixture.destination_clock)
        if tip[0] > lock[0] - .010:
            # A partially inserted key can be withdrawn using the retract control.
            return
        stage = lock - [max(standoff, .055), 0., 0.] - orientation @ task.nominal_tip
        retreat = point.copy()
        retreat[0] = min(point[0], stage[0])
        self.waypoints.extend(((retreat, attitude), (np.array([retreat[0], *stage[1:]]), orientation),
                               (lock - [standoff, 0., 0.] - orientation @ task.nominal_tip, orientation)))

    def step(self, point, attitude, distance=.001, angle=np.deg2rad(1.)):
        while self.waypoints:
            goal, orientation = self.waypoints[0]
            delta = goal - point
            turn = Rotation.from_matrix(orientation @ attitude.T).as_rotvec()
            metres, radians = np.linalg.norm(delta), np.linalg.norm(turn)
            if metres <= .00035 and radians <= np.deg2rad(.25):
                self.waypoints.popleft()
                continue
            fraction = min(1., distance / max(metres, 1e-12), angle / max(radians, 1e-12))
            return point + fraction * delta, Rotation.from_rotvec(fraction * turn).as_matrix() @ attitude
        return None


def guarded_key_goal(arm, q, point, attitude, jacobian, target, orientation, period=None):
    """Scale the requested direction near a joint stop or excessive joint speed."""
    delta = target - point
    turn = Rotation.from_matrix(orientation @ attitude.T).as_rotvec()
    weights = np.array([1., 1., 1., ATTITUDE_WEIGHT, ATTITUDE_WEIGHT, ATTITUDE_WEIGHT])
    weighted_j = weights[:, None] * jacobian
    demand = weights * np.r_[delta, turn]
    u, singular, vh = np.linalg.svd(weighted_j, full_matrices=False)
    predicted = vh.T @ ((singular / (singular**2 + .004**2)) * (u.T @ demand))
    angles = q
    remaining = np.where(predicted >= 0., arm.upper - angles, angles - arm.lower)
    slowdown = np.min(np.where(abs(predicted) > 1e-6, np.clip(remaining / np.deg2rad(8.), .1, 1.), 1.))
    cap = np.deg2rad(4. if period is None else 110. * period)
    fraction = float(min(slowdown, cap / max(np.max(abs(predicted)), 1e-12)))
    # Check the nonlinear IK result as well. Shorten the command along its original direction.
    for _ in range(6):
        rotation = Rotation.from_rotvec(fraction * turn).as_matrix() @ attitude
        goal = solve_key_jog(arm, q, point + fraction * delta, rotation)
        if goal is not None and np.max(abs(goal - q)) <= cap + 1e-8:
            if np.max(abs(goal - q)) <= 1e-7 and np.linalg.norm(demand) > 1e-7:
                return None, True
            return goal, fraction < .999
        fraction *= .5
    return None, True


def insertion_input(translation, roll, enabled):
    return (np.array([translation[0], 0., 0.]), 0.) if enabled else (translation, roll)


def seated_roll_input(task, point, attitude, translation, roll):
    """Keep a small axial reserve when rolling a seated virtual key.

    The simulated MA600 quantization and gearbox flex can otherwise push the
    tip through the hard lock bottom during a nominally pure roll.
    """
    if not task.seated or not roll or abs(translation[0]) > 1e-8:
        return translation, roll
    tip_x = (point + attitude @ task.nominal_tip)[0]
    reserve_x = task.fixture.panel_x + task.fixture.depth - .0008
    correction = float(np.clip(reserve_x - tip_x, -.0006, 0.))
    adjusted = translation.copy()
    adjusted[0] = correction
    return adjusted, 0. if correction < -.00015 else roll
