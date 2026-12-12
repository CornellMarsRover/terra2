"""Conservative ground and practice-panel constraints for all motion modes."""

import numpy as np

from arm_sim_camera import (
    BOARD_X, BOARD_Y, BOARD_Z, BUTTON_CONTACT_RADIUS, BUTTON_START, BUTTON_TRAVEL, BUTTON_Z,
)


def tool_penetration(point):
    x, y, z = point
    if abs(y - BOARD_Y) > .199 or not BOARD_Z - .203 <= z <= BOARD_Z + .078:
        return 0.
    button = np.hypot(y - BOARD_Y, z - BUTTON_Z) < BUTTON_CONTACT_RADIUS
    stop = BUTTON_START + BUTTON_TRAVEL if button else BOARD_X - .004
    # Include the back of the practice panel so crossing from behind is checked too.
    return max(0., min(x - stop, BOARD_X + .015 - x))


PANEL_LOW = np.array([BOARD_X - .012, BOARD_Y - .213, BOARD_Z - .214])
PANEL_HIGH = np.array([BOARD_X + .018, BOARD_Y + .213, BOARD_Z + .090])


def panel_overlap(start, end):
    """Return the span of each arm centerline inside the expanded panel box."""
    delta = end - start
    parallel = np.abs(delta) < 1e-12
    inverse = np.divide(1., delta, out=np.zeros_like(delta), where=~parallel)
    near = (PANEL_LOW - start) * inverse
    far = (PANEL_HIGH - start) * inverse
    entry = np.maximum(0., np.max(np.where(parallel, -np.inf, np.minimum(near, far)), axis=1))
    exit = np.minimum(1., np.min(np.where(parallel, np.inf, np.maximum(near, far)), axis=1))
    missed = np.any(parallel & ((start < PANEL_LOW) | (start > PANEL_HIGH)), axis=1)
    return np.where(missed, 0., np.maximum(exit - entry, 0.) * np.linalg.norm(delta, axis=1))


def clearances(arm, q, fixture=None):
    return clearances_at(*arm.forward(q)[:3], fixture)


def clearances_at(links, point, attitude, fixture=None):
    # Envelope radii for the moving centerlines, pending collision CAD.
    centers = links[2:, :3, 3]
    floor = centers[:, 2] - [.05, .045, .04, .035, .02]
    if fixture is not None:
        return np.r_[np.maximum(-floor, 0.), max(-point[2], 0.), fixture.clearance(links, point, attitude)]
    # Leave the last tool segment to the separate TCP/button rule.
    arms = panel_overlap(centers[:3], centers[1:4])
    return np.r_[np.maximum(-floor, 0.), max(-point[2], 0.), arms, tool_penetration(point)]


def guarded_motion(arm, start, finish, fixture=None):
    """Return the last valid sample on a joint-space segment, allowing retreat."""
    initial = clearances(arm, start, fixture)
    delta = finish - start
    count = max(1, int(np.ceil(np.max(np.abs(delta)) / np.deg2rad(.25))))
    previous = start
    for i in range(1, count + 1):
        sample = start + delta * (i / count)
        penetration = clearances(arm, sample, fixture)
        if np.any(penetration > initial + 1e-6):
            return previous, True
        previous, initial = sample, penetration
    return finish, False


class PracticeButton:
    """Track a completed press on the way in and require release before rearming."""

    def __init__(self):
        self.travel = 0.
        self.presses = 0
        self.pressed = False

    def update(self, point):
        if np.hypot(point[1] - BOARD_Y, point[2] - BUTTON_Z) < BUTTON_CONTACT_RADIUS:
            self.travel = float(np.clip(point[0] - BUTTON_START, 0., BUTTON_TRAVEL))
        else:
            self.travel = 0.
        if self.travel >= .008 and not self.pressed:
            self.presses += 1
            self.pressed = True
        elif self.travel <= .003:
            self.pressed = False
