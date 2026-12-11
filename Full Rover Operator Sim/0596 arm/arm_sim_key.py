"""Provisional two-lock key-transfer fixture in the arm base frame."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from arm_sim_assist import MAX_OBSERVATION_AGE


@dataclass(frozen=True)
class KeyFixture:
    panel_x: float = .59
    source_yz: tuple = (-.025, .62)
    destination_yz: tuple = (.145, .63)
    depth: float = .014
    radial_clearance: float = .003
    tilt_clearance: float = np.deg2rad(6.)
    roll_clearance: float = np.deg2rad(7.)
    destination_clock: float = np.deg2rad(30.)
    turn_angle: float = np.deg2rad(75.)
    grip_offset: float = .055

    def lock(self, destination):
        return np.array([self.panel_x, *(self.destination_yz if destination else self.source_yz)])

    @property
    def panel_center(self):
        return (self.lock(False) + self.lock(True)) / 2


def lock_tag_ids(destination):
    start = 4 * destination
    return range(start, start + 4)


def lock_markers(fixture, destination):
    center = fixture.lock(destination)
    offsets = ((-.029, .029), (.029, .029), (-.029, -.029), (.029, -.029))
    for identifier, (y, z) in zip(lock_tag_ids(destination), offsets, strict=True):
        yield identifier, center + [.001, y, z]


def lock_tag_cue(destination, sample, now, not_before=0.):
    label = "Destination tags" if destination else "Source tags"
    if sample is None:
        return f"{label}: waiting for frame"
    captured_at, poses = sample
    if captured_at < not_before or not 0. <= now - captured_at <= MAX_OBSERVATION_AGE:
        return f"{label}: no fresh frame"
    count = len({pose[0] for pose in poses if pose[0] in lock_tag_ids(destination)})
    return f"{label}: {count} visible" if count else f"{label}: none visible"


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def shaft_roll(attitude):
    return np.arctan2(attitude[2, 1], attitude[1, 1])


def roll_frame(theta):
    return Rotation.from_rotvec([theta, 0., 0.]).as_matrix()


class KeyTask:
    def __init__(self, fixture, grasp_shift=0., blocked=False):
        self.fixture = fixture
        self.grasp_shift = grasp_shift
        self.blocked = blocked
        self.reset()

    def reset(self):
        self.tip = self.fixture.lock(False) + [self.fixture.depth, 0., 0.]
        self.key_frame = np.eye(3)
        self.held = False
        self.attachment = None
        self.nominal_tip = None
        self.grasped = self.extracted = self.seated = self.turned = False
        self.insertion_attempts = 0
        self.at_destination = False
        self.lock_angle = 0.
        self.tool_point = None
        self.tool_frame = None
        self.status = "Align jaws with source key"

    def grip_target(self):
        return self.tip - self.fixture.grip_offset * self.key_frame[:, 0]

    def key_pose(self, point, attitude):
        if not self.held:
            return self.tip, self.key_frame
        offset, rotation = self.attachment
        return point + attitude @ offset, attitude @ rotation

    def toggle_grip(self, point, attitude):
        f = self.fixture
        if self.held:
            if not self.turned and self.tip[0] > f.panel_x - .002:
                self.status = "Withdraw or finish the turn before release"
                return
            self.held = False
            if self.turned:
                self.status = "Complete — key released"
            else:
                self.tip[2] = .012
                self.status = "Key dropped — R resets the trial"
            return
        relative = attitude.T @ (self.tip - point)
        jaw_error = np.abs(relative - [f.grip_offset, 0., 0.])
        roll_error = abs(wrap(shaft_roll(attitude) - shaft_roll(self.key_frame)))
        if np.any(jaw_error > [.008, .007, .007]) or (
            attitude[:, 0] @ self.key_frame[:, 0] < np.cos(np.deg2rad(12.))
            or roll_error > np.deg2rad(18.)
        ):
            self.status = "Grasp missed — align with key head"
            return
        self.held = self.grasped = True
        self.attachment = relative, attitude.T @ self.key_frame
        self.nominal_tip = relative.copy()
        self.status = "Pull straight out" if not self.extracted else "Key held"

    def jog_goal(self, point, attitude, translation, roll):
        desired = roll_frame(roll) @ attitude
        target = point + translation
        if self.held:
            target += (attitude - desired) @ self.nominal_tip
        return target, desired

    def alignment(self, tip, rotation, destination):
        f = self.fixture
        radial = np.linalg.norm(tip[1:] - f.lock(destination)[1:])
        tilt = np.arccos(np.clip(rotation[0, 0], -1., 1.))
        return radial, tilt, shaft_roll(rotation)

    def body_margin(self, links, point):
        return self.fixture.panel_x - .004 - max(float(point[0]), float(np.max(links[3:6, 0, 3])))

    def clearance(self, links, point, attitude):
        """Return increasing penetration terms so guarded joint motion can stop."""
        f = self.fixture
        tip, rotation = self.key_pose(point, attitude)
        body = max(0., -self.body_margin(links, point))
        if not self.held:
            return np.array([body, 0.])
        depth = tip[0] - f.panel_x
        if depth <= 0.:
            return np.array([body, 0.])
        radial, tilt, roll = self.alignment(tip, rotation, self.extracted)
        clock = f.destination_clock if self.extracted else 0.
        angle = wrap(roll - clock)
        fully_in = self.seated and depth >= f.depth - .0015
        directed_angle = np.sign(f.turn_angle) * angle
        allowed_roll = (-f.roll_clearance <= directed_angle <= abs(f.turn_angle) + f.roll_clearance
                        if self.extracted and fully_in else abs(angle) <= f.roll_clearance)
        if radial > f.radial_clearance or tilt > f.tilt_clearance or not allowed_roll:
            return np.array([body, depth])
        permitted_depth = f.depth * .4 if self.extracted and self.blocked else f.depth
        return np.array([body, max(0., depth - permitted_depth)])

    def update(self, point, attitude):
        self.tool_point, self.tool_frame = point, attitude
        if not self.held:
            return
        self.tip, self.key_frame = self.key_pose(point, attitude)
        depth = self.tip[0] - self.fixture.panel_x
        if not self.extracted and depth <= -.003:
            self.extracted = True
            offset, rotation = self.attachment
            self.attachment = offset + [0., self.grasp_shift, 0.], rotation
            self.tip, self.key_frame = self.key_pose(point, attitude)
            self.status = "Transfer to destination lock"
        if not self.extracted or self.turned:
            return
        f = self.fixture
        radial, tilt, roll = self.alignment(self.tip, self.key_frame, True)
        clock_error = wrap(roll - f.destination_clock)
        near = bool(depth >= -.002 and radial < .014)
        if near and not self.at_destination:
            self.insertion_attempts += 1
        self.at_destination = near
        if self.seated and depth < f.depth - .0015:
            self.seated = False
            self.lock_angle = 0.
        if not self.seated and depth >= f.depth - .0006 and radial <= f.radial_clearance and (
            tilt <= f.tilt_clearance and abs(clock_error) <= f.roll_clearance and not self.blocked
        ):
            self.seated = True
        if self.seated:
            direction = np.sign(f.turn_angle)
            self.lock_angle = direction * max(0., direction * clock_error)
            self.turned = bool(abs(self.lock_angle) >= abs(f.turn_angle) - np.deg2rad(1.))
            self.status = "Complete — destination turned" if self.turned else "Seated — roll to turn"
        elif near and abs(clock_error) > f.roll_clearance:
            self.status = "Clocking mismatch — back out and roll"
        elif near and radial > f.radial_clearance:
            self.status = "Off center — back out and align"
        elif near and self.blocked:
            self.status = "Seating blocked — back out to retry"
        elif near:
            self.status = "Insert along lock axis"


def solve_key_jog(arm, q, position, attitude):
    result = arm.solve(position, q, attitude, max_iterations=15,
                       position_tol=.000015, angle_tol=np.deg2rad(.06))
    return result.q if result.converged else None
