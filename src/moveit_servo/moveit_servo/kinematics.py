"""Closed-form position IK for the CMR arm. No ROS in this file.

Frame (base_link): origin at point 6 (motor 9), +X right, +Y forward, +Z up, in meters.
All joints at zero means the arm points straight up, as in the arm URDF.

For point targets, the base, shoulder and elbow position the tip while the wrist
stays at whatever angle it is at. For pose targets the wrist turns as well.

Tool frame: +Z out along the tool. With the tool pointing forward and the wrist
untwisted, +X is right and +Y is down, the same as a camera image.
"""

from dataclasses import dataclass
import math

import numpy as np

JOINT_NAMES = (
    "base_joint",
    "shoulder_joint",
    "elbow_joint",
    "wrist_rotate",
    "wrist_twist",
    "wrist_rotate_two",
)


MAX_POINTING_ERROR = math.radians(6.0)


class IKError(ValueError):
    """The target cannot be reached safely."""


@dataclass(frozen=True)
class ArmGeometry:
    """Meters; see config/arm.yaml for where each number comes from."""

    shoulder_height: float = 0.0508
    shoulder_side: float = 0.038025
    upper_arm: float = 0.4064
    elbow_side: float = 0.05602
    forearm: float = 0.381
    wrist_side: float = -0.0691
    tool_length: float = 0.0


def _rot_x(angle, p):
    c, s = math.cos(angle), math.sin(angle)
    return (p[0], c * p[1] - s * p[2], s * p[1] + c * p[2])


def _rot_z(angle, p):
    c, s = math.cos(angle), math.sin(angle)
    return (c * p[0] - s * p[1], s * p[0] + c * p[1], p[2])


def rotation(axis, angle):
    """Rotation matrix about a unit axis."""
    x, y, z = axis
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def rotation_vector(matrix):
    """Axis times angle for a rotation matrix."""
    x, y, z, w = quaternion(matrix)
    v = np.array([x, y, z]) * (1.0 if w >= 0.0 else -1.0)
    length = np.linalg.norm(v)
    return 2.0 * v if length < 1e-12 else v / length * 2.0 * math.atan2(length, abs(w))


def quaternion(matrix):
    """(x, y, z, w) for a rotation matrix."""
    m = np.asarray(matrix)
    k = np.array(
        [
            [m[0, 0] - m[1, 1] - m[2, 2], 0, 0, 0],
            [m[0, 1] + m[1, 0], m[1, 1] - m[0, 0] - m[2, 2], 0, 0],
            [m[0, 2] + m[2, 0], m[1, 2] + m[2, 1], m[2, 2] - m[0, 0] - m[1, 1], 0],
            [m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1], np.trace(m)],
        ]
    )
    return np.linalg.eigh(k)[1][:, -1]  # eigh reads the lower triangle


def matrix_from_quaternion(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not math.isfinite(norm) or abs(norm - 1.0) > 0.01:
        raise IKError("orientation is not a unit quaternion")
    x, y, z, w = q / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class ArmKinematics:
    def __init__(self, geometry, lower, upper):
        """lower and upper are joint limits in radians, in JOINT_NAMES order."""
        self.geometry = geometry
        self.lower = tuple(lower)
        self.upper = tuple(upper)

    def _tip_from_elbow(self, wrist):
        """Tip relative to the elbow, with +Z along the forearm.

        Sideways offsets lie along the shoulder and elbow axes, so the shoulder's
        can be added here too.
        """
        g = self.geometry
        # The last roll joint turns about the tool axis, so it cannot move the tip.
        p = (g.wrist_side, 0.0, g.tool_length)
        p = _rot_x(wrist[1], p)
        p = _rot_z(-wrist[0], (p[0], p[1], p[2] + g.forearm))
        return (p[0] + g.shoulder_side + g.elbow_side, p[1], p[2])

    def forward(self, q):
        """Tip (x, y, z) for six joint angles in radians."""
        p = _rot_x(q[2], self._tip_from_elbow(q[3:]))
        p = _rot_x(q[1], (p[0], p[1], p[2] + self.geometry.upper_arm))
        return _rot_z(q[0], (p[0], p[1], p[2] + self.geometry.shoulder_height))

    def orientation(self, q):
        """Tool rotation matrix for six joint angles."""
        x, z = (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)
        return (
            rotation(z, q[0])
            @ rotation(x, q[1] + q[2])
            @ rotation(z, -q[3])
            @ rotation(x, q[4])
            @ rotation(z, -q[5])
        )

    def inverse_pose(self, target, tool_rotation, seed):
        """Joint angles for a tip position and tool rotation.

        Damped Newton from a few wrist guesses. Returns the in-limit solution
        that turns the wrist least from seed. Because the top gearbox sits off to
        one side, some directions nearly in line with the forearm are impossible;
        there it points as close as it can, within MAX_POINTING_ERROR.
        """
        target = np.asarray(target, dtype=float)
        level = -math.pi / 2 - seed[1] - seed[2]
        guesses = [list(seed)]
        for roll in (0.0, 0.7, -0.7):
            guesses.append([*seed[:3], roll, level, -roll])

        solutions, error = [], IKError("no arm pose points the tool that way there")
        for guess in guesses:
            q = np.array(guess, dtype=float)
            for _ in range(60):
                miss = self._pose_error(q, target, tool_rotation)
                if np.linalg.norm(miss) < 1e-6:
                    break
                step = 1e-6
                jacobian = np.empty((6, 6))
                for i in range(6):
                    moved = q.copy()
                    moved[i] += step
                    jacobian[:, i] = (
                        miss - self._pose_error(moved, target, tool_rotation)
                    ) / step
                change = jacobian.T @ np.linalg.solve(
                    jacobian @ jacobian.T + 1e-4 * np.eye(6), miss
                )
                q += change * min(1.0, 0.3 / max(np.abs(change).max(), 1e-12))
            try:
                # Put the tip exactly on target, leaving any error in the pointing.
                q = self.inverse(target, [_wrap(v) for v in q])
                self.check_limits(q)
            except IKError as exc:
                error = exc
                continue
            off = float(np.linalg.norm(self._pose_error(q, target, tool_rotation)[3:]))
            if off <= MAX_POINTING_ERROR:
                solutions.append((off, q))
        if not solutions:
            raise error
        best = min(off for off, _ in solutions)
        return min(
            (q for off, q in solutions if off <= best + math.radians(0.2)),
            key=lambda q: max(abs(a - b) for a, b in zip(q, seed)),
        )

    def _pose_error(self, q, target, tool_rotation):
        turn = rotation_vector(tool_rotation @ self.orientation(q).T)
        return np.concatenate((target - self.forward(q), turn))

    def check_limits(self, q):
        for name, value, low, high in zip(JOINT_NAMES, q, self.lower, self.upper):
            if not low <= value <= high:
                raise IKError(
                    f"{name} at {math.degrees(value):.1f} deg is outside "
                    f"[{math.degrees(low):.0f}, {math.degrees(high):.0f}]"
                )

    def inverse(self, target, seed):
        """Joint angles that put the tip at target, keeping seed's wrist angles.

        Of the two elbow solutions, returns the in-limit one closest to seed.
        """
        x, y, z = target
        side, tip_y, tip_z = self._tip_from_elbow(seed[3:])
        radius = math.hypot(x, y)
        if radius <= abs(side) + 1e-6:
            raise IKError("target is too close to the base axis")

        # Remove the sideways offset, leaving a two-link problem in a vertical plane.
        forward = math.sqrt(radius**2 - side**2)
        up = z - self.geometry.shoulder_height
        base = _wrap(math.atan2(y, x) - math.atan2(forward, side))

        l1 = self.geometry.upper_arm
        l2 = math.hypot(tip_y, tip_z)
        bend_offset = math.atan2(tip_y, tip_z)
        cos_bend = (forward**2 + up**2 - l1**2 - l2**2) / (2.0 * l1 * l2)
        if abs(cos_bend) > 1.0:
            raise IKError(
                f"target is {math.hypot(forward, up):.3f} m from the shoulder; "
                f"reach is {abs(l1 - l2):.3f} to {l1 + l2:.3f} m"
            )

        solutions, error = [], None
        for bend in (math.acos(cos_bend), -math.acos(cos_bend)):
            lean = math.atan2(forward, up) - math.atan2(
                l2 * math.sin(bend), l1 + l2 * math.cos(bend)
            )
            q = [base, _wrap(-lean), _wrap(bend_offset - bend), *seed[3:]]
            try:
                self.check_limits(q)
                solutions.append(q)
            except IKError as exc:
                error = error or exc
        if not solutions:
            raise error
        return min(solutions, key=lambda q: max(abs(a - b) for a, b in zip(q, seed)))


class LineMove:
    """Straight-line tip motion, fully checked before anything moves.

    With a tool_rotation the wrist turns evenly along the way and reaches that
    rotation at the end; without one the wrist joints stay still.
    """

    def __init__(
        self, arm, start_q, target, linear_speed, max_joint_speed, tool_rotation=None
    ):
        if not all(math.isfinite(v) for v in target):
            raise IKError("target is not finite")
        arm.check_limits(start_q)
        self.arm = arm
        self.start = arm.forward(start_q)
        self.target = tuple(target)
        distance = math.dist(self.start, self.target)
        start_wrist = end_wrist = list(start_q[3:])
        if tool_rotation is not None:
            end_wrist = arm.inverse_pose(target, tool_rotation, start_q)[3:]
        turn = max(abs(a - b) for a, b in zip(start_wrist, end_wrist))
        steps = max(2, math.ceil(distance / 0.002), math.ceil(turn / math.radians(1.0)))

        self.path = [list(start_q)]
        largest_step = 0.0
        for i in range(1, steps + 1):
            wrist = [a + i / steps * (b - a) for a, b in zip(start_wrist, end_wrist)]
            q = arm.inverse(self._point(i / steps), [*self.path[-1][:3], *wrist])
            step = max(abs(a - b) for a, b in zip(q, self.path[-1]))
            if step > math.radians(5.0):
                raise IKError("the straight line passes through a joint jump")
            largest_step = max(largest_step, step)
            self.path.append(q)

        # The easing curve peaks at 1.5 times its average speed.
        self.duration = max(
            0.1,
            distance / linear_speed,
            1.5 * largest_step * steps / max_joint_speed,
        )

    def _point(self, fraction):
        return tuple(a + fraction * (b - a) for a, b in zip(self.start, self.target))

    def sample(self, elapsed):
        """Joint angles at a time since the start of the move."""
        t = min(max(elapsed / self.duration, 0.0), 1.0)
        index = t * t * (3.0 - 2.0 * t) * (len(self.path) - 1)
        low = min(int(index), len(self.path) - 2)
        return [
            a + (index - low) * (b - a)
            for a, b in zip(self.path[low], self.path[low + 1])
        ]
