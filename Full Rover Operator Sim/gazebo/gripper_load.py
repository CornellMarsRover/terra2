"""Simulation-only load current inferred from actual Gazebo jaw-pad contacts."""

from dataclasses import dataclass
from math import hypot, isfinite

SIDES = ("left", "right")
PINION_RADIUS_M = .01016  # 16 teeth, 20 diametral pitch, REV-21-2196
CONTACT_TTL_S = .10
MIN_UPDATE_SPACING_S = 1/60
NOISE_FLOOR_N = .05


@dataclass(frozen=True)
class CurrentScale:
    # Explicit unmeasured example electronics, not ARM-0610 hardware parameters.
    gear_ratio: float = 1.
    efficiency: float = .8
    torque_constant_nm_a: float = .10
    max_current_a: float = 4.
    full_rumble_a: float = 3.

    def __post_init__(self):
        values = (self.gear_ratio, self.efficiency, self.torque_constant_nm_a,
                  self.max_current_a, self.full_rumble_a)
        if not all(isfinite(x) and x > 0 for x in values) or self.efficiency > 1:
            raise ValueError("Invalid synthetic gripper motor scale")

    def current(self, pad_sum_n):
        # Virtual work: the same notional pinion angle moves both racks.
        torque = PINION_RADIUS_M * pad_sum_n
        return min(self.max_current_a,
                   torque / (self.gear_ratio * self.efficiency * self.torque_constant_nm_a))


@dataclass(frozen=True)
class JawLoad:
    has_contact: bool
    left_n: float
    right_n: float
    load_current_a: float
    rumble: float
    calibrated: bool = False

    @property
    def total_n(self):
        return self.left_n + self.right_n


def normal_pressure(side, contacts):
    """Sum one body wrench per contact point, projected on its solver normal."""
    pad = f"arm_0610_{side}_pad"
    total = 0.
    for contact in contacts:
        first = contact.collision1.name.rsplit("::", 1)[-1] == pad
        second = contact.collision2.name.rsplit("::", 1)[-1] == pad
        if first == second:
            continue
        if not contact.normals or len(contact.normals) != len(contact.wrenches):
            raise ValueError("Incomplete Gazebo contact force packet")
        for normal, pair in zip(contact.normals, contact.wrenches, strict=True):
            force = (pair.body_1_wrench if first else pair.body_2_wrench).force
            n = (normal.x, normal.y, normal.z)
            f = (force.x, force.y, force.z)
            norm = hypot(*n)
            if not all(map(isfinite, (*n, *f))) or not isfinite(norm) or norm < 1e-6:
                raise ValueError("Invalid Gazebo contact force vector")
            projection = abs(sum(x*y for x,y in zip(n, f, strict=True))) / norm
            if not isfinite(projection):
                raise ValueError("Invalid Gazebo normal projection")
            total += projection
    if not isfinite(total):
        raise ValueError("Invalid Gazebo pad pressure")
    return total


class JawLoadFeedback:
    """ROS-message duck typing, no hardware or ROS dependency in this module."""

    def __init__(self, scale=None):
        self.scale = scale or CurrentScale()
        self.reset()

    def reset(self):
        self._latest = {}  # side -> (source sim stamp ns, local receive seconds, normal N)

    def update(self, side, msg, received_at):
        if side not in SIDES:
            raise ValueError("Expected left or right gripper pad")
        if not isfinite(received_at):
            return
        t = msg.header.stamp
        stamp = t.sec * 1_000_000_000 + t.nanosec
        old = self._latest.get(side)
        if stamp < 0 or (old and (stamp <= old[0] or received_at < old[1])):
            return
        # Contacts can publish at physics frequency. Parse at most 60Hz per
        # side; a duplicate or skipped packet never extends contact's lifetime.
        if old and msg.contacts and received_at - old[1] < MIN_UPDATE_SPACING_S:
            return
        try:
            force = normal_pressure(side, msg.contacts)
        except ValueError:
            force = 0.  # missing wrench is not a motor load
        self._latest[side] = stamp, received_at, force

    def sample(self, now):
        normal = []
        for side in SIDES:
            reading = self._latest.get(side)
            current = reading[2] if reading and 0. <= now-reading[1] < CONTACT_TTL_S else 0.
            normal.append(current)
        total = sum(normal)
        current_a = self.scale.current(total) if total > NOISE_FLOOR_N else 0.
        return JawLoad(bool(current_a), *normal, current_a,
                       min(1., current_a / self.scale.full_rumble_a))
