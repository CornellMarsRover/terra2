import math
import random

import numpy as np
import pytest

from moveit_servo.kinematics import (
    ArmGeometry,
    ArmKinematics,
    IKError,
    LineMove,
    matrix_from_quaternion,
    quaternion,
    rotation,
    rotation_vector,
)

# Tool pointing straight ahead with the camera upright: x right, y down, z forward.
FORWARD = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=float)

LOWER = [math.radians(v) for v in (-60, -75, -135)]
UPPER = [math.radians(v) for v in (60, 15, -20)]
START = [math.radians(v) for v in (0, -22, -91, 0, 0, 0)]


@pytest.fixture
def arm():
    return ArmKinematics(ArmGeometry(), LOWER, UPPER)


def test_zero_pose_is_straight_up(arm):
    assert arm.forward([0.0] * 6) == pytest.approx((0.024945, 0.0, 0.8382))


def test_ik_matches_fk_with_any_wrist_angle(arm):
    rng = random.Random(1)
    solved = 0
    for _ in range(2000):
        q = [rng.uniform(a, b) for a, b in zip(LOWER, UPPER)]
        q += [rng.uniform(-1.5, 1.5) for _ in range(3)]
        target = arm.forward(q)
        if target[1] * math.cos(q[0]) - target[0] * math.sin(q[0]) < 0.05:
            continue  # tip behind the base; the solver only reaches forward
        assert arm.forward(arm.inverse(target, q)) == pytest.approx(target, abs=1e-9)
        solved += 1
    assert solved > 1000


def test_taught_keys_are_keyboard_distances_apart():
    # Pressed positions from cmr_rovernet/config/taught_arm_positions.json. The
    # tool was not measured; 0.12 m is the length that best fits the key spacing.
    arm = ArmKinematics(ArmGeometry(tool_length=0.12), LOWER, UPPER)
    taught = {
        "C": (1.673782349, -9.737670898, -23.300842285),
        "R": (1.444885254, -9.125671387, -22.594680786),
        "M": (-0.170959473, -9.439041138, -23.454483032),
    }
    tip = {
        key: arm.forward(
            [2 * math.pi * m / r for m, r in zip(motors, (100, 120, 100))] + [0.0] * 3
        )
        for key, motors in taught.items()
    }
    assert math.dist(tip["C"], tip["M"]) == pytest.approx(0.0762, abs=0.008)
    assert math.dist(tip["C"], tip["R"]) == pytest.approx(0.0384, abs=0.008)
    assert tip["M"][0] > tip["C"][0]  # M is to the right of C
    assert tip["R"][2] > tip["C"][2]  # R is above C


def test_square_is_straight_and_within_speed(arm):
    q = START
    x, y, z = arm.forward(q)
    limit = math.radians(8)
    for target in [(x + 0.1, y, z), (x + 0.1, y, z + 0.1), (x, y, z + 0.1), (x, y, z)]:
        move = LineMove(arm, q, target, 0.03, limit)
        begin, last = arm.forward(q), q
        for i in range(1, 501):
            q = move.sample(move.duration * i / 500)
            tip = arm.forward(q)
            detour = math.dist(begin, tip) + math.dist(tip, target)
            assert detour - math.dist(begin, target) < 1e-4
            speed = max(abs(a - b) for a, b in zip(q, last)) / (move.duration / 500)
            assert speed <= limit * 1.01
            last = q
        assert tip == pytest.approx(target, abs=1e-6)
    assert q == pytest.approx(START, abs=1e-6)


@pytest.mark.parametrize(
    "target", [(0, 2, 0), (0, 0, 0.5), (0, -0.5, 0.2), (math.nan, 0.5, 0.2)]
)
def test_bad_targets_are_rejected(arm, target):
    with pytest.raises(IKError):
        LineMove(arm, START, target, 0.03, 0.1)


def test_start_outside_limits_is_rejected(arm):
    with pytest.raises(IKError):
        LineMove(arm, [0.0] * 6, (0, 0.5, 0.2), 0.03, 0.1)


def test_quaternion_round_trip():
    rng = np.random.default_rng(1)
    for _ in range(200):
        axis = rng.normal(size=3)
        m = rotation(axis / np.linalg.norm(axis), rng.uniform(-math.pi, math.pi))
        assert matrix_from_quaternion(quaternion(m)) == pytest.approx(m, abs=1e-9)


@pytest.mark.parametrize("tool_length", [0.0, 0.12])
def test_tool_can_point_into_a_tilted_keyboard(tool_length):
    wrist = [math.radians(v) for v in (170, 100, 170)]
    arm = ArmKinematics(
        ArmGeometry(tool_length=tool_length), LOWER + [-v for v in wrist], UPPER + wrist
    )
    q = [math.radians(v) for v in (12, -22, -91, 0, 0, 0)]
    exact = total = 0
    for x in (-0.15, 0.05, 0.2):
        for z in (0.25, 0.37):
            for yaw, pitch in ((0, 0), (8, 8), (-8, 8), (8, -8)):
                tool = (
                    rotation((0, 0, 1), math.radians(yaw))
                    @ rotation((1, 0, 0), math.radians(pitch))
                    @ FORWARD
                )
                target = (x, 0.5, z)
                move = LineMove(arm, q, target, 0.03, math.radians(8), tool)
                q = move.sample(move.duration)
                assert arm.forward(q) == pytest.approx(target, abs=1e-5)
                off = np.linalg.norm(rotation_vector(tool @ arm.orientation(q).T))
                assert off < math.radians(6.0)
                exact += off < math.radians(0.1)
                total += 1
                middle = arm.forward(move.sample(move.duration / 2))
                detour = math.dist(move.start, middle) + math.dist(middle, target)
                assert detour - math.dist(move.start, target) < 1e-3
    assert exact >= total - 2
