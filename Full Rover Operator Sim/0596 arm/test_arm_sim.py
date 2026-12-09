"""Regression checks for 0596 geometry, TCP and bounded pose IK."""

import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from arm_0596_ik import Arm as Reference
from arm_sim_model import ANGLE_TOL, POSITION_TOL, URDF, Arm0596


class ArmSimTests(unittest.TestCase):
    def test_fk_matches_original_urdf_chain(self):
        arm = Arm0596()
        reference = Reference(URDF)
        rng = np.random.default_rng(596)
        for q in [np.zeros(6), *rng.uniform(-np.pi, np.pi, (30, 6))]:
            _, xyz, attitude, jacobian = arm.forward(q)
            expected = reference.forward(q)
            for actual, old in zip((xyz, attitude, jacobian), expected):
                np.testing.assert_allclose(actual, old, atol=1e-12)
        np.testing.assert_allclose(arm.forward(np.zeros(6))[1],
                                   [0.406781417, -0.027619627, 0.649464875], atol=1e-12)

    def test_tcp_transform_and_jacobian_match_finite_differences(self):
        offset = np.array([0.04, -0.03, 0.11])
        rpy = [0.1, -0.7, 0.3]
        arm = Arm0596(tcp_xyz=offset, tcp_rpy=rpy)
        q = np.array([0.3, 0.6, -0.7, 0.08, 0.3, -0.2])
        links, point, attitude, jacobian = arm.forward(q)
        flange = links[-1]
        np.testing.assert_allclose(point, flange[:3, 3] + flange[:3, :3] @ offset)
        np.testing.assert_allclose(attitude, flange[:3, :3] @ Rotation.from_euler("xyz", rpy).as_matrix())
        h = 1e-6
        for index in range(6):
            step = np.eye(6)[index] * h
            _, plus, plus_rot, _ = arm.forward(q + step)
            _, minus, minus_rot, _ = arm.forward(q - step)
            change = Rotation.from_matrix(plus_rot @ minus_rot.T).as_rotvec()
            np.testing.assert_allclose(jacobian[:, index], np.r_[plus - minus, change] / (2 * h),
                                       atol=1e-9)

    def test_pose_ik_reaches_nearby_targets(self):
        arm = Arm0596(tcp_xyz=(0.03, 0.01, 0.05), tcp_rpy=(0.2, -0.1, 0.6))
        rng = np.random.default_rng(596)
        for _ in range(40):
            goal = arm.bound(rng.uniform(-1, 1, 6))
            start = arm.bound(goal + rng.uniform(-0.055, 0.055, 6))
            _, target, attitude, _ = arm.forward(goal)
            result = arm.solve(target, start, attitude)
            self.assertTrue(result.converged, result)
            _, actual, rotation, _ = arm.forward(result.q)
            self.assertLessEqual(np.linalg.norm(target - actual), POSITION_TOL)
            self.assertLessEqual(Rotation.from_matrix(attitude @ rotation.T).magnitude(), ANGLE_TOL)

    def test_position_mode_preserves_roll_and_unreachable_targets_fail(self):
        arm = Arm0596()
        start = np.array([0.2, 0.3, -0.4, 0.7, -0.2, -0.5])
        goal = start + [0.01, -0.025, 0.01, 0, 0.02, 0]
        result = arm.solve(arm.forward(goal)[1], start, locked=(3, 5))
        self.assertTrue(result.converged, result)
        np.testing.assert_equal(result.q[[3, 5]], start[[3, 5]])
        far = arm.solve(np.array([3., 3., 5.]), start)
        self.assertFalse(far.converged)
        self.assertGreaterEqual(far.q[1], arm.lower[1])
        self.assertLessEqual(far.q[1], arm.upper[1])
        np.testing.assert_allclose(arm.display_angles(arm.zero), 0., atol=1e-12)
        self.assertAlmostEqual(arm.display_angles(arm.bound([0, 5, 0, 0, 0, 0]))[1], 90.)


if __name__ == "__main__":
    unittest.main()
