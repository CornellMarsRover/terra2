import unittest

import numpy as np

from arm_0610_grasp_model import GripperTravel, PINION_PITCH_RADIUS_M, WRIST_TO_GRIPPER, shared_pad_span


class CadGeometryTest(unittest.TestCase):
    def test_rigid_frame(self):
        rotation = WRIST_TO_GRIPPER[:3, :3]
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=3e-12)
        self.assertAlmostEqual(np.linalg.det(rotation), 1.)

    def test_equal_opposite_jaw_motion(self):
        travel = GripperTravel(0., .030)
        for q in (0., .005, .015, .030):
            left, right = travel.mesh_displacement(q)
            np.testing.assert_allclose(left, -right)
            self.assertAlmostEqual(np.linalg.norm(left), abs(q))
            self.assertAlmostEqual(travel.aperture(q), .08788 - 2*q)

    def test_travel_rejects_contact_interpenetration_and_nonfinite(self):
        for args in [(.006, .005), (-.001, .005), (0., .045), (0., np.nan)]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                GripperTravel(*args)
        gripper = GripperTravel(0., .030)
        for q in (float("nan"), -.00201, .03001):
            with self.subTest(q=q), self.assertRaises(ValueError):
                gripper.mesh_displacement(q)

    def test_nominal_pitch_is_not_servo_to_jaw_calibration(self):
        travel = GripperTravel(0., .04)
        self.assertFalse(travel.verified)
        self.assertAlmostEqual(travel.direct_rack_displacement(.5), .5*PINION_PITCH_RADIUS_M)
        self.assertAlmostEqual(travel.direct_rack_displacement(10.), .04)

    def test_both_pad_faces_support_48_by_38_mm(self):
        lo, hi = shared_pad_span()
        np.testing.assert_allclose(hi-lo, (.048695, .03835), atol=1e-5)
