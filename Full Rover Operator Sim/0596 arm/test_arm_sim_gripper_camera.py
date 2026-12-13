"""Keep ARM-0617 lens projections and wrist attachment separate from practice cameras."""
import math
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from arm_sim_camera import (
    ArmCamera, GRIPPER_CAMERAS, GRIPPER_CAMERA_HFOV, GRIPPER_CAMERA_VFOV, fit_feed, pinhole_matrix,
)


class GripperCameraTests(unittest.TestCase):
    def test_cad_camera_axes_converge_toward_gripper_midline(self):
        left, right = [ArmCamera(*GRIPPER_CAMERAS[i], GRIPPER_CAMERA_VFOV) for i in (1, 2)]
        xl, fl = left.pose(np.eye(4))
        xr, fr = right.pose(np.eye(4))
        self.assertGreater(np.linalg.norm(xl - xr), .12)
        self.assertGreater(xl[1], 0)
        self.assertLess(xr[1], 0)
        self.assertLess(fl[1, 0], 0)
        self.assertGreater(fr[1, 0], 0)
        for frame in (fl, fr):
            np.testing.assert_allclose(frame.T @ frame, np.eye(3), atol=1e-12)
            self.assertGreater(np.linalg.det(frame), 0.999999)

    def test_camera_moves_with_wrist_and_keeps_optical_axis(self):
        mount = np.eye(4)
        mount[:3, :3] = Rotation.from_euler("xyz", (23, -30, 17), degrees=True).as_matrix()
        mount[:3, 3] = (.4, -.2, .8)
        points = []
        for offsets in GRIPPER_CAMERAS.values():
            camera = ArmCamera(*offsets, GRIPPER_CAMERA_VFOV)
            lens, frame = camera.pose(mount)
            points.append(lens)
            np.testing.assert_allclose(frame, mount[:3, :3] @ camera.rotation)
            np.testing.assert_allclose(mount[:3, :3].T @ (lens - mount[:3, 3]), camera.xyz)
        np.testing.assert_allclose(np.linalg.norm(points[0] - points[1]),
                                   np.linalg.norm(np.subtract(GRIPPER_CAMERAS[1][0], GRIPPER_CAMERAS[2][0])))

    def test_native_aspect_and_nominal_horizontal_fov(self):
        rect = (16, 16, 320, 240)
        self.assertEqual(fit_feed(rect, (320, 240)), rect)
        self.assertEqual(fit_feed(rect, (640, 360)), (16, 46, 320, 180))
        k = pinhole_matrix(640, 360, GRIPPER_CAMERA_VFOV, GRIPPER_CAMERA_HFOV)
        self.assertAlmostEqual(math.degrees(2 * math.atan(320 / k[0, 0])), 66.)
        self.assertAlmostEqual(math.degrees(2 * math.atan(180 / k[1, 1])), 41.)
        np.testing.assert_array_equal(k[:2, 2], (319.5, 179.5))
        legacy = pinhole_matrix(320, 240, 66.)
        self.assertEqual(legacy[0, 0], legacy[1, 1])
