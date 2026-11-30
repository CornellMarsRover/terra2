import unittest

import numpy as np

from astronaut_autonomy.purple_core import is_purple_torso, purple_fraction


def pose_template():
    pose = [[0.0, 0.0, 0.0] for _ in range(17)]
    pose[5] = [40.0, 40.0, 0.9]   # left shoulder
    pose[6] = [60.0, 40.0, 0.9]   # right shoulder
    pose[11] = [43.0, 80.0, 0.9]  # left hip
    pose[12] = [57.0, 80.0, 0.9]  # right hip
    return pose


def solid_frame(bgr):
    frame = np.zeros((100, 100, 3), dtype=np.uint8)
    frame[:] = bgr
    return frame


PURPLE_BGR = (128, 0, 128)
RED_BGR = (0, 0, 255)
GRAY_BGR = (120, 120, 120)


class PurpleCoreTest(unittest.TestCase):
    def test_purple_torso_is_detected(self):
        frame = solid_frame(PURPLE_BGR)
        self.assertGreater(purple_fraction(frame, pose_template()), 0.9)
        self.assertTrue(is_purple_torso(frame, pose_template()))

    def test_red_torso_is_rejected(self):
        frame = solid_frame(RED_BGR)
        self.assertEqual(purple_fraction(frame, pose_template()), 0.0)
        self.assertFalse(is_purple_torso(frame, pose_template()))

    def test_gray_torso_is_rejected(self):
        self.assertFalse(is_purple_torso(solid_frame(GRAY_BGR), pose_template()))

    def test_unconfident_keypoints_give_unknown(self):
        pose = pose_template()
        pose[5][2] = 0.1
        frame = solid_frame(PURPLE_BGR)
        self.assertIsNone(purple_fraction(frame, pose))
        self.assertFalse(is_purple_torso(frame, pose))

    def test_torso_outside_image_gives_unknown(self):
        pose = pose_template()
        for index in (5, 6, 11, 12):
            pose[index][0] += 500.0
        self.assertIsNone(purple_fraction(solid_frame(PURPLE_BGR), pose))


if __name__ == "__main__":
    unittest.main()
