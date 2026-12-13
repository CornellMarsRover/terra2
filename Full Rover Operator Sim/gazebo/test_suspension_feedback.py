import math
import unittest

from suspension_feedback import JOINTS, suspension_state


class SuspensionFeedbackTests(unittest.TestCase):
    def test_round_trip_order_and_bump_sign(self):
        travel = [.012, -.004, .021, 0.]
        positions = dict(reversed(list(zip(JOINTS, travel))))
        observed = suspension_state(positions, {JOINTS[1]: .12, JOINTS[2]: math.nan})
        self.assertEqual(observed["travel_m"], travel)
        self.assertEqual(observed["velocity_m_s"], [None, .12, None, None])

    def test_absent_or_invalid_signal_is_not_fake_travel(self):
        self.assertIsNone(suspension_state({}, {}))
        positions = dict.fromkeys(JOINTS, 0.)
        positions[JOINTS[2]] = math.inf
        self.assertIsNone(suspension_state(positions, {}))
