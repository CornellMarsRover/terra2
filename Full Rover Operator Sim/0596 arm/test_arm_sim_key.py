"""Regression checks for the virtual two-lock practice fixture."""

import tempfile
import unittest
from pathlib import Path

import numpy as np

from arm_sim_capture import CapturePose
from arm_sim_key import KeyFixture, KeyTask, lock_tag_cue
from arm_sim_key_control import KeyApproach, guarded_key_goal, insertion_input
from arm_sim_key_trace import replay, save
from arm_sim_key_trial import controlled_transfer, transfer
from arm_sim_model import Arm0596


class KeyTaskTests(unittest.TestCase):
    def test_visibility_reports_only_current_lock_from_fresh_frames(self):
        sample = (1., [(0, None, None), (4, None, None), (4, None, None), (5, None, None)])
        self.assertEqual(lock_tag_cue(False, sample, 1.1), "Source tags: 1 visible")
        self.assertEqual(lock_tag_cue(True, sample, 1.1), "Destination tags: 2 visible")
        self.assertEqual(lock_tag_cue(True, (1., sample[1][:1]), 1.1), "Destination tags: none visible")
        self.assertEqual(lock_tag_cue(True, (1., []), 1.1), "Destination tags: none visible")
        self.assertEqual(lock_tag_cue(True, None, 1.1), "Destination tags: waiting for frame")
        for now, reset in ((1.4, 0.), (.9, 0.), (1.1, 1.01)):
            self.assertEqual(lock_tag_cue(True, sample, now, reset), "Destination tags: no fresh frame")

    def test_key_control_diagnostics_preserve_first_failure_after_retry(self):
        arm = Arm0596()
        fixture = KeyFixture()
        cases = (
            ([0., .5 * fixture.radial_clearance, 0.], "seated"),
            ([0., 1.5 * fixture.radial_clearance, 0.], "off_center"),
            ([-.002, 0., 0.], "depth_target_short"),
        )
        for offset, expected in cases:
            with self.subTest(expected=expected):
                result, _, _ = controlled_transfer(arm, fixture, np.array(offset), True)
                self.assertTrue(result["completed"])
                self.assertEqual(result["first_result"], expected)
                self.assertEqual(result["first_attempt"], expected == "seated")
                if expected == "off_center":
                    self.assertGreater(result["first_radial_error_mm"], 1000 * fixture.radial_clearance)
                elif expected == "depth_target_short":
                    self.assertLess(result["first_depth_mm"], 1000 * fixture.depth - 1.)

    def test_transfer_and_each_rejected_insertion_recover(self):
        arm = Arm0596()
        fixture = KeyFixture()
        self.assertTrue(transfer(arm, fixture)["seated_first_attempt"])
        for fault in ("shifted", "misclocked", "blocked"):
            with self.subTest(fault=fault):
                result = transfer(arm, fixture, fault=fault)
                self.assertFalse(result["seated_first_attempt"])
                self.assertTrue(result["false_turn_prevented"])
                self.assertEqual(result["attempts"], 2)
                self.assertTrue(result["completed"])

    def test_turn_direction_is_configurable(self):
        result = transfer(Arm0596(), KeyFixture(turn_angle=np.deg2rad(-60.)))
        self.assertAlmostEqual(result["lock_angle_deg"], -60., places=1)
        self.assertTrue(result["completed"])

    def test_lock_relative_roll_holds_nominal_tip(self):
        task = KeyTask(KeyFixture())
        point = task.grip_target() + [0., .002, -.001]
        task.toggle_grip(point, np.eye(3))
        self.assertTrue(task.held)
        target, attitude = task.jog_goal(point, np.eye(3), np.zeros(3), .6)
        np.testing.assert_allclose(target + attitude @ task.nominal_tip, task.tip, atol=1e-12)

    def test_preinsert_moves_sideways_only_after_retracting_and_retract_holds_roll(self):
        task = KeyTask(KeyFixture())
        attitude = np.eye(3)
        point = task.grip_target()
        task.toggle_grip(point, attitude)
        point = point - [.040, 0., 0.]
        task.update(point, attitude)
        offset = np.array([.004, .006, -.002])
        plan = KeyApproach(task, point, attitude, offset=offset)
        initial = plan.step(point, attitude)
        self.assertLess(initial[0][0], point[0])
        np.testing.assert_allclose(initial[0][1:], point[1:])
        np.testing.assert_allclose(initial[1], attitude)
        goal, orientation = plan.waypoints[-1]
        np.testing.assert_allclose(goal + orientation @ task.nominal_tip,
                                   task.fixture.lock(True) + offset - [.035, 0., 0.])
        retract = KeyApproach(task, goal, orientation, retract=True)
        target, target_attitude = retract.step(goal, orientation)
        self.assertLess(target[0], goal[0])
        np.testing.assert_allclose(target[1:], goal[1:])
        np.testing.assert_allclose(target_attitude, orientation)

    def test_depth_only_input_and_directional_joint_margin(self):
        translation, roll = insertion_input(np.array([.001, .002, .003]), .1, True)
        np.testing.assert_array_equal(translation, [.001, 0., 0.])
        self.assertEqual(roll, 0.)
        # Pick a nonsingular pose and put a synthetic upper stop one degree from J2.
        arm = Arm0596()
        q = np.array([.2, -.3, .7, .35, .4, -.2])
        _, point, attitude, jacobian = arm.forward(q)
        arm.upper[1] = q[1] + np.deg2rad(1.)
        for step in (-.006, .006):
            target = q.copy()
            target[1] += step
            _, goal_point, goal_frame, _ = arm.forward(target)
            goal, limited = guarded_key_goal(arm, q, point, attitude, jacobian, goal_point, goal_frame)
            self.assertIsNotNone(goal)
            self.assertEqual(limited, step > 0.)
            self.assertEqual(np.sign(goal[1] - q[1]), np.sign(step))

    def test_delayed_capture_waits_for_bracket_and_expires(self):
        history = CapturePose()
        before = np.zeros(6)
        after = np.full(6, .012)
        history.add(1., before)

        def pose(q):
            return q[:3], np.eye(3)

        self.assertIsNone(history.ready(1.04, pose, (1.01, b"pixels")))
        history.add(1.02, after)
        packet = history.ready(1.06, pose)
        self.assertEqual(packet[:2], (1.01, b"pixels"))
        np.testing.assert_allclose(packet[2], [.006, .006, .006])
        self.assertIsNone(history.ready(1.3, pose, (1.03, b"expired")))
        self.assertIsNone(history.frame)

    def test_recorded_key_transfer_replay_matches_score(self):
        actions = []
        task = KeyTask(KeyFixture())
        result = transfer(Arm0596(), task.fixture, task=task, actions=actions)
        self.assertTrue(result["completed"])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "practice.json"
            save(path, task, actions, (0, 0, 0), (0, 0, 0))
            replayed = replay(path)
        self.assertGreater(replayed["commands"], 0)
        self.assertTrue(replayed["matches_recording"])


if __name__ == "__main__":
    unittest.main()
