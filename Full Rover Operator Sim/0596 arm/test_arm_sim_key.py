"""Regression checks for the virtual two-lock practice fixture."""

import tempfile
import unittest
from pathlib import Path

import numpy as np

from arm_sim_key import KeyFixture, KeyTask
from arm_sim_key_trace import replay, save
from arm_sim_key_trial import transfer
from arm_sim_model import Arm0596


class KeyTaskTests(unittest.TestCase):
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
