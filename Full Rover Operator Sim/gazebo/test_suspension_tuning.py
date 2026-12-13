from pathlib import Path
from subprocess import CompletedProcess, TimeoutExpired
from unittest import TestCase
from unittest.mock import Mock

from suspension_force import Profile
from suspension_tuning import SuspensionTuning


class TuningTests(TestCase):
    def setUp(self):
        p = Profile.read(Path(__file__).with_name("suspension_workbench.example.json"))
        self.request = Mock(return_value=CompletedProcess([], 0, "data: true\n", ""))
        self.tuning = SuspensionTuning(p, run=self.request)
        self.default = self.tuning.state()["startup"]

    def test_applies_all_four_values_and_can_restore(self):
        updated = {**self.default, "spring_n_m": 18000, "preload_m": .011,
                   "compression_n_s_m": 510, "rebound_n_s_m": 770}
        self.assertEqual(self.tuning.apply(updated), {"current": updated, "startup": self.default})
        self.assertEqual(self.request.call_args.args[0][-1], "data: 18000 data: 0.011 data: 510 data: 770")
        self.assertEqual(self.tuning.apply(self.default)["current"], self.default)

    def test_rejects_invalid_or_unacknowledged_settings(self):
        for invalid in (False, -1, 100001, float("nan"), 10**500):
            with self.assertRaises(ValueError):
                self.tuning.apply({**self.default, "spring_n_m": invalid})
        self.request.assert_not_called()
        self.request.return_value.stdout = "Service request timed out"
        with self.assertRaises(RuntimeError):
            self.tuning.apply({**self.default, "spring_n_m": 18000})
        self.request.side_effect = TimeoutExpired("gz", 2)
        with self.assertRaises(RuntimeError):
            self.tuning.apply(self.default)
        self.assertEqual(self.tuning.state()["current"], self.default)