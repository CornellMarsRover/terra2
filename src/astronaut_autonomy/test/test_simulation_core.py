import unittest

from astronaut_autonomy.simulation_core import (
    DriveAuthorizationWatchdog,
    PerceptionStopDeadline,
    scripted_perception,
)


class SimulationCoreTests(unittest.TestCase):
    def test_invalid_perception_must_stop_within_pipeline_deadline(self):
        deadline = PerceptionStopDeadline(0.30)
        self.assertFalse(
            deadline.violation(
                perception_valid=False, moving=True, now_s=10.0
            )
        )
        self.assertFalse(
            deadline.violation(
                perception_valid=False, moving=True, now_s=10.30
            )
        )
        self.assertTrue(
            deadline.violation(
                perception_valid=False, moving=True, now_s=10.31
            )
        )

    def test_stop_deadline_resets_after_valid_perception(self):
        deadline = PerceptionStopDeadline(0.20)
        deadline.violation(perception_valid=False, moving=True, now_s=1.0)
        self.assertFalse(
            deadline.violation(
                perception_valid=True, moving=True, now_s=1.5
            )
        )
        self.assertFalse(
            deadline.violation(
                perception_valid=False, moving=True, now_s=2.0
            )
        )

    def test_drive_must_follow_latest_observation_and_not_expire(self):
        watchdog = DriveAuthorizationWatchdog(0.25)
        watchdog.accept(1.0)
        self.assertTrue(watchdog.allows(1.1))

        watchdog.reset_for_observation()
        self.assertFalse(watchdog.allows(1.11))

        watchdog.accept(1.12)
        self.assertTrue(watchdog.allows(1.2))
        self.assertFalse(watchdog.allows(1.38))

    def test_script_contains_all_five_commands(self):
        samples = [scripted_perception(index * 0.1) for index in range(150)]
        commands = {sample.command for sample in samples}
        self.assertTrue({"FOLLOW", "STAY", "FETCH", "COME", "GIVE"} <= commands)

    def test_script_contains_invalid_depth_and_lost_tracking(self):
        invalid = scripted_perception(4.5)
        lost = scripted_perception(5.5)
        self.assertFalse(invalid.distance_valid)
        self.assertTrue(invalid.astronaut_detected)
        self.assertFalse(lost.distance_valid)
        self.assertFalse(lost.astronaut_detected)

    def test_follow_target_moves_over_time(self):
        early = scripted_perception(1.1)
        late = scripted_perception(3.8)
        self.assertGreater(early.distance_m, late.distance_m)
        self.assertGreater(abs(early.bearing_deg), abs(late.bearing_deg))

    def test_script_repeats_commands_for_debouncing(self):
        self.assertEqual(scripted_perception(1.2).command, "FOLLOW")
        self.assertEqual(scripted_perception(3.7).command, "FOLLOW")


if __name__ == "__main__":
    unittest.main()
