import math
import unittest

from astronaut_autonomy.tracking_control import (
    MotionAuthorizationGate,
    TrackingConfig,
    VelocityCommand,
    VelocityRateLimiter,
    tracking_velocity,
)


class TrackingControlTests(unittest.TestCase):
    def setUp(self):
        self.config = TrackingConfig(
            follow_distance_m=2.0,
            come_distance_m=1.0,
            distance_deadband_m=0.1,
            standoff_resume_margin_m=0.25,
            bearing_deadband_deg=4.0,
            rotate_in_place_deg=30.0,
            linear_gain=0.5,
            angular_gain=1.0,
            maximum_linear=0.4,
            maximum_angular=0.5,
        )

    def test_far_target_moves_forward_with_bounded_turn(self):
        command = tracking_velocity(4.0, 10.0, 2.0, self.config)
        self.assertGreater(command.linear_x, 0.0)
        self.assertLessEqual(command.linear_x, 0.4)
        self.assertGreater(command.angular_z, 0.0)
        self.assertLessEqual(command.angular_z, 0.5)

    def test_large_bearing_rotates_in_place(self):
        command = tracking_velocity(4.0, -45.0, 2.0, self.config)
        self.assertEqual(command.linear_x, 0.0)
        self.assertLess(command.angular_z, 0.0)
        self.assertEqual(command.reason, "aligning")

    def test_target_distance_stops_forward_motion(self):
        command = tracking_velocity(2.05, 0.0, 2.0, self.config)
        self.assertTrue(command.stopped)
        self.assertEqual(command.reason, "at_standoff")

    def test_too_close_never_reverses(self):
        command = tracking_velocity(1.0, 0.0, 2.0, self.config)
        self.assertEqual(command.linear_x, 0.0)

    def test_invalid_perception_stops(self):
        command = tracking_velocity(
            4.0, 0.0, 2.0, self.config, perception_valid=False
        )
        self.assertTrue(command.stopped)
        self.assertEqual(command.reason, "invalid_perception")

    def test_emergency_stop_overrides_valid_target(self):
        command = tracking_velocity(
            4.0, 0.0, 2.0, self.config, emergency_stop=True
        )
        self.assertTrue(command.stopped)
        self.assertEqual(command.reason, "emergency_stop")

    def test_invalid_configuration_is_rejected(self):
        with self.assertRaises(ValueError):
            TrackingConfig(maximum_linear=1.1)


class MotionAuthorizationGateTests(unittest.TestCase):
    def setUp(self):
        self.gate = MotionAuthorizationGate(0.75)
        self.moving = VelocityCommand(linear_x=0.4, reason="approaching")

    def filter(self, now=1.1, state="FOLLOWING", estop=False):
        return self.gate.filter(
            self.moving,
            now_s=now,
            mission_state=state,
            emergency_stop=estop,
        )

    def test_fresh_valid_localization_authorizes_follow_and_come(self):
        self.gate.observe(
            valid_target=True, safety_stop=False, observed_at_s=1.0
        )
        self.assertEqual(self.filter(), self.moving)
        self.assertEqual(self.filter(state="COMING"), self.moving)

    def test_invalid_depth_and_lost_target_revoke_motion(self):
        self.gate.observe(
            valid_target=True, safety_stop=False, observed_at_s=1.0
        )
        self.gate.observe(
            valid_target=False, safety_stop=False, observed_at_s=1.2
        )
        stopped = self.filter(now=1.21)
        self.assertTrue(stopped.stopped)
        self.assertEqual(stopped.reason, "invalid_perception_gate")

    def test_safety_stop_and_estop_revoke_motion(self):
        self.gate.observe(
            valid_target=True, safety_stop=True, observed_at_s=1.0
        )
        self.assertTrue(self.filter().stopped)
        self.gate.observe(
            valid_target=True, safety_stop=False, observed_at_s=1.2
        )
        self.assertEqual(
            self.filter(now=1.21, estop=True).reason,
            "emergency_stop_gate",
        )

    def test_stale_communication_and_nonmoving_state_stop(self):
        self.gate.observe(
            valid_target=True, safety_stop=False, observed_at_s=1.0
        )
        self.assertEqual(
            self.filter(now=1.76).reason,
            "stale_perception_gate",
        )
        self.gate.observe(
            valid_target=True, safety_stop=False, observed_at_s=2.0
        )
        self.assertEqual(
            self.filter(now=2.1, state="STAYING").reason,
            "mission_state_gate",
        )

    def test_zero_command_is_never_changed(self):
        stopped = VelocityCommand(reason="operator_stay")
        self.assertIs(
            self.gate.filter(
                stopped,
                now_s=math.nan,
                mission_state="FOLLOWING",
                emergency_stop=True,
            ),
            stopped,
        )


class VelocityRateLimiterTests(unittest.TestCase):
    def setUp(self):
        self.limiter = VelocityRateLimiter(
            linear_acceleration_per_s=0.4,
            linear_deceleration_per_s=1.0,
            angular_rate_per_s=1.2,
            nominal_period_s=0.1,
        )

    def test_acceleration_and_steering_are_bounded(self):
        target = VelocityCommand(0.5, 0.6, "approaching")
        first = self.limiter.filter(target, now_s=1.0)
        second = self.limiter.filter(target, now_s=1.1)
        self.assertAlmostEqual(first.linear_x, 0.04)
        self.assertAlmostEqual(first.angular_z, 0.12)
        self.assertAlmostEqual(second.linear_x, 0.08)
        self.assertAlmostEqual(second.angular_z, 0.24)

    def test_normal_deceleration_is_faster_but_bounded(self):
        target = VelocityCommand(0.5, 0.0, "approaching")
        for index in range(10):
            moving = self.limiter.filter(target, now_s=1.0 + index * 0.1)
        braking = self.limiter.filter(
            VelocityCommand(reason="at_standoff"), now_s=2.0
        )
        self.assertGreater(braking.linear_x, 0.0)
        self.assertAlmostEqual(moving.linear_x - braking.linear_x, 0.1)

    def test_safety_stop_bypasses_rate_limit_and_resets(self):
        moving = VelocityCommand(0.5, 0.4, "approaching")
        self.limiter.filter(moving, now_s=1.0)
        stopped = self.limiter.filter(
            VelocityCommand(reason="invalid_perception"),
            now_s=1.01,
            immediate_stop=True,
        )
        self.assertTrue(stopped.stopped)
        restarted = self.limiter.filter(moving, now_s=2.0)
        self.assertAlmostEqual(restarted.linear_x, 0.04)


if __name__ == "__main__":
    unittest.main()
