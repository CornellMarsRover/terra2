"""Regression checks for 0596 geometry, TCP and bounded pose IK."""

import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from arm_0596_ik import Arm as Reference
from arm_sim_camera import (
    ArmCamera, BOARD_X, BOARD_Y, BOARD_Z, BUTTON_START, BUTTON_TRAVEL, BUTTON_Z,
    DEFAULT_CAMERA_LINK, stop_at_panel,
)
from arm_sim_assist import CLUTCH_SCALE, Observation, blend_jog
from arm_sim_backlash import ShoulderBacklash, shoulder_output
from arm_sim_contact import PracticeButton, guarded_motion, tool_penetration
from arm_sim_vision import panel_button_reference, tag_in_base
from arm_sim_control import JogRamp, solve_forearm_jog, stick_response
from arm_sim_native import KERNEL, bounded_step
from arm_sim_ma600 import MA600Channel, MA600Feedback
from arm_sim_reversal import replay
from arm_sim_model import ANGLE_TOL, POSITION_TOL, URDF, Arm0596, cylindrical_jog


class ArmSimTests(unittest.TestCase):
    def test_controller_ramps_and_stops_on_neutral(self):
        ramp = JogRamp()
        self.assertEqual(stick_response(1.), 1.)
        self.assertLess(stick_response(.5), .5)
        self.assertAlmostEqual(ramp.update((np.array([1., 0., 0.]), 0.), .02)[0][0], .18)
        self.assertAlmostEqual(ramp.update((np.array([-1., 0., 0.]), 0.), .02)[0][0], -.18)
        self.assertIsNone(ramp.update(None, .02))
        np.testing.assert_equal(ramp.rate, np.zeros(4))

    def test_combined_command_recovers_at_reach_limit(self):
        arm = Arm0596()
        start = np.array([.32889549, .88855542, -1.28291203, 0., arm.forearm_aligned_wrist, 0.])
        point = arm.forward(start)[1]
        pivot, dt = arm.offsets[0, :2], 1. / 60
        jog = np.array([1., .4, .5])
        target = cylindrical_jog(point, pivot, jog, dt)
        result, assisted, limited = solve_forearm_jog(
            arm, start, point, target, target, dt)
        self.assertIsNotNone(result)
        self.assertTrue(limited)
        self.assertFalse(assisted)
        self.assertLessEqual(np.max(np.abs(result.q - start)), np.deg2rad(100) * dt)
        self.assertGreater((arm.forward(result.q)[1] - point) @ (target - point), 0)

    def test_panel_stop_allows_full_button_travel_and_retreat(self):
        point = np.array([BOARD_X - .05, BOARD_Y, BUTTON_Z])
        target = point + [.10, 0., 0.]
        contact = stop_at_panel(point, target)
        self.assertAlmostEqual(contact[0], BUTTON_START + BUTTON_TRAVEL)
        self.assertIs(stop_at_panel(contact, point), point)
        plain = point + [0., .12, 0.]
        self.assertAlmostEqual(stop_at_panel(plain, plain + [.10, 0., 0.])[0], BOARD_X - .004)
        outside = plain + [0., .3, 0.]
        free = outside + [.1, 0., 0.]
        self.assertIs(stop_at_panel(outside, free), free)

    def test_motion_guard_blocks_ground_and_detects_lateral_panel_entry(self):
        arm = Arm0596()
        goal = arm.bound(np.deg2rad([0., -76.61, -171., 0., -.556, 0.]))
        self.assertLess(arm.forward(goal)[1][2], -.35)
        safe, stopped = guarded_motion(arm, np.zeros(6), goal)
        self.assertTrue(stopped)
        self.assertGreater(arm.forward(safe)[1][2], 0.)
        self.assertEqual(tool_penetration([.548, -.005, .61]), 0.)
        self.assertGreater(tool_penetration([.548, .01, .61]), 0.)

    def test_button_counts_once_until_released(self):
        button = PracticeButton()
        for depth in (.0, .007, .008, .010, .005, .010):
            button.update([BUTTON_START + depth, BOARD_Y, BUTTON_Z])
        self.assertEqual(button.presses, 1)
        button.update([BUTTON_START + .002, BOARD_Y, BUTTON_Z])
        button.update([BUTTON_START + .010, BOARD_Y, BUTTON_Z])
        self.assertEqual(button.presses, 2)

    def test_tag_normal_assist_preserves_operator_approach(self):
        point = np.zeros(3)
        target = np.array([.002, 0., 0.])
        tag = Observation(1., "Tag 12", point, np.array([.2, .1, 0.]),
                          normal=np.array([1., 0., 0.]))
        adjusted = blend_jog(point, target, tag, .02, 1.1)
        self.assertEqual(adjusted[0], target[0])
        self.assertGreater(adjusted[1], 0.)

    @unittest.skipIf(KERNEL is None, "native library not installed")
    def test_native_jog_matches_numpy_fallback(self):
        rng = np.random.default_rng(596)
        for _ in range(100):
            j, error = rng.normal(size=(3, 3)), rng.normal(size=3)
            lower, upper = rng.uniform(-.1, 0., 3), rng.uniform(0., .1, 3)
            native = bounded_step(j, error, lower, upper)
            with patch("arm_sim_native.KERNEL", None):
                fallback = bounded_step(j, error, lower, upper)
            np.testing.assert_allclose(native, fallback, atol=1e-12)
            self.assertTrue(np.all((native >= lower) & (native <= upper)))

    def test_shoulder_play_holds_output_on_unloaded_reversal(self):
        self.assertEqual(shoulder_output(.004, 0., .005, 0), 0.)
        self.assertAlmostEqual(shoulder_output(.007, 0., .005, 0), .002)
        self.assertAlmostEqual(shoulder_output(-.002, .002, .005, 0), .002)
        self.assertAlmostEqual(shoulder_output(.007, 0., .005, -1), .002)
        self.assertAlmostEqual(shoulder_output(.007, .002, .005, 1), .012)

    def test_shoulder_bias_compensates_the_loaded_pose(self):
        arm = Arm0596()
        pitch = np.deg2rad(.55)
        base = ShoulderBacklash(arm, pitch)
        loaded = ShoulderBacklash(arm, pitch, compensation=True)
        np.testing.assert_array_equal(base.estimate, np.zeros(6))
        self.assertAlmostEqual(abs(base.actual[1]), pitch / 2)
        np.testing.assert_allclose(loaded.actual, loaded.estimate, atol=1e-12)
        self.assertAlmostEqual(loaded.encoder(loaded.estimate)[1], -loaded.bias)
        pose = np.array([.05, .03, -.02, 0., 0., 0.])
        fitted, blocked = loaded.move(pose)
        self.assertFalse(blocked)
        np.testing.assert_allclose(fitted, loaded.actual, atol=1e-12)

    def test_camera_relative_error_uses_the_estimate_without_hiding_backlash(self):
        arm, camera = Arm0596(), ArmCamera()
        plant = ShoulderBacklash(arm, np.deg2rad(.55))
        truth = np.array([.546, .2, .61])
        actual_links, actual_tcp, _, _ = arm.forward(plant.actual)
        estimated_links, estimated_tcp, _, _ = arm.forward(plant.estimate)
        actual_lens, actual_frame = camera.pose(actual_links[4])
        estimate_lens, estimate_frame = camera.pose(estimated_links[4])
        ray = actual_frame.T @ (truth - actual_lens)
        optical = np.array([-ray[1], -ray[2], ray[0]])
        target = tag_in_base(optical, estimate_lens, estimate_frame)
        self.assertGreater(np.linalg.norm(target - truth), .001)
        np.testing.assert_allclose(estimate_frame.T @ (target - estimated_tcp),
                                   actual_frame.T @ (truth - actual_tcp), atol=1e-12)

    def test_ma600_quantizes_all_output_joints_and_unwraps_both_directions(self):
        feedback = MA600Feedback(13)
        half_count = feedback.radians_per_count / 2
        for angle in np.deg2rad(np.linspace(0., 750., 61)):
            outputs = np.array([angle, -angle, .5*angle, -.5*angle, .25*angle, -.25*angle])
            counts = feedback.counts(outputs)
            self.assertTrue(np.all((counts >= 0) & (counts < feedback.counts_per_turn)))
            np.testing.assert_allclose(feedback.sample(outputs), outputs, atol=half_count + 1e-12)

    def test_ma600_jog_uses_output_angle_without_a_fitted_shoulder_offset(self):
        arm = Arm0596()
        sensor = MA600Feedback(13)
        plant = ShoulderBacklash(arm, np.deg2rad(.55), feedback=sensor)
        self.assertEqual(plant.bias, 0.)
        self.assertGreater(abs(plant.estimate[1]), np.deg2rad(.24))
        self.assertEqual(plant.encoder(plant.estimate)[1], 0.)
        target = np.array([.03, -.01, .015, -.02, .01, -.01])
        for _ in range(3):
            measured, blocked = plant.move(target)
            self.assertFalse(blocked)
        np.testing.assert_allclose(measured, plant.actual, atol=sensor.radians_per_count / 2)
        np.testing.assert_allclose(measured, target, atol=sensor.radians_per_count / 2)
        self.assertAlmostEqual(abs(plant.actual[1] - plant.motor[1]), np.deg2rad(.275))

    def test_ma600_large_slider_move_preserves_the_commanded_turn(self):
        arm = Arm0596()
        sensor = MA600Feedback(13)
        plant = ShoulderBacklash(arm, feedback=sensor)
        pose = np.zeros(6)
        # Joint 6 is continuous; issue a near-full-turn simulated slider jump.
        pose[5] = np.deg2rad(358.)
        measured, blocked = plant.move(pose)
        self.assertFalse(blocked)
        np.testing.assert_allclose(measured, pose, atol=sensor.radians_per_count / 2)

    def test_ma600_transport_preserves_sample_age_and_rejects_bad_packets(self):
        channel = MA600Channel(.05)
        good = np.zeros(6)
        channel.submit(1., good)
        self.assertIsNone(channel.read(1.049))
        np.testing.assert_array_equal(channel.read(1.06), good)
        channel.submit(.9, np.ones(6))
        np.testing.assert_array_equal(channel.read(1.08), good)
        self.assertIsNone(channel.read(1.11))
        channel.submit(1.12, good)
        channel.submit(1.13, np.full(6, np.nan))
        self.assertIsNone(channel.read(1.18))

    def test_ma600_fault_replays_inhibit_motion_and_wait_for_neutral(self):
        for scenario in ("dropped", "invalid"):
            with self.subTest(scenario=scenario):
                rows = replay(Arm0596(), np.deg2rad(.55), 13, scenario)
                stale = [i for i, row in enumerate(rows) if not row["sensor_fresh"]]
                self.assertTrue(stale)
                self.assertTrue(all(rows[i]["motor_step_deg"] == 0. for i in stale))
                self.assertTrue(any(row["sensor_fresh"] and not row["jog_armed"]
                                    and not row["neutral"] for row in rows[stale[-1]+1:73]))
                self.assertEqual(rows[-1]["presses"], 1)

    def test_ma600_mounting_zero_correction(self):
        offset = np.deg2rad([0., .2, 0., 0., 0., 0.])
        raw = MA600Feedback(13, zero_error=offset).sample(np.zeros(6))
        corrected = MA600Feedback(13, offset, offset).sample(np.zeros(6))
        self.assertGreater(raw[1], np.deg2rad(.15))
        self.assertLess(abs(corrected[1]), np.deg2rad(.023))

    def test_panel_tag_fallback_infers_button_and_rejects_disagreement(self):
        frame = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])
        fixed = [(12, np.array([BOARD_X - .004, BOARD_Y + .10, BOARD_Z]), frame, .10),
                 (27, np.array([BOARD_X - .004, BOARD_Y - .10, BOARD_Z]), frame, .20)]
        inferred = panel_button_reference(fixed, 1., np.zeros(3))
        np.testing.assert_allclose(inferred.target, [BUTTON_START, BOARD_Y, BUTTON_Z], atol=1e-12)
        self.assertEqual(inferred.captured_at, 1.)
        self.assertIsNone(panel_button_reference([], 2., np.zeros(3)))
        fixed[1][1][1] += .030
        self.assertIsNone(panel_button_reference(fixed, 2., np.zeros(3)))

    def test_clutch_changes_small_jogs_by_ten_without_ik_deadband(self):
        arm = Arm0596()
        _, point, _, _ = arm.forward(np.zeros(6))
        pivot = arm.offsets[0, :2]
        full = cylindrical_jog(point, pivot, [1, 0, 0], .016)
        slow = cylindrical_jog(point, pivot, [1, 0, 0], .016 * CLUTCH_SCALE)
        np.testing.assert_allclose(slow - point, (full - point) / 10, atol=1e-12)
        solved = arm.solve(slow, np.zeros(6), locked=(3, 5), position_tol=.000005)
        self.assertTrue(solved.converged)
        self.assertGreater(np.linalg.norm(solved.q), .0001)

    def test_assist_is_bounded_and_yields_to_operator(self):
        point = np.array([0., 0., 0.])
        tag = Observation(10., "Tag 12", point, np.array([.20, .20, 0.]))
        toward = np.array([.002, 0., 0.])
        adjusted = blend_jog(point, toward, tag, .020, 10.1)
        self.assertGreater(adjusted[1], 0)
        self.assertLessEqual(np.linalg.norm(adjusted - toward), .000601)
        self.assertGreater(np.linalg.norm(adjusted - toward), .0005)
        for manual in (-toward, point):
            np.testing.assert_equal(blend_jog(point, manual, tag, .020, 10.1), manual)
        np.testing.assert_equal(blend_jog(point, toward, tag, .020, 10.4), toward)
        ray = Observation(10., "button", np.array([-.20, .10, 0.]),
                          np.array([1., 0., 0.]), bearing_only=True)
        lateral = np.array([0., .002, 0.])
        result = blend_jog(point, lateral, ray, .020, 10.1)
        self.assertGreater(result[1], lateral[1])
        self.assertEqual(result[0], 0.)

    def test_cad_camera_moves_with_upper_arm_and_ignores_wrist_joints(self):
        arm = Arm0596(tcp_xyz=(0.2, -0.02, 0.08), tcp_rpy=(0.1, -0.2, 0.5))
        camera = ArmCamera()
        index = arm.links.index(DEFAULT_CAMERA_LINK)
        home, _, _, _ = arm.forward(np.zeros(6))
        lens, frame = camera.pose(home[index])
        np.testing.assert_allclose(lens, [.09474, .05822, .55459], atol=5e-6)
        np.testing.assert_allclose(frame[:, 0], arm.axes[3], atol=1e-4)
        wrist_only, _, _, _ = arm.forward([0, 0, 0, 0, 0.3, -0.8])
        moved_lens, moved_frame = camera.pose(wrist_only[index])
        np.testing.assert_allclose(moved_lens, lens)
        np.testing.assert_allclose(moved_frame, frame)
        rolled, _, _, _ = arm.forward([0, 0, 0, np.pi / 3, 0, 0])
        moved_lens, moved_frame = camera.pose(rolled[index])
        self.assertGreater(np.linalg.norm(moved_lens - lens), 0.04)
        np.testing.assert_allclose(moved_frame[:, 0], frame[:, 0], atol=1e-4)
        self.assertAlmostEqual(frame[:, 2] @ moved_frame[:, 2], 0.5, places=5)

    def test_cylindrical_jogs_use_the_j1_pivot_and_independent_axes(self):
        arm = Arm0596()
        _, point, _, _ = arm.forward(np.zeros(6))
        pivot = arm.offsets[0, :2]
        turn = cylindrical_jog(point, pivot, [0, 1, 0], 0.4)
        expected = arm.forward([np.deg2rad(10), 0, 0, 0, 0, 0])[1]
        np.testing.assert_allclose(turn, expected, atol=1e-12)
        raised = cylindrical_jog(point, pivot, [0, 0, 1], 0.2)
        np.testing.assert_allclose(raised, point + [0, 0, 0.02])
        extended = cylindrical_jog(point, pivot, [1, 0, 0], 0.2)
        self.assertAlmostEqual(np.linalg.norm(extended[:2] - pivot) -
                               np.linalg.norm(point[:2] - pivot), 0.02)
        self.assertAlmostEqual(extended[2], point[2])
        retracted = cylindrical_jog(point, pivot, [-1, 0, 0], 10)
        np.testing.assert_allclose(retracted[:2], pivot)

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
