"""Tests for the optional control and actuator models."""

import tempfile
from contextlib import redirect_stdout
from io import StringIO
import unittest
from pathlib import Path

import numpy as np

from arm_sim_advanced_control import (ForceEstimate, ForceHistory, JerkRamp, JogTransport, assist_delta,
                                      estimate_force, predictive_goal, segment_distance, self_penetration)
from arm_sim_backlash import ShoulderBacklash
from arm_sim_contact import clearances
from arm_sim_current import CurrentConfig, CurrentModel, MotorCurrents
from arm_sim_dynamics import ActuatorConfig, ElectricalPlant, RigidDynamics, Transmission
from arm_sim_key import KeyFixture, KeyTask, solve_key_jog, roll_frame
from arm_sim_ma600 import MA600Feedback, MA600Channel
from arm_sim_key_control import guarded_key_goal, seated_roll_input
from scipy.spatial.transform import Rotation
from arm_sim_model import Arm0596


class AdvancedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = Arm0596()
        cls.current = CurrentConfig.load()
        cls.actuator = ActuatorConfig.load()
        cls.q = np.array([.3, .2, -.5, .3, -.6, .25])

    def test_wrench_direction_and_staleness(self):
        jacobian = self.arm.kinematics(self.q)[-1]
        wrench = np.array([-12., 2., 1., .1, .2, -.1])
        sample = MotorCurrents(1., -jacobian.T @ wrench / self.current.kt,
                               np.zeros(6), np.zeros(6))
        force = estimate_force(jacobian, sample, self.current, 1.)
        np.testing.assert_allclose(force.wrench, wrench, atol=.15)
        self.assertGreater(force.confidence, .9)
        self.assertIsNone(estimate_force(jacobian, sample, self.current, 1.2))
        singular = estimate_force(np.zeros((6, 6)), sample, self.current, 1.)
        self.assertEqual(singular.confidence, 0.)

    def test_force_history_pairs_capture_time_and_rejects_stale(self):
        history = ForceHistory()
        zero = np.zeros(6)
        a = MotorCurrents(1., zero, zero, zero)
        b = MotorCurrents(1.04, zero, zero, zero)
        history.add(a)
        history.add(b)
        self.assertIs(history.match(1.005, 1.06), a)
        self.assertIs(history.match(1.035, 1.06), b)
        self.assertIsNone(history.match(1., 1.2))
        history.add(None)
        self.assertIsNone(history.match(1.04, 1.06))

    def test_admittance_clutch_and_force_following(self):
        dt = .02
        delta = np.array([.001, 0., 0.])
        normal = np.array([1., 0., 0.])
        force = ForceEstimate(np.array([-12., 0., 0., 0., 0., 0.]), 1., 0.)
        forward = assist_delta(delta, normal, "axis", .01, None, dt)
        resisted = assist_delta(delta, normal, "axis", .01, force, dt)
        self.assertLess(resisted[0], forward[0])
        np.testing.assert_array_equal(assist_delta(-delta, normal, "axis", .001, force, dt), -delta)
        np.testing.assert_array_equal(assist_delta(np.zeros(3), normal, "surface", 0., force, dt, 5.), np.zeros(3))
        tangential = np.array([0., .001, 0.])
        correction = assist_delta(tangential, normal, "surface", .001, force, dt, 5.)
        self.assertLess(correction[0], 0.)
        self.assertEqual(correction[1], tangential[1])
        np.testing.assert_allclose(assist_delta(delta + tangential, normal, "axis", .10, None, dt), delta)
        np.testing.assert_array_equal(assist_delta(delta + tangential, normal, "rotation", .10, None, dt), np.zeros(3))

    def test_jerk_limited_start_and_immediate_stop(self):
        ramp = JerkRamp()
        dt = 1. / 60
        previous_acc = 0.
        for _ in range(12):
            axes, roll = ramp.update((np.ones(3), 1.), dt)
            self.assertLessEqual(abs(ramp.acceleration[0] - previous_acc), ramp.jerk_limit * dt + 1e-9)
            self.assertLessEqual(ramp.acceleration[0], ramp.accel_limit)
            self.assertTrue(np.all(axes >= 0.))
            previous_acc = ramp.acceleration[0]
        self.assertIsNone(ramp.update(None, dt))
        np.testing.assert_allclose(ramp.rate, 0.)

    def test_predictive_guard_before_key_panel_contact(self):
        task = KeyTask(KeyFixture())
        start = solve_key_jog(self.arm, np.zeros(6), [.54, -.025, .62], np.eye(3))
        goal = solve_key_jog(self.arm, start, [.594, -.025, .62], np.eye(3))
        self.assertIsNotNone(goal)
        limited = predictive_goal(self.arm, start, goal, task)
        self.assertLess(np.linalg.norm(limited - start), np.linalg.norm(goal - start))
        self.assertTrue(np.all(clearances(self.arm, limited, task) <= clearances(self.arm, start, task) + 1e-6))
        self.assertTrue(np.all(self_penetration(self.arm, limited) <= self_penetration(self.arm, start) + 1e-6))
        self.assertAlmostEqual(segment_distance(np.array([0., 0., 0.]), np.array([1., 0., 0.]),
                                                np.array([.5, -1., 0.]), np.array([.5, 1., 0.])), 0.)

    def test_rigid_mass_and_dynamic_feedforward(self):
        dynamics = RigidDynamics(self.arm, self.current, self.actuator)
        mass, gravity = dynamics.matrices(self.q)
        np.testing.assert_allclose(mass, mass.T, atol=1e-12)
        self.assertGreater(np.linalg.eigvalsh(mass).min(), 0.)
        np.testing.assert_allclose(gravity, CurrentModel(self.arm, self.current).expected_torque(self.q, np.zeros(6), np.zeros(6)))
        acceleration = np.array([1., 0., 0., 0., 0., 0.])
        np.testing.assert_allclose(dynamics.torque(self.q, np.zeros(6), acceleration) - gravity, mass @ acceleration)

    def test_electrical_supply_and_thermal_derating(self):
        plant = ElectricalPlant(self.current, self.actuator)
        for _ in range(100):
            state = plant.step(np.full(6, 7.), np.zeros(6), .1)
        self.assertLess(state.bus_v, self.actuator.supply_v)
        self.assertGreater(state.motor_c.max(), self.actuator.ambient_c)
        self.assertGreater(state.driver_c.max(), self.actuator.ambient_c)
        plant.motor_c[:] = self.actuator.shutdown_c + 1.
        state = plant.step(np.full(6, 8.), np.zeros(6), .1)
        np.testing.assert_allclose(state.iq, 0.)
        np.testing.assert_allclose(state.capacity, 0.)
        # At zero motor velocity, a free-motion nominal motor model cancels its own baseline.
        current_model = CurrentModel(self.arm, self.current, self.actuator)
        sample = current_model.sample(1., self.q)
        np.testing.assert_allclose(sample.residual, 0.)

    def test_transmission_compliance_and_noise(self):
        gear = Transmission(self.actuator)
        motor = self.q.copy()
        gear.load = np.full(6, 5.)
        compliant = gear.output(motor, motor)
        self.assertTrue(np.all(compliant <= motor))
        self.assertTrue(np.any(compliant < motor))
        plant = ShoulderBacklash(self.arm, transmission=gear)
        before = plant.motor.copy()
        plant.update_transmission_load(np.full(6, 2.))
        np.testing.assert_allclose(plant.motor, before)
        a = MA600Feedback(noise_rad=.005, seed=1)
        b = MA600Feedback(noise_rad=.005, seed=1)
        np.testing.assert_allclose(a.sample(self.q), b.sample(self.q))
        self.assertFalse(np.array_equal(a.sample(self.q), a.sample(self.q)))

    def test_input_delay_prediction_and_watchdog(self):
        plain = JogTransport(.04, 0., 0.)
        predictive = JogTransport(.04, 0., .025)
        errors = [[], []]
        for tick in range(20):
            now = tick * .02
            command = (np.array([min(1., now * 2.), 0., 0.]), 0.)
            for transport, log in zip((plain, predictive), errors):
                result = transport.exchange(command, now)
                log.append(abs((result[0][0] if result else 0.) - command[0][0]))
        self.assertLess(sum(errors[1]), sum(errors[0]))
        predictive.dropout = 1.
        self.assertIsNone(predictive.exchange(None, .8))
        predictive.clear()
        self.assertIsNone(predictive.exchange((np.ones(3), 1.), .9))

    def test_key_transfer_with_compliance_and_measured_angles(self):
        task = KeyTask(KeyFixture())
        plant = ShoulderBacklash(self.arm, np.deg2rad(.55), feedback=MA600Feedback(),
                                 channel=MA600Channel(), fixture=task, transmission=Transmission(self.actuator))
        current = CurrentModel(self.arm, self.current, self.actuator)
        now = 0.

        def step(target, orientation, kind):
            nonlocal now
            for i in range(900):
                now += 1. / 60
                q = plant.refresh(now)
                _, point, frame, jacobian = self.arm.forward(q)
                if kind == "insert" and task.seated or kind == "turn" and task.turned:
                    return True
                delta = target - point
                turn = Rotation.from_matrix(orientation @ frame.T).as_rotvec()
                if kind not in ("insert", "turn") and np.linalg.norm(delta) < .0007 and np.linalg.norm(turn) < np.deg2rad(.35):
                    return True
                if kind == "insert":
                    delta[0] = max(.00035, delta[0])
                delta *= min(1., .0015 / max(1e-12, np.linalg.norm(delta)))
                turn *= min(1., np.deg2rad(1.) / max(1e-12, np.linalg.norm(turn)))
                if kind == "turn":
                    translation, roll = seated_roll_input(task, point, frame, np.zeros(3), float(turn[0]))
                    waypoint, desired = task.jog_goal(point, frame, translation, roll)
                else:
                    waypoint, desired = point + delta, Rotation.from_rotvec(turn).as_matrix() @ frame
                goal, _ = guarded_key_goal(self.arm, q, point, frame, jacobian, waypoint, desired, 1. / 60)
                if goal is None:
                    return False
                _, blocked = plant.move(goal, 1. / 60)
                task.update(*self.arm.forward(plant.actual)[1:3])
                current.reaction(plant.actual, goal, blocked, now=now)
                if i % 2 == 0:
                    sample = current.sample(now, plant.actual)
                    plant.update_transmission_load(sample.iq * current.config.kt * current.config.sign)
                    task.update(*self.arm.forward(plant.actual)[1:3])
                if blocked and kind != "turn":
                    return kind == "insert" and task.seated
            return False

        grip = task.grip_target()
        destination = task.fixture.lock(True)
        seat = destination + [task.fixture.depth - task.fixture.grip_offset - .00005, 0., 0.]
        self.assertTrue(step(grip, np.eye(3), "grasp"))
        task.toggle_grip(*self.arm.forward(plant.actual)[1:3])
        self.assertTrue(task.held)
        self.assertTrue(step(grip - [.055, 0., 0.], np.eye(3), "withdraw"))
        self.assertTrue(task.extracted)
        self.assertTrue(step(destination - [.11, 0., 0.], roll_frame(task.fixture.destination_clock), "align"))
        self.assertTrue(step(seat, roll_frame(task.fixture.destination_clock), "insert"))
        self.assertTrue(task.seated)
        self.assertTrue(step(seat, roll_frame(task.fixture.destination_clock + task.fixture.turn_angle), "turn"))
        self.assertTrue(task.turned)

    def test_benchmark_repeatable(self):
        from arm_sim_uncertainty import run_benchmark

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "report.json"
            with redirect_stdout(StringIO()):
                run_benchmark(self.arm, self.current, self.actuator, path, 1, 123)
                first = path.read_bytes()
                run_benchmark(self.arm, self.current, self.actuator, path, 1, 123)
            self.assertEqual(first, path.read_bytes())


if __name__ == "__main__":
    unittest.main()
