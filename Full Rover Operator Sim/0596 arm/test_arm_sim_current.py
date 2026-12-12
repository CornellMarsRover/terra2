"""Verify current feedback without CAN hardware or a physical controller."""
import asyncio
from types import SimpleNamespace
import unittest

import numpy as np

from arm_sim_backlash import ShoulderBacklash
from arm_sim_current import BASE_REDUCTION, MOTORS, CurrentConfig, CurrentHaptics, CurrentModel, MotorCurrents, query_moteus_currents
from arm_sim_key import KeyFixture, KeyTask, roll_frame, solve_key_jog
from arm_sim_model import Arm0596


class CurrentFeedbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm = Arm0596()

    def test_base_motor_uses_reduction_and_config_override(self):
        self.assertEqual(MOTORS[0], "EC-42 (100:1)")
        self.assertEqual(BASE_REDUCTION, 100.)
        self.assertAlmostEqual(CurrentConfig.load().kt[0], 4.)

    def test_gravity_and_motion_do_not_trigger_haptics(self):
        model = CurrentModel(self.arm)
        feedback = CurrentHaptics(model.config)
        q = np.zeros(6)
        first = model.sample(1., q)
        self.assertGreater(np.max(abs(first.iq)), .1)
        for i in range(10):
            sample = model.sample(1.02 + i * .02, q + i * .01)
            np.testing.assert_allclose(sample.residual, 0.)
            self.assertEqual(feedback.update(sample, sample.stamp), (0., 0.))

    def test_blocked_key_insertion_and_release(self):
        fixture = KeyFixture()
        task = KeyTask(fixture)
        plant = ShoulderBacklash(self.arm, fixture=task)

        def move(position, attitude):
            goal = solve_key_jog(self.arm, plant.estimate, position, attitude)
            self.assertIsNotNone(goal)
            estimate, blocked = plant.move(goal)
            task.update(*self.arm.forward(plant.actual)[1:3])
            return goal, blocked

        grip = task.grip_target()
        self.assertFalse(move(grip, np.eye(3))[1])
        task.toggle_grip(*self.arm.forward(plant.actual)[1:3])
        source_stage = grip - [.070, 0., 0.]
        self.assertFalse(move(source_stage, np.eye(3))[1])
        self.assertTrue(task.extracted)
        clock = roll_frame(fixture.destination_clock + .40)
        staging = fixture.lock(True) - [.09, 0., 0.]
        self.assertFalse(move(staging, clock)[1])
        target = fixture.lock(True) - [.05, 0., 0.]
        goal, blocked = move(target, clock)
        self.assertTrue(blocked)
        model = CurrentModel(self.arm)
        feedback = CurrentHaptics(model.config)
        model.reaction(plant.actual, goal, True, now=1.)
        for i in range(4):
            stamp = 1.01 + .03 * i
            sample = model.sample(stamp, plant.actual)
            level = feedback.update(sample, stamp)
        self.assertGreater(max(level), .25)
        for i in range(20):
            stamp = 1.2 + .03 * i
            sample = model.sample(stamp, plant.actual)
            level = feedback.update(sample, stamp)
        self.assertEqual(level, (0., 0.))

    def test_channels_and_stale_data(self):
        feedback = CurrentHaptics(CurrentConfig.load())
        zero = np.zeros(6)
        for joint, channel in ((1, 0), (5, 1)):
            current = zero.copy()
            current[joint] = -2.
            sample = MotorCurrents(1., current, zero, zero)
            level = feedback.update(sample, 1.)
            self.assertGreater(level[channel], 0.)
            self.assertEqual(level[1 - channel], 0.)
            self.assertEqual(feedback.update(sample, 1.2), (0., 0.))
        sample = MotorCurrents(2., np.full(6, 2.), zero, zero)
        self.assertGreater(max(feedback.update(sample, 2.)), 0.)
        self.assertEqual(feedback.update(sample, 2., enabled=False), (0., 0.))
        bad = MotorCurrents(3., np.full(6, np.nan), zero, zero)
        self.assertEqual(feedback.update(bad, 3.), (0., 0.))

    def test_button_spring_and_key_turn_load(self):
        q = solve_key_jog(self.arm, np.zeros(6), [.48, .1, .6], np.eye(3))
        model = CurrentModel(self.arm)
        light = model.sample(1., q, .002)
        strong = model.sample(1.03, q, .009)
        self.assertGreater(np.linalg.norm(strong.residual), np.linalg.norm(light.residual))
        turn = model.sample(1.06, q, key_turn=1.)
        self.assertGreater(abs(turn.residual[5]), .2)

    def test_gamepad_rumble_expires_and_stops_on_focus_loss(self):
        from arm_sim_gamepad import Gamepad

        class Device:
            calls = []
            def attached(self):
                return True

            def rumble(self, low, high, duration):
                self.calls.append((low, high, duration))
                return True

            def stop_rumble(self):
                self.calls.append("stop")

        pad = Gamepad.__new__(Gamepad)
        pad.device, pad.armed = Device(), True
        pad.rumble_active, pad.rumble_supported = False, None
        pad.rumble(.3, .5)
        self.assertEqual(pad.device.calls[-1], (.3, .5, 100))
        pad.rumble(.3, .5, focused=False)
        self.assertEqual(pad.device.calls[-1], "stop")
        pad.armed = False
        pad.rumble(1., 1.)
        self.assertEqual(len(pad.device.calls), 2)

    def test_moteus_read_only_batch(self):
        register = SimpleNamespace(Q_CURRENT=4, D_CURRENT=5, FAULT=15)
        sdk = SimpleNamespace(Register=register, F32=3, INT8=0)

        class Controller:
            def __init__(self, identifier):
                self.id = identifier

            def make_custom_query(self, fields):
                self.fields = fields
                return self.id

        class Transport:
            async def cycle(self, commands):
                self.commands = commands
                return self.results

        controllers = [Controller(i) for i in range(9, 15)]
        transport = Transport()
        transport.results = [SimpleNamespace(id=i, values={4: i - 12., 5: .25, 15: 0})
                             for i in reversed(range(9, 15))]
        result = asyncio.run(query_moteus_currents(controllers, transport, sdk))
        np.testing.assert_allclose(result[0], [-3, -2, -1, 0, 1, 2])
        np.testing.assert_allclose(result[1], .25)
        self.assertEqual(transport.commands, list(range(9, 15)))
        self.assertEqual(controllers[0].fields, {4: 3, 5: 3, 15: 0})
        transport.results[0].values[15] = 1
        self.assertIsNone(asyncio.run(query_moteus_currents(controllers, transport, sdk)))
        transport.results.pop()
        self.assertIsNone(asyncio.run(query_moteus_currents(controllers, transport, sdk)))


if __name__ == "__main__":
    unittest.main()
