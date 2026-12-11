"""Simulation command-gate regressions adapted from the C++ command mux tests."""

import unittest

from arm_sim_jog_input import JogInput, TIMEOUT_NS


class JogInputTests(unittest.TestCase):
    def test_half_open_window(self):
        gate = JogInput()
        gate.receive([2., 0., 0., 0.], TIMEOUT_NS - 1, 10.)
        self.assertEqual(gate.read(10.), (1., 0., 0., 0.))
        self.assertIsNotNone(gate.read(10.249))
        self.assertIsNone(gate.read(10.25))
        self.assertIsNone(gate.read(9.9))

    def test_invalid_input_clears_old_motion(self):
        for age, value in [(-1, 1.), (TIMEOUT_NS, 1.), (0, float("nan")),
                           (0, float("inf")), (0, 0.)]:
            with self.subTest(age=age, value=value):
                gate = JogInput()
                gate.receive([1., 0., 0., 0.], 0, 10.)
                gate.receive([value, 0., 0., 0.], age, 10.1)
                self.assertIsNone(gate.read(10.2))

    def test_new_valid_command_recovers(self):
        gate = JogInput()
        gate.receive([1., 0., 0., 0.], TIMEOUT_NS, 10.)
        gate.receive([-1., 0., 0., 0.], 0, 10.1)
        self.assertEqual(gate.read(10.2), (-1., 0., 0., 0.))


if __name__ == "__main__":
    unittest.main()
