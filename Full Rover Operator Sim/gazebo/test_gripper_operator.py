"""Keep new operator-only joints bounded and reject malformed commands."""
import math
import unittest

from gripper_operator import tool_target


class ToolTargetTests(unittest.TestCase):
    def test_head_and_grip_ranges(self):
        self.assertEqual(tool_target({"kind": "head", "value": -20.0}), ("head", -math.pi / 2))
        self.assertEqual(tool_target({"kind": "head", "value": 10.0}), ("head", 0.))
        self.assertEqual(tool_target({"kind": "grip", "value": 0.4}), ("grip", .4))
        self.assertEqual(tool_target({"kind": "grip", "value": 4.0}), ("grip", 1.))

    def test_invalid_commands(self):
        for event in (None, [], {"kind": "head", "value": True}, {"kind": "grip", "value": "0"},
                      {"kind": "grip", "value": math.nan}, {"kind": "grip", "value": 10**400},
                      {"kind": "fk", "value": 0}):
            self.assertIsNone(tool_target(event))
