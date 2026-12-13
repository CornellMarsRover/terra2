import unittest

from drive_ramp import ramp_wheels


class DriveRampTests(unittest.TestCase):
    def test_limits_launch_and_preserves_relative_wheel_speeds(self):
        self.assertEqual(ramp_wheels([0,0],[.8,-.4],.02,True),[.017,-.0085])
        prev=[0.] * 4
        demand=[-.46] * 4
        for _ in range(32):
            prev=ramp_wheels(prev,demand,.025,True)
        self.assertEqual(prev,demand)

    def test_reversal_does_not_jump_and_stop_does_not_coast(self):
        limited=ramp_wheels([.4,-.4],[-.4,.4],.04,True)
        self.assertGreater(limited[0],.36)
        self.assertLess(limited[1],-.36)
        self.assertEqual(ramp_wheels(limited,[1,1],.025,False),[0.,0.])
        self.assertEqual(ramp_wheels(limited,[1,1],.25,True),[0.,0.])