import math
from types import SimpleNamespace as N
import unittest

from gripper_load import CurrentScale, JawLoadFeedback, normal_pressure


def v(x,y,z):
    return N(x=x,y=y,z=z)


def packet(side="left", force=5., ns=1, *, flank=1, normals=None):
    ours = "terra_rover::arm_0610_" + side + "::arm_0610_" + side + "_pad"
    other = "fixture::block::collision"
    pair = N(body_1_wrench=N(force=v(force,12.,0.)),
             body_2_wrench=N(force=v(-force,-12.,0.)))
    normal = v(1.,0.,0.) if normals is None else normals
    contact = N(collision1=N(name=ours if flank==1 else other),
                collision2=N(name=other if flank==1 else ours),
                normals=[normal], wrenches=[pair])
    return N(header=N(stamp=N(sec=1, nanosec=ns)), contacts=[contact])


class JawLoadTest(unittest.TestCase):
    def test_projects_normal_only_and_counts_body_once(self):
        self.assertEqual(normal_pressure("left", packet(force=5.).contacts),5.)
        self.assertEqual(normal_pressure("left", packet(force=5.,flank=2).contacts),5.)
        self.assertEqual(normal_pressure("right",packet(force=5.).contacts),0.)

    def test_rumble_responds_to_one_or_two_pads_and_saturates(self):
        load = JawLoadFeedback()
        self.assertFalse(load.sample(5.).has_contact)
        load.update("left",packet(force=10.),5.)
        one = load.sample(5.)
        self.assertAlmostEqual(one.load_current_a,1.27)
        self.assertAlmostEqual(one.rumble,1.27/3.)
        self.assertFalse(one.calibrated)
        load.update("right",packet("right",force=10.),5.005)
        both = load.sample(5.01)
        self.assertEqual(both.total_n,20.)
        self.assertAlmostEqual(both.load_current_a,2.54)
        self.assertGreater(both.rumble,one.rumble)
        load.update("right",packet("right",force=100.,ns=2),5.06)
        self.assertEqual(load.sample(5.07).rumble,1.)
        self.assertEqual(load.sample(5.07).load_current_a,4.)

    def test_duplicate_older_and_throttled_samples_do_not_refresh(self):
        load = JawLoadFeedback()
        load.update("left",packet(ns=10),2.)
        load.update("left",packet(ns=11),2.005)  # parse limiter
        load.update("left",packet(ns=10),2.08)   # duplicate sim time
        load.update("left",packet(ns=9),2.09)    # rewind/stale packet
        self.assertTrue(load.sample(2.095).has_contact)
        self.assertFalse(load.sample(2.11).has_contact)
        self.assertEqual(load.sample(2.11).load_current_a,0.)

    def test_bad_and_empty_packets_clear_output_and_reset_recovers(self):
        load = JawLoadFeedback()
        load.update("left",packet(ns=8),3.)
        malformed=packet(ns=9); malformed.contacts[0].wrenches.clear()
        load.update("left",malformed,3.03)
        self.assertFalse(load.sample(3.03).has_contact)
        load.update("left",packet(ns=10),3.06)
        self.assertFalse(load.sample(3.055).has_contact)
        empty=packet(ns=11); empty.contacts.clear()
        load.update("left",empty,3.061)
        self.assertFalse(load.sample(3.061).has_contact)
        load.reset()
        load.update("left",packet(ns=1),4.)
        self.assertTrue(load.sample(4.01).has_contact)

    def test_rejects_bad_scales_and_invalid_vector(self):
        for k in (0.,math.nan,float("inf"),1.1):
            with self.assertRaises(ValueError): CurrentScale(efficiency=k)
        with self.assertRaises(ValueError):
            normal_pressure("left", packet(force=math.nan).contacts)


if __name__ == "__main__":
    unittest.main()
