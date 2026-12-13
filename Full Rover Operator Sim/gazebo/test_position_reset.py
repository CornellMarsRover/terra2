from pathlib import Path
from unittest import TestCase
from unittest.mock import Mock, patch
import sys

from position_reset import reset_pose

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"operator-station"/"ros_sim"))
from gateway import Gateway


class ResetTests(TestCase):
    def test_reset_targets_configured_spawn(self):
        resting = {"backend":"gazebo","twist":[0.,0.,0.]}
        next_pose = {**resting,"x":1.,"y":2.,"heading":.3}
        read = Mock(side_effect=[resting,next_pose])
        with patch("position_reset.subprocess.run", return_value=Mock(stdout="data: true\n")) as call:
            reset_pose((1.,2.,.03,.3),read)
        args = call.call_args.args[0]
        self.assertIn("/world/empty/set_pose",args)
        self.assertIn('name: "terra_rover" position: {x: 1.0 y: 2.0 z: 0.03}',args[-1])

    def test_reset_drops_old_motion_and_releases_input_after_failure(self):
        gateway = Gateway({})
        packet = dict(client="chrome-test-001",seq=1,mode="drive",motion={"x":.5},events=[])
        self.assertTrue(gateway.accept(packet,now=2))
        def fails_while_locked():
            self.assertEqual(gateway.take(now=2.01)[0],"stop")
            self.assertFalse(gateway.accept({**packet,"seq":2},now=2.01))
            raise RuntimeError("test")
        with self.assertRaises(RuntimeError):
            gateway.reset_position(fails_while_locked)
        self.assertEqual(gateway.take(now=2.02)[0],"stop")
        self.assertTrue(gateway.accept({**packet,"seq":3},now=2.03))