import sys
import types
import unittest

import numpy as np

# The node imports YOLO at module load, but this test never uses it. Stub it
# when ultralytics is not installed (e.g. the lightweight CI/Docker image).
try:
    import ultralytics  # noqa: F401
except ImportError:
    stub = types.ModuleType("ultralytics")
    stub.YOLO = object
    sys.modules["ultralytics"] = stub

from astronaut_autonomy.human_gesture_detection import (  # noqa: E402
    HumanGestureDetectionNode,
)


class FakeTensor:
    def __init__(self, array):
        self.array = array

    def detach(self):
        return self

    def cpu(self):
        return self

    def numpy(self):
        return self.array


class FakeKeypoints:
    def __init__(self, poses):
        self.data = FakeTensor(np.array(poses, dtype=np.float32))


class FakeResult:
    def __init__(self, poses):
        self.keypoints = FakeKeypoints(poses)


def torso_pose():
    pose = [[0.0, 0.0, 0.0] for _ in range(17)]
    pose[5] = [40.0, 40.0, 0.9]
    pose[6] = [60.0, 40.0, 0.9]
    pose[11] = [43.0, 80.0, 0.9]
    pose[12] = [57.0, 80.0, 0.9]
    return pose


def make_node(require_purple):
    # Skip __init__ so no ROS or YOLO model is needed for this logic test.
    node = object.__new__(HumanGestureDetectionNode)
    node.keypoint_threshold = 0.35
    node.require_purple = require_purple
    node.purple_min_fraction = 0.4
    return node


def solid_frame(bgr):
    frame = np.zeros((100, 100, 3), dtype=np.uint8)
    frame[:] = bgr
    return frame


class PurpleFilterTest(unittest.TestCase):
    def test_purple_person_is_kept_when_required(self):
        node = make_node(require_purple=True)
        _, pose = node._best_pose_and_gesture(
            [FakeResult([torso_pose()])], solid_frame((128, 0, 128))
        )
        self.assertIsNotNone(pose)

    def test_non_purple_person_is_ignored_when_required(self):
        node = make_node(require_purple=True)
        _, pose = node._best_pose_and_gesture(
            [FakeResult([torso_pose()])], solid_frame((0, 0, 255))
        )
        self.assertIsNone(pose)

    def test_non_purple_person_is_kept_when_not_required(self):
        node = make_node(require_purple=False)
        _, pose = node._best_pose_and_gesture(
            [FakeResult([torso_pose()])], solid_frame((0, 0, 255))
        )
        self.assertIsNotNone(pose)


if __name__ == "__main__":
    unittest.main()
