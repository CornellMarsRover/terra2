import tempfile
import unittest
from pathlib import Path

from astronaut_autonomy.perception_runtime import (
    LatestSampleBuffer,
    model_path_kind,
    require_model_file,
    result_is_fresh,
)


class PerceptionRuntimeTests(unittest.TestCase):
    def test_latest_frame_overwrites_backlog(self):
        buffer = LatestSampleBuffer()
        buffer.put("old", received_at_s=1.0)
        buffer.put("middle", received_at_s=2.0)
        buffer.put("newest", received_at_s=3.0)

        sample = buffer.take(timeout_s=0.0)

        self.assertEqual(sample.payload, "newest")
        self.assertEqual(sample.received_at_s, 3.0)
        self.assertEqual(buffer.counters(), (3, 2))
        self.assertIsNone(buffer.take(timeout_s=0.0))

    def test_stale_inference_result_is_rejected(self):
        self.assertTrue(result_is_fresh(10.0, 10.5, 0.75))
        self.assertFalse(result_is_fresh(10.0, 10.8, 0.75))
        self.assertFalse(result_is_fresh(10.0, 9.9, 0.75))

    def test_missing_model_fails_before_inference(self):
        with tempfile.TemporaryDirectory() as directory:
            missing = Path(directory) / "missing-pose.pt"
            with self.assertRaisesRegex(FileNotFoundError, "model file not found"):
                require_model_file(missing)

    def test_pytorch_and_tensorrt_paths_are_configurable(self):
        self.assertEqual(model_path_kind("yolo26n-pose.pt"), "pytorch")
        self.assertEqual(model_path_kind("yolo26n-pose.engine"), "tensorrt")


if __name__ == "__main__":
    unittest.main()
