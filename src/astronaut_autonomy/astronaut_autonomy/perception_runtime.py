"""Small, ROS-independent runtime helpers for Jetson perception nodes."""

from __future__ import annotations

import math
import os
import resource
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class BufferedSample:
    """One synchronized sensor sample stored in a latest-value buffer."""

    sequence: int
    payload: object
    received_at_s: float


class LatestSampleBuffer:
    """Thread-safe one-element buffer that overwrites, rather than queues."""

    def __init__(self):
        self._condition = threading.Condition()
        self._sample = None
        self._sequence = 0
        self._received = 0
        self._overwritten = 0
        self._closed = False

    def put(self, payload, received_at_s: float | None = None) -> BufferedSample:
        timestamp = time.monotonic() if received_at_s is None else received_at_s
        if not math.isfinite(timestamp):
            raise ValueError("sample receive time must be finite")
        with self._condition:
            if self._closed:
                raise RuntimeError("latest-sample buffer is closed")
            if self._sample is not None:
                self._overwritten += 1
            self._sequence += 1
            self._received += 1
            self._sample = BufferedSample(
                sequence=self._sequence,
                payload=payload,
                received_at_s=float(timestamp),
            )
            self._condition.notify()
            return self._sample

    def take(self, timeout_s: float | None = None) -> BufferedSample | None:
        """Take the newest sample, waiting only when the buffer is empty."""
        with self._condition:
            if self._sample is None and not self._closed:
                self._condition.wait(timeout_s)
            sample = self._sample
            self._sample = None
            return sample

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()

    @property
    def closed(self) -> bool:
        with self._condition:
            return self._closed

    def counters(self) -> tuple[int, int]:
        with self._condition:
            return self._received, self._overwritten


def result_is_fresh(
    captured_at_s: float,
    now_s: float,
    maximum_age_s: float,
) -> bool:
    """Return whether an inference result is recent enough to publish."""
    if maximum_age_s < 0.0 or not math.isfinite(maximum_age_s):
        raise ValueError("maximum result age must be finite and nonnegative")
    if not math.isfinite(captured_at_s) or not math.isfinite(now_s):
        return False
    age = now_s - captured_at_s
    return 0.0 <= age <= maximum_age_s


class PerformanceWindow:
    """Thread-safe, bounded metrics used for optional periodic logging."""

    def __init__(self, maximum_latency_samples: int = 256):
        if maximum_latency_samples < 1:
            raise ValueError("maximum_latency_samples must be positive")
        self._lock = threading.Lock()
        self._started_s = time.monotonic()
        self._last_snapshot_s = self._started_s
        self._last_cpu_s = time.process_time()
        self._camera_frames = 0
        self._depth_frames = 0
        self._inferences = 0
        self._last_camera_frames = 0
        self._last_depth_frames = 0
        self._last_inferences = 0
        self._inference_ms = deque(maxlen=maximum_latency_samples)
        self._command_ms = deque(maxlen=maximum_latency_samples)
        self._message_age_ms = deque(maxlen=maximum_latency_samples)

    def record_camera(self) -> None:
        with self._lock:
            self._camera_frames += 1

    def record_depth(self) -> None:
        with self._lock:
            self._depth_frames += 1

    def record_inference(
        self,
        inference_s: float,
        command_latency_s: float,
        message_age_s: float,
    ) -> None:
        with self._lock:
            self._inferences += 1
            self._append_finite(self._inference_ms, inference_s * 1000.0)
            self._append_finite(self._command_ms, command_latency_s * 1000.0)
            self._append_finite(self._message_age_ms, message_age_s * 1000.0)

    def snapshot(self, overwritten_frames: int) -> dict[str, float | int]:
        now_s = time.monotonic()
        cpu_s = time.process_time()
        with self._lock:
            elapsed = max(now_s - self._last_snapshot_s, 1e-9)
            camera_delta = self._camera_frames - self._last_camera_frames
            depth_delta = self._depth_frames - self._last_depth_frames
            inference_delta = self._inferences - self._last_inferences
            result = {
                "camera_fps": camera_delta / elapsed,
                "depth_fps": depth_delta / elapsed,
                "inference_fps": inference_delta / elapsed,
                "inference_ms": self._mean(self._inference_ms),
                "command_latency_ms": self._mean(self._command_ms),
                "message_age_ms": self._mean(self._message_age_ms),
                "overwritten_frames": int(overwritten_frames),
                "cpu_percent_one_core": max(
                    0.0, (cpu_s - self._last_cpu_s) / elapsed * 100.0
                ),
                "rss_mib": self._rss_mib(),
            }
            self._last_snapshot_s = now_s
            self._last_cpu_s = cpu_s
            self._last_camera_frames = self._camera_frames
            self._last_depth_frames = self._depth_frames
            self._last_inferences = self._inferences
            return result

    @staticmethod
    def _append_finite(values, value: float) -> None:
        if math.isfinite(value) and value >= 0.0:
            values.append(float(value))

    @staticmethod
    def _mean(values) -> float:
        return sum(values) / len(values) if values else math.nan

    @staticmethod
    def _rss_mib() -> float:
        usage = float(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        # Linux reports KiB; macOS reports bytes.
        divisor = 1024.0 * 1024.0 if sys.platform == "darwin" else 1024.0
        return usage / divisor


def model_path_kind(path: str) -> str:
    """Classify model paths supported by the Ultralytics loader."""
    suffix = os.path.splitext(str(path).strip())[1].lower()
    if suffix == ".engine":
        return "tensorrt"
    if suffix in (".pt", ".onnx"):
        return "pytorch" if suffix == ".pt" else "onnx"
    return "unknown"


def require_model_file(path: str | os.PathLike) -> Path:
    """Resolve a configured model path or fail with an actionable error."""
    resolved = Path(path).expanduser()
    if not resolved.is_file():
        raise FileNotFoundError(f"model file not found: {resolved}")
    return resolved
