"""Low-overhead, ROS-independent helpers for live PCM16 voice capture."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class InputDevice:
    index: int
    name: str
    sample_rate: int


def resolve_input_device(sounddevice, requested: str = "") -> InputDevice:
    """Resolve an input by index or an unambiguous name substring."""
    devices = sounddevice.query_devices()
    value = str(requested or "").strip()
    if value.isdigit():
        indices = [int(value)]
    elif value:
        needle = value.casefold()
        matches = [
            index
            for index, device in enumerate(devices)
            if int(device.get("max_input_channels", 0)) > 0
            and needle in str(device.get("name", "")).casefold()
        ]
        exact = [
            index
            for index in matches
            if str(devices[index].get("name", "")).casefold() == needle
        ]
        indices = exact or matches
        if len(indices) > 1:
            names = ", ".join(
                f"{index}:{devices[index].get('name', 'unknown')}"
                for index in indices
            )
            raise ValueError(
                f"audio device {requested!r} is ambiguous; matches {names}"
            )
    else:
        default = sounddevice.default.device
        index = default[0] if isinstance(default, (list, tuple)) else default
        indices = [int(index)]

    if not indices:
        raise ValueError(f"no input audio device contains {requested!r}")
    index = indices[0]
    if index < 0 or index >= len(devices):
        raise ValueError(f"audio input index {index} is out of range")
    device = devices[index]
    if int(device.get("max_input_channels", 0)) < 1:
        raise ValueError(f"audio device {index} has no input channels")
    sample_rate = int(round(float(device.get("default_samplerate", 0.0))))
    if sample_rate <= 0:
        raise ValueError(f"audio device {index} reports an invalid sample rate")
    return InputDevice(index, str(device.get("name", "unknown")), sample_rate)


def select_capture_sample_rate(
    sounddevice,
    device: InputDevice,
    requested_rate: int = 0,
) -> int:
    """Prefer low-cost 16 kHz capture, falling back to USB native rate."""
    if requested_rate < 0:
        raise ValueError("requested sample rate must be nonnegative")
    candidates = [requested_rate] if requested_rate else [16000, device.sample_rate]
    error = None
    for sample_rate in dict.fromkeys(candidates):
        try:
            sounddevice.check_input_settings(
                device=device.index,
                channels=1,
                dtype="int16",
                samplerate=sample_rate,
            )
            return int(sample_rate)
        except Exception as exc:
            error = exc
    raise ValueError(
        f"audio device {device.index} supports neither requested nor native "
        f"mono PCM16 capture: {error}"
    )


def process_pcm16(chunk: bytes, gain: float = 1.0) -> tuple[bytes, float, bool]:
    """Apply gain and return ``(PCM16, input dBFS, clipped)``."""
    if not math.isfinite(gain) or gain <= 0.0:
        raise ValueError("audio gain must be a finite positive value")
    usable = len(chunk) - len(chunk) % 2
    if usable == 0:
        return b"", -math.inf, False
    samples = np.frombuffer(chunk[:usable], dtype="<i2").astype(np.float32)
    rms = float(np.sqrt(np.mean(np.square(samples, dtype=np.float32))))
    level_dbfs = -math.inf if rms <= 0.0 else 20.0 * math.log10(rms / 32768.0)
    if gain == 1.0:
        return chunk[:usable], level_dbfs, False
    amplified = samples * gain
    clipped = bool(np.any(amplified > 32767.0) or np.any(amplified < -32768.0))
    output = np.clip(amplified, -32768.0, 32767.0).astype("<i2")
    return output.tobytes(), level_dbfs, clipped


def audio_is_stale(captured_s: float, now_s: float, maximum_age_s: float) -> bool:
    if not all(math.isfinite(value) for value in (captured_s, now_s, maximum_age_s)):
        return True
    return maximum_age_s < 0.0 or now_s - captured_s > maximum_age_s
