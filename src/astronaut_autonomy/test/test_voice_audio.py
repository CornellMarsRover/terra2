import math
import struct

import pytest

from astronaut_autonomy.voice_audio import (
    audio_is_stale,
    process_pcm16,
    resolve_input_device,
    select_capture_sample_rate,
)


class FakeSoundDevice:
    default = type("Default", (), {"device": (2, 9)})()

    @staticmethod
    def query_devices():
        return [
            {"name": "speaker", "max_input_channels": 0, "default_samplerate": 48000},
            {"name": "FIFINE K031B", "max_input_channels": 1, "default_samplerate": 48000},
            {"name": "Built-in Mic", "max_input_channels": 2, "default_samplerate": 44100},
        ]

    @staticmethod
    def check_input_settings(**settings):
        if settings["samplerate"] not in (16000, 44100, 48000):
            raise ValueError("unsupported")


def test_device_name_substring_selects_fifine_and_native_rate():
    selected = resolve_input_device(FakeSoundDevice, "fifine")
    assert selected.index == 1
    assert selected.name == "FIFINE K031B"
    assert selected.sample_rate == 48000


def test_default_input_is_selected_not_default_output():
    selected = resolve_input_device(FakeSoundDevice, "")
    assert selected.index == 2


def test_capture_prefers_16khz_to_reduce_voice_overhead():
    selected = resolve_input_device(FakeSoundDevice, "FIFINE")
    assert select_capture_sample_rate(FakeSoundDevice, selected) == 16000


def test_capture_falls_back_to_usb_native_rate():
    class NativeOnly(FakeSoundDevice):
        @staticmethod
        def check_input_settings(**settings):
            if settings["samplerate"] != 48000:
                raise ValueError("16 kHz unavailable")

    selected = resolve_input_device(NativeOnly, "FIFINE")
    assert select_capture_sample_rate(NativeOnly, selected) == 48000


def test_ambiguous_device_name_is_rejected():
    class Ambiguous(FakeSoundDevice):
        @staticmethod
        def query_devices():
            return [
                {"name": "FIFINE A", "max_input_channels": 1, "default_samplerate": 48000},
                {"name": "FIFINE B", "max_input_channels": 1, "default_samplerate": 48000},
            ]

    with pytest.raises(ValueError, match="ambiguous"):
        resolve_input_device(Ambiguous, "FIFINE")


def test_pcm_gain_reports_level_and_clipping():
    chunk = struct.pack("<hhhh", 1000, -1000, 20000, -20000)
    output, level_dbfs, clipped = process_pcm16(chunk, 2.0)
    values = struct.unpack("<hhhh", output)
    assert math.isfinite(level_dbfs)
    assert clipped
    assert values[-2:] == (32767, -32768)


def test_silence_and_stale_audio_are_safe():
    output, level_dbfs, clipped = process_pcm16(b"\0" * 16, 1.0)
    assert output == b"\0" * 16
    assert level_dbfs == -math.inf
    assert not clipped
    assert not audio_is_stale(10.0, 10.49, 0.50)
    assert audio_is_stale(10.0, 10.51, 0.50)
    assert audio_is_stale(math.nan, 10.0, 0.50)
