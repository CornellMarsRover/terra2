#!/usr/bin/env python3
"""ROS 2 offline voice-command source using a modular Vosk engine."""

from __future__ import annotations

import queue
import time

import rclpy
from cmr_msgs.msg import AstronautVoiceCommand
from rclpy.node import Node
from std_msgs.msg import String

from astronaut_autonomy.voice_core import (
    VoiceCommandGate,
    VoiceRecognitionError,
    VoskOfflineEngine,
    command_phrases_for_wake_word,
)
from astronaut_autonomy.voice_audio import (
    audio_is_stale,
    process_pcm16,
    resolve_input_device,
    select_capture_sample_rate,
)


class VoiceCommandNode(Node):
    def __init__(self, engine_factory=VoskOfflineEngine):
        super().__init__("astronaut_voice_command")
        self._declare_parameters()
        self.minimum_confidence = float(
            self.get_parameter("minimum_confidence").value
        )
        self.ambiguity_margin = float(
            self.get_parameter("ambiguity_margin").value
        )
        if not 0.0 <= self.minimum_confidence <= 1.0:
            raise ValueError("minimum_confidence must be in [0, 1]")
        if not 0.0 <= self.ambiguity_margin <= 1.0:
            raise ValueError("ambiguity_margin must be in [0, 1]")
        self.input_mode = str(self.get_parameter("input_mode").value).lower()
        self.requested_sample_rate = int(self.get_parameter("sample_rate").value)
        if self.requested_sample_rate < 0:
            raise ValueError("sample_rate must be zero (auto) or positive")
        self.sample_rate = self.requested_sample_rate
        self.input_gain = float(self.get_parameter("input_gain").value)
        self.maximum_audio_age_s = float(
            self.get_parameter("maximum_audio_age_s").value
        )
        self.reconnect_interval_s = float(
            self.get_parameter("reconnect_interval_s").value
        )
        self.level_status_interval_s = float(
            self.get_parameter("level_status_interval_s").value
        )
        for name, value in (
            ("input_gain", self.input_gain),
            ("maximum_audio_age_s", self.maximum_audio_age_s),
            ("reconnect_interval_s", self.reconnect_interval_s),
            ("level_status_interval_s", self.level_status_interval_s),
        ):
            if not value > 0.0:
                raise ValueError(f"{name} must be positive")
        self.gate = VoiceCommandGate(
            float(self.get_parameter("duplicate_cooldown_s").value)
        )
        command_phrases = command_phrases_for_wake_word(
            str(self.get_parameter("wake_phrase").value),
            bool(self.get_parameter("require_wake_phrase").value),
        )
        self.engine = engine_factory(
            str(self.get_parameter("model_path").value),
            command_phrases=command_phrases,
        )
        self.publisher = self.create_publisher(
            AstronautVoiceCommand,
            "/autonomy/astronaut/voice_command",
            10,
        )
        self.status_publisher = self.create_publisher(
            String,
            "/autonomy/astronaut/voice_status",
            10,
        )
        queue_capacity = int(self.get_parameter("audio_queue_capacity").value)
        if queue_capacity < 2:
            raise ValueError("audio_queue_capacity must be at least 2")
        self.audio_queue = queue.Queue(maxsize=queue_capacity)
        self.audio_chunks_dropped = 0
        self.stale_audio_chunks_dropped = 0
        self.audio_clipped_chunks = 0
        self.voice_commands_published = 0
        self.voice_latency_total_s = 0.0
        self.voice_metrics_started_s = time.monotonic()
        self.enable_performance_logging = bool(
            self.get_parameter("enable_performance_logging").value
        )
        self.pending_wav_results = []
        self.stream = None
        self.sounddevice = None
        self.audio_device = None
        self.microphone_inactive_reported = False
        self.last_reconnect_attempt_s = -float("inf")
        self.last_level_status_s = -float("inf")
        self.audio_level_dbfs = -float("inf")

        if self.input_mode == "wav":
            wav_file = str(self.get_parameter("wav_file").value)
            if not wav_file:
                raise VoiceRecognitionError("wav_file is required in WAV mode")
            self.pending_wav_results = list(
                self.engine.recognize_wav(
                    wav_file,
                    minimum_confidence=self.minimum_confidence,
                    ambiguity_margin=self.ambiguity_margin,
                )
            )
            self.timer = self.create_timer(
                float(self.get_parameter("wav_publish_interval_s").value),
                self._publish_next_wav_result,
            )
            self._status(
                f"WAV_READY:{len(self.pending_wav_results)}_COMMANDS"
            )
        elif self.input_mode == "microphone":
            try:
                self._start_microphone()
            except Exception as exc:
                self.get_logger().warning(
                    f"Microphone unavailable at startup; will retry: {exc!r}"
                )
                self._status("MICROPHONE_RECONNECTING")
            self.timer = self.create_timer(0.05, self._process_microphone)
        else:
            raise ValueError("input_mode must be 'microphone' or 'wav'")
        if self.enable_performance_logging:
            metrics_interval_s = float(
                self.get_parameter("metrics_interval_s").value
            )
            if metrics_interval_s <= 0.0:
                raise ValueError("metrics_interval_s must be positive")
            self.metrics_timer = self.create_timer(
                metrics_interval_s, self._log_performance
            )

    def _declare_parameters(self):
        defaults = {
            "model_path": "",
            "input_mode": "microphone",
            "wav_file": "",
            "audio_device": "",
            # Zero prefers low-overhead 16 kHz and falls back to USB native.
            "sample_rate": 0,
            "audio_block_duration_ms": 50.0,
            "input_gain": 1.75,
            "maximum_audio_age_s": 0.50,
            "audio_queue_capacity": 24,
            "reconnect_interval_s": 2.0,
            "level_status_interval_s": 2.0,
            "wake_phrase": "",
            "require_wake_phrase": False,
            "minimum_confidence": 0.70,
            "ambiguity_margin": 0.12,
            "duplicate_cooldown_s": 1.50,
            "wav_publish_interval_s": 1.0,
            "enable_performance_logging": False,
            "metrics_interval_s": 10.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _start_microphone(self):
        try:
            import sounddevice as sd
        except ImportError as exc:
            raise VoiceRecognitionError(
                "sounddevice is not installed; run ./run voice-setup"
            ) from exc
        device_value = str(self.get_parameter("audio_device").value)
        selected = resolve_input_device(sd, device_value)
        sample_rate = select_capture_sample_rate(
            sd,
            selected,
            self.requested_sample_rate,
        )
        block_duration_ms = float(
            self.get_parameter("audio_block_duration_ms").value
        )
        if not 20.0 <= block_duration_ms <= 250.0:
            raise ValueError("audio_block_duration_ms must be in [20, 250]")
        blocksize = max(1, int(round(sample_rate * block_duration_ms / 1000.0)))
        stream = sd.RawInputStream(
            samplerate=sample_rate,
            blocksize=blocksize,
            device=selected.index,
            dtype="int16",
            channels=1,
            callback=self._audio_callback,
        )
        # Assign only after every setup operation succeeds so reconnects cannot
        # leave a half-open stream visible to the processing timer.
        self.sample_rate = sample_rate
        try:
            stream.start()
        except Exception:
            stream.close()
            raise
        self.sounddevice = sd
        self.audio_device = selected
        self.stream = stream
        self.engine.reset_stream(self.sample_rate)
        self._status(
            f"LISTENING:{selected.index}:{selected.name}:{self.sample_rate}HZ"
        )

    def _audio_callback(self, indata, _frames, _time_info, status):
        if status:
            self._status(f"AUDIO_WARNING:{status}")
        try:
            self.audio_queue.put_nowait((bytes(indata), time.monotonic()))
        except queue.Full:
            try:
                self.audio_queue.get_nowait()
                self.audio_queue.put_nowait((bytes(indata), time.monotonic()))
                self.audio_chunks_dropped += 1
            except (queue.Empty, queue.Full):
                pass

    def _process_microphone(self):
        try:
            stream_active = bool(self.stream is not None and self.stream.active)
            if not stream_active:
                if not self.microphone_inactive_reported:
                    self._status("MICROPHONE_INACTIVE")
                    self.microphone_inactive_reported = True
                self._attempt_reconnect()
                return
            elif stream_active:
                self.microphone_inactive_reported = False
        except Exception as exc:
            self.get_logger().warning(
                f"Cannot query microphone state: {exc!r}",
                throttle_duration_sec=2.0,
            )
        while True:
            try:
                chunk, captured_s = self.audio_queue.get_nowait()
            except queue.Empty:
                return
            now_s = time.monotonic()
            if audio_is_stale(
                captured_s,
                now_s,
                self.maximum_audio_age_s,
            ):
                self.stale_audio_chunks_dropped += 1
                while True:
                    try:
                        self.audio_queue.get_nowait()
                        self.stale_audio_chunks_dropped += 1
                    except queue.Empty:
                        break
                self.engine.reset_stream(self.sample_rate)
                self._status("STALE_AUDIO_DROPPED")
                continue
            try:
                chunk, self.audio_level_dbfs, clipped = process_pcm16(
                    chunk,
                    self.input_gain,
                )
                if clipped:
                    self.audio_clipped_chunks += 1
                recognition = self.engine.accept_audio(
                    chunk,
                    sample_rate=self.sample_rate,
                    minimum_confidence=self.minimum_confidence,
                    ambiguity_margin=self.ambiguity_margin,
                )
            except Exception as exc:
                self.get_logger().error(
                    f"Voice recognition failed: {exc!r}",
                    throttle_duration_sec=2.0,
                )
                self._status("RECOGNITION_ERROR")
                continue
            self._publish_audio_level(now_s, clipped)
            if recognition is not None:
                self._publish_recognition(
                    recognition,
                    latency_s=max(0.0, time.monotonic() - captured_s),
                )

    def _publish_audio_level(self, now_s, clipped):
        if now_s - self.last_level_status_s < self.level_status_interval_s:
            return
        level = (
            "SILENT"
            if not self.audio_level_dbfs > -float("inf")
            else f"{self.audio_level_dbfs:.1f}DBFS"
        )
        suffix = ":CLIPPING" if clipped else ""
        self._status(f"AUDIO_LEVEL:{level}{suffix}")
        self.last_level_status_s = now_s

    def _attempt_reconnect(self):
        now_s = time.monotonic()
        if now_s - self.last_reconnect_attempt_s < self.reconnect_interval_s:
            return
        self.last_reconnect_attempt_s = now_s
        self._close_stream()
        self._clear_audio_queue()
        try:
            self._start_microphone()
        except Exception as exc:
            self.get_logger().warning(
                f"Microphone reconnect failed: {exc!r}",
                throttle_duration_sec=self.reconnect_interval_s,
            )
            self._status("MICROPHONE_RECONNECTING")

    def _clear_audio_queue(self):
        while True:
            try:
                self.audio_queue.get_nowait()
                self.audio_chunks_dropped += 1
            except queue.Empty:
                return

    def _publish_next_wav_result(self):
        if not self.pending_wav_results:
            self._status("WAV_COMPLETE")
            self.timer.cancel()
            return
        self._publish_recognition(self.pending_wav_results.pop(0))

    def _publish_recognition(self, recognition, latency_s=None):
        now = self._now_s()
        if not self.gate.accept(recognition, now):
            self._status("DUPLICATE_REJECTED")
            return
        message = AstronautVoiceCommand()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "offline_voice"
        message.command = recognition.command
        message.confidence = float(recognition.confidence)
        message.transcript = recognition.transcript
        message.source = "VOICE"
        self.publisher.publish(message)
        if latency_s is not None:
            self.voice_commands_published += 1
            self.voice_latency_total_s += float(latency_s)
        self._status(
            f"ACCEPTED:{recognition.command}:{recognition.confidence:.3f}"
        )

    def _log_performance(self):
        elapsed_s = max(time.monotonic() - self.voice_metrics_started_s, 1e-9)
        average_ms = (
            self.voice_latency_total_s / self.voice_commands_published * 1000.0
            if self.voice_commands_published
            else float("nan")
        )
        try:
            stream_active = bool(self.stream is not None and self.stream.active)
        except Exception:
            stream_active = False
        self.get_logger().info(
            "Voice metrics: "
            f"commands={self.voice_commands_published}, "
            f"rate={self.voice_commands_published / elapsed_s:.2f}/s, "
            f"queue_to_command={average_ms:.1f} ms, "
            f"queue={self.audio_queue.qsize()}, "
            f"dropped_chunks={self.audio_chunks_dropped}, "
            f"stale_chunks={self.stale_audio_chunks_dropped}, "
            f"clipped_chunks={self.audio_clipped_chunks}, "
            f"level_dbfs={self.audio_level_dbfs:.1f}, "
            f"stream_active={stream_active}"
        )

    def _status(self, value):
        if hasattr(self, "status_publisher"):
            self.status_publisher.publish(String(data=str(value)))

    def _now_s(self):
        return self.get_clock().now().nanoseconds / 1_000_000_000.0

    def _close_stream(self):
        if self.stream is not None:
            try:
                self.stream.stop()
                self.stream.close()
            except Exception:
                pass
            self.stream = None

    def destroy_node(self):
        self._close_stream()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VoiceCommandNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, VoiceRecognitionError) as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        elif not isinstance(exc, KeyboardInterrupt):
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
