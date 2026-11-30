#!/usr/bin/env python3
"""Validate an astronaut-autonomy host before a Jetson field run."""

from __future__ import annotations

import argparse
import hashlib
import importlib
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path


class Report:
    def __init__(self, simulation: bool):
        self.simulation = simulation
        self.errors = 0
        self.warnings = 0

    def ok(self, message: str) -> None:
        print(f"[OK]   {message}")

    def warn(self, message: str) -> None:
        self.warnings += 1
        print(f"[WARN] {message}")

    def critical(self, message: str, *, hardware_only: bool = False) -> None:
        if hardware_only and self.simulation:
            self.warn(message + " (allowed in simulation)")
            return
        self.errors += 1
        print(f"[ERROR] {message}")


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def command_output(command: list[str]) -> tuple[bool, str]:
    try:
        result = subprocess.run(
            command,
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=20,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, str(exc)
    return result.returncode == 0, result.stdout.strip()


def validate_ros(report: Report) -> None:
    distro = os.environ.get("ROS_DISTRO", "")
    if distro == "humble":
        report.ok("ROS_DISTRO=humble")
    else:
        report.critical(
            f"ROS 2 Humble environment is not sourced (ROS_DISTRO={distro!r})"
        )
    if shutil.which("ros2") is None:
        report.critical("ros2 executable is not on PATH")
        return
    for package in ("cmr_msgs", "astronaut_autonomy", "sensor_msgs"):
        success, detail = command_output(["ros2", "pkg", "prefix", package])
        if success:
            report.ok(f"ROS package available: {package} ({detail})")
        else:
            report.critical(f"required ROS package unavailable: {package}")


def validate_torch(report: Report, jetson: bool) -> None:
    try:
        torch = importlib.import_module("torch")
    except Exception as exc:
        report.critical(f"PyTorch cannot be imported: {exc}")
        return
    report.ok(f"PyTorch {getattr(torch, '__version__', 'unknown')} imports")
    try:
        cuda_available = bool(torch.cuda.is_available())
    except Exception as exc:
        report.critical(f"PyTorch CUDA check failed: {exc}", hardware_only=True)
        return
    if cuda_available:
        name = torch.cuda.get_device_name(0)
        report.ok(f"CUDA is available: {name}")
    elif jetson:
        report.critical(
            "CUDA is unavailable in PyTorch on this Jetson; install the "
            "JetPack-compatible NVIDIA PyTorch build",
            hardware_only=True,
        )
    else:
        report.warn("CUDA is unavailable (expected on macOS/CPU development)")


def validate_pose_model(report: Report, args) -> None:
    model = args.pose_model.expanduser()
    if not model.is_file():
        report.critical(f"YOLO pose model not found: {model}")
        return
    report.ok(f"YOLO pose model exists: {model} ({model.stat().st_size} bytes)")
    if args.pose_sha256:
        actual = sha256(model)
        if actual.lower() == args.pose_sha256.lower():
            report.ok("YOLO model SHA-256 matches")
        else:
            report.critical(
                f"YOLO model checksum mismatch: expected {args.pose_sha256}, "
                f"got {actual}"
            )
    if args.skip_model_load:
        report.warn("YOLO load test skipped by request")
        return
    try:
        ultralytics = importlib.import_module("ultralytics")
        ultralytics.YOLO(str(model))
    except Exception as exc:
        report.critical(f"Ultralytics cannot load the pose model: {exc}")
    else:
        report.ok("Ultralytics loaded the pose model")


def resolve_audio_device(sounddevice, requested: str):
    devices = sounddevice.query_devices()
    if requested.strip().isdigit():
        index = int(requested.strip())
        return index, devices[index]
    if requested.strip():
        needle = requested.strip().lower()
        matches = [
            (index, device)
            for index, device in enumerate(devices)
            if int(device.get("max_input_channels", 0)) > 0
            and needle in str(device.get("name", "")).lower()
        ]
        exact = [
            item
            for item in matches
            if str(item[1].get("name", "")).lower() == needle
        ]
        matches = exact or matches
        if len(matches) == 1:
            return matches[0]
        if len(matches) > 1:
            raise LookupError(
                f"audio device {requested!r} is ambiguous: "
                + ", ".join(f"{index}:{device.get('name')}" for index, device in matches)
            )
        raise LookupError(f"no input device contains {requested!r}")
    default = sounddevice.default.device
    index = default[0] if isinstance(default, (list, tuple)) else int(default)
    return index, devices[index]


def validate_voice(report: Report, args) -> None:
    if args.skip_voice:
        report.warn("voice/model/microphone validation skipped by request")
        return
    model = args.voice_model.expanduser() if args.voice_model else None
    if model is None or not model.is_dir():
        report.critical(
            f"Vosk model directory not found: {model or '<not provided>'}",
            hardware_only=True,
        )
    else:
        report.ok(f"Vosk model directory exists: {model}")
        if args.voice_checksum_file:
            checksum_file = model / args.voice_checksum_file
            if not checksum_file.is_file():
                report.critical(f"Vosk checksum file missing: {checksum_file}")
            elif sha256(checksum_file).lower() != args.voice_sha256.lower():
                report.critical(f"Vosk checksum mismatch: {checksum_file}")
            else:
                report.ok(f"Vosk checksum matches: {checksum_file.name}")
    try:
        importlib.import_module("vosk")
        report.ok("Vosk imports")
    except Exception as exc:
        report.critical(f"Vosk cannot be imported: {exc}", hardware_only=True)
    try:
        sounddevice = importlib.import_module("sounddevice")
        index, device = resolve_audio_device(sounddevice, args.audio_device)
        if int(device.get("max_input_channels", 0)) < 1:
            raise LookupError(f"device {index} has no input channels")
        sample_rate = int(round(float(device.get("default_samplerate", 0.0))))
        if sample_rate <= 0:
            raise LookupError(f"device {index} has no valid native sample rate")
        capture_rate = 16000
        try:
            sounddevice.check_input_settings(
                device=index,
                channels=1,
                dtype="int16",
                samplerate=capture_rate,
            )
        except Exception:
            capture_rate = sample_rate
            sounddevice.check_input_settings(
                device=index,
                channels=1,
                dtype="int16",
                samplerate=capture_rate,
            )
        report.ok(
            f"microphone configured: index={index}, name={device.get('name')!r}, "
            f"mono PCM16 at {capture_rate} Hz (native {sample_rate} Hz)"
        )
    except Exception as exc:
        report.critical(
            f"microphone configuration is unavailable: {exc}",
            hardware_only=True,
        )


def parse_args():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simulation", action="store_true")
    parser.add_argument(
        "--pose-model",
        type=Path,
        default=root / "src/astronaut_autonomy/config/yolo26n-pose.pt",
    )
    parser.add_argument("--pose-sha256", default="")
    parser.add_argument("--skip-model-load", action="store_true")
    parser.add_argument("--voice-model", type=Path)
    parser.add_argument("--voice-checksum-file", default="")
    parser.add_argument("--voice-sha256", default="")
    parser.add_argument("--skip-voice", action="store_true")
    parser.add_argument("--audio-device", default="")
    parser.add_argument("--image-topic", default="/zed/image")
    parser.add_argument("--pointcloud-topic", default="/camera/points")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    report = Report(args.simulation)
    machine = platform.machine().lower()
    jetson = Path("/etc/nv_tegra_release").exists()
    if machine in ("aarch64", "arm64"):
        report.ok(f"ARM64 architecture: {machine}")
    else:
        report.critical(f"host architecture is {machine}, not ARM64", hardware_only=True)
    report.ok(
        f"OS={platform.system()} {platform.release()}, "
        f"Python={platform.python_version()}"
    )
    if sys.version_info[:2] != (3, 10):
        report.warn("ROS 2 Humble on Ubuntu 22.04 is normally tested with Python 3.10")
    if jetson:
        report.ok("NVIDIA Jetson/L4T marker detected")
    elif not args.simulation:
        report.warn("/etc/nv_tegra_release is absent; this may not be a Jetson host")
    if not args.image_topic or not args.pointcloud_topic:
        report.critical("camera image and point-cloud topic names must be nonempty")
    else:
        report.ok(
            f"camera topics configured: {args.image_topic}, {args.pointcloud_topic}"
        )
    validate_ros(report)
    validate_torch(report, jetson)
    validate_pose_model(report, args)
    if bool(args.voice_checksum_file) != bool(args.voice_sha256):
        report.critical(
            "--voice-checksum-file and --voice-sha256 must be provided together"
        )
    validate_voice(report, args)
    print(
        f"Validation complete: {report.errors} error(s), "
        f"{report.warnings} warning(s)."
    )
    return 1 if report.errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
