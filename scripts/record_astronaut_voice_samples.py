#!/usr/bin/env python3
"""Interactively record labeled command WAVs from the deployment microphone."""

from __future__ import annotations

import argparse
import time
import wave
from pathlib import Path

from astronaut_autonomy.voice_audio import resolve_input_device


COMMANDS = ("FOLLOW", "STAY", "FETCH", "COME", "GIVE")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audio-device", default="FIFINE")
    parser.add_argument("--output", type=Path, default=Path("voice_samples"))
    parser.add_argument("--repetitions", type=int, default=3)
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--wake-phrase", default="")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.repetitions < 1 or not 0.25 <= args.duration <= 10.0:
        raise SystemExit("repetitions must be positive and duration must be 0.25-10 s")
    try:
        import sounddevice as sd
    except ImportError as exc:
        raise SystemExit("sounddevice is missing; run ./run voice-setup") from exc

    selected = resolve_input_device(sd, args.audio_device)
    sample_rate = selected.sample_rate
    args.output.mkdir(parents=True, exist_ok=True)
    print(
        f"Recording mono PCM16 from {selected.index}:{selected.name} at "
        f"{sample_rate} Hz into {args.output.resolve()}"
    )
    for command in COMMANDS:
        phrase = " ".join(part for part in (args.wake_phrase.strip(), command) if part)
        for repetition in range(1, args.repetitions + 1):
            input(f"Press Enter, then say {phrase!r} ({repetition}/{args.repetitions})...")
            time.sleep(0.25)
            audio = sd.rec(
                int(round(args.duration * sample_rate)),
                samplerate=sample_rate,
                channels=1,
                dtype="int16",
                device=selected.index,
            )
            sd.wait()
            path = args.output / f"{command.lower()}_{repetition:02d}.wav"
            with wave.open(str(path), "wb") as output:
                output.setnchannels(1)
                output.setsampwidth(2)
                output.setframerate(sample_rate)
                output.writeframes(audio.tobytes())
            print(f"Saved {path}")
    print("Record field-noise and multiple-speaker sets separately; do not commit private audio.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
