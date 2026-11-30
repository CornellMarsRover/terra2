"""Deterministic hardware-free astronaut perception scenario."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class SimulatedPerception:
    gesture: str
    command: str
    confidence: float
    astronaut_detected: bool
    distance_valid: bool
    depth_status: str
    distance_m: float
    bearing_deg: float
    label: str


SCENARIO_DURATION_S = 15.0


class DriveAuthorizationWatchdog:
    """Expire drive proposals and require one after every observation."""

    def __init__(self, timeout_s: float):
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ValueError("drive watchdog timeout must be finite and positive")
        self.timeout_s = float(timeout_s)
        self._accepted_at_s = -math.inf
        self._authorized = False

    def reset_for_observation(self) -> None:
        self._authorized = False

    def accept(self, now_s: float) -> None:
        if not math.isfinite(now_s):
            raise ValueError("drive receive time must be finite")
        self._accepted_at_s = float(now_s)
        self._authorized = True

    def allows(self, now_s: float) -> bool:
        if not math.isfinite(now_s) or not self._authorized:
            return False
        age_s = now_s - self._accepted_at_s
        return 0.0 <= age_s <= self.timeout_s


class PerceptionStopDeadline:
    """Enforce a bounded ROS pipeline response to invalid localization."""

    def __init__(self, maximum_latency_s: float):
        if not math.isfinite(maximum_latency_s) or maximum_latency_s < 0.0:
            raise ValueError("stop latency must be finite and nonnegative")
        self.maximum_latency_s = float(maximum_latency_s)
        self._invalid_started_s = None
        self.maximum_observed_latency_s = 0.0

    def violation(
        self,
        *,
        perception_valid: bool,
        moving: bool,
        now_s: float,
    ) -> bool:
        if not math.isfinite(now_s):
            return True
        if perception_valid:
            self._invalid_started_s = None
            return False
        if self._invalid_started_s is None:
            self._invalid_started_s = float(now_s)
        age_s = max(0.0, now_s - self._invalid_started_s)
        if moving:
            self.maximum_observed_latency_s = max(
                self.maximum_observed_latency_s,
                age_s,
            )
        return moving and age_s > self.maximum_latency_s + 1e-9


def scripted_perception(elapsed_s: float) -> SimulatedPerception:
    """Generate gestures, motion, repeats, invalid depth, and lost tracking."""
    if not math.isfinite(elapsed_s):
        raise ValueError("elapsed time must be finite")
    time_s = max(0.0, elapsed_s) % SCENARIO_DURATION_S

    if time_s < 1.0:
        return _sample("NONE", detected=True, distance=4.0, bearing=20.0,
                       label="idle")
    if time_s < 4.0:
        phase = (time_s - 1.0) / 3.0
        return _sample(
            "FOLLOW",
            distance=4.5 - 2.1 * phase,
            bearing=22.0 * (1.0 - phase),
            label="follow_moving_and_repeated",
        )
    if time_s < 5.0:
        return _sample(
            "FOLLOW",
            command="NONE",
            valid=False,
            distance=math.nan,
            bearing=math.nan,
            label="invalid_depth",
        )
    if time_s < 6.0:
        return _sample(
            "NONE",
            detected=False,
            valid=False,
            distance=math.nan,
            bearing=math.nan,
            label="lost_tracking",
        )
    if time_s < 7.5:
        return _sample("STAY", detected=True, distance=2.5, bearing=0.0,
                       label="stay")
    if time_s < 10.5:
        phase = (time_s - 7.5) / 3.0
        return _sample(
            "COME",
            distance=3.5 - 2.1 * phase,
            bearing=-18.0 * (1.0 - phase),
            label="come_moving",
        )
    if time_s < 12.0:
        return _sample("FETCH", distance=1.8, bearing=5.0, label="fetch")
    if time_s < 13.0:
        return _sample("NONE", detected=True, distance=1.8, bearing=0.0,
                       label="neutral_rearm")
    return _sample("GIVE", detected=True, distance=1.5, bearing=0.0,
                   label="give")


def _sample(
    gesture: str,
    *,
    command: str | None = None,
    confidence: float = 0.92,
    detected: bool = True,
    valid: bool = True,
    distance: float = 2.0,
    bearing: float = 0.0,
    label: str,
) -> SimulatedPerception:
    return SimulatedPerception(
        gesture=gesture,
        command=gesture if command is None else command,
        confidence=confidence,
        astronaut_detected=detected,
        distance_valid=valid,
        depth_status="VALID" if valid else (
            "UNAVAILABLE" if detected else "NO_POSE"
        ),
        distance_m=distance,
        bearing_deg=bearing,
        label=label,
    )
