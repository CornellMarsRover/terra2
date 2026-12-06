"""Hardware-independent FOLLOW and COME velocity control."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class TrackingConfig:
    follow_distance_m: float = 2.0
    come_distance_m: float = 1.25
    distance_deadband_m: float = 0.15
    standoff_resume_margin_m: float = 0.25
    bearing_deadband_deg: float = 4.0
    rotate_in_place_deg: float = 30.0
    linear_gain: float = 0.55
    angular_gain: float = 1.2
    maximum_linear: float = 0.50
    maximum_angular: float = 0.60

    def __post_init__(self):
        positive = (
            self.follow_distance_m,
            self.come_distance_m,
            self.linear_gain,
            self.angular_gain,
            self.maximum_linear,
            self.maximum_angular,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in positive):
            raise ValueError("tracking distances, gains, and limits must be positive")
        nonnegative = (
            self.distance_deadband_m,
            self.standoff_resume_margin_m,
            self.bearing_deadband_deg,
        )
        if not all(
            math.isfinite(value) and value >= 0.0 for value in nonnegative
        ):
            raise ValueError("tracking deadbands must be finite and nonnegative")
        if (
            not math.isfinite(self.rotate_in_place_deg)
            or self.rotate_in_place_deg <= self.bearing_deadband_deg
            or self.rotate_in_place_deg > 180.0
        ):
            raise ValueError("rotate-in-place angle must exceed the bearing deadband")
        if self.maximum_linear > 1.0 or self.maximum_angular > 1.0:
            raise ValueError("normalized velocity limits cannot exceed 1.0")


@dataclass(frozen=True)
class VelocityCommand:
    linear_x: float = 0.0
    angular_z: float = 0.0
    reason: str = "stopped"

    @property
    def stopped(self) -> bool:
        return self.linear_x == 0.0 and self.angular_z == 0.0


def stopped_command(reason: str) -> VelocityCommand:
    return VelocityCommand(reason=reason)


class MotionAuthorizationGate:
    """Final fail-closed check immediately before publishing rover motion."""

    MOVING_STATES = frozenset(("FOLLOWING", "COMING"))

    def __init__(self, perception_timeout_s: float):
        if not math.isfinite(perception_timeout_s) or perception_timeout_s <= 0.0:
            raise ValueError("perception timeout must be finite and positive")
        self.perception_timeout_s = float(perception_timeout_s)
        self._authorized = False
        self._observed_at_s = -math.inf

    def observe(
        self,
        *,
        valid_target: bool,
        safety_stop: bool,
        observed_at_s: float,
    ) -> None:
        if not math.isfinite(observed_at_s):
            self.revoke()
            return
        self._observed_at_s = float(observed_at_s)
        self._authorized = bool(valid_target and not safety_stop)

    def revoke(self) -> None:
        self._authorized = False
        self._observed_at_s = -math.inf

    def filter(
        self,
        command: VelocityCommand,
        *,
        now_s: float,
        mission_state: str,
        emergency_stop: bool,
    ) -> VelocityCommand:
        """Return zero unless this proposal has fresh localization authority."""
        if command.stopped:
            return command
        if emergency_stop:
            return stopped_command("emergency_stop_gate")
        if str(mission_state).upper() not in self.MOVING_STATES:
            return stopped_command("mission_state_gate")
        if not math.isfinite(now_s) or not self._authorized:
            return stopped_command("invalid_perception_gate")
        age_s = now_s - self._observed_at_s
        if age_s < 0.0 or age_s > self.perception_timeout_s:
            self._authorized = False
            return stopped_command("stale_perception_gate")
        return command


class VelocityRateLimiter:
    """Shape normal tracking commands while preserving immediate safety stops."""

    def __init__(
        self,
        *,
        linear_acceleration_per_s: float,
        linear_deceleration_per_s: float,
        angular_rate_per_s: float,
        nominal_period_s: float,
    ):
        values = (
            linear_acceleration_per_s,
            linear_deceleration_per_s,
            angular_rate_per_s,
            nominal_period_s,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in values):
            raise ValueError("velocity rate limits and period must be positive")
        self.linear_acceleration_per_s = float(linear_acceleration_per_s)
        self.linear_deceleration_per_s = float(linear_deceleration_per_s)
        self.angular_rate_per_s = float(angular_rate_per_s)
        self.nominal_period_s = float(nominal_period_s)
        self._last_time_s = None
        self._linear_x = 0.0
        self._angular_z = 0.0

    @staticmethod
    def _toward(current: float, target: float, maximum_delta: float) -> float:
        delta = target - current
        if abs(delta) <= maximum_delta:
            return target
        return current + math.copysign(maximum_delta, delta)

    def reset(self) -> None:
        self._last_time_s = None
        self._linear_x = 0.0
        self._angular_z = 0.0

    def filter(
        self,
        command: VelocityCommand,
        *,
        now_s: float,
        immediate_stop: bool = False,
    ) -> VelocityCommand:
        if immediate_stop or not math.isfinite(now_s):
            self.reset()
            return stopped_command(command.reason)
        if self._last_time_s is None:
            dt_s = self.nominal_period_s
        else:
            dt_s = max(0.0, now_s - self._last_time_s)
            # A delayed callback must not create one large velocity jump.
            dt_s = min(dt_s, 2.0 * self.nominal_period_s)
        self._last_time_s = float(now_s)

        speeding_up = abs(command.linear_x) > abs(self._linear_x)
        linear_rate = (
            self.linear_acceleration_per_s
            if speeding_up
            else self.linear_deceleration_per_s
        )
        self._linear_x = self._toward(
            self._linear_x,
            command.linear_x,
            linear_rate * dt_s,
        )
        self._angular_z = self._toward(
            self._angular_z,
            command.angular_z,
            self.angular_rate_per_s * dt_s,
        )
        if (
            self._linear_x == command.linear_x
            and self._angular_z == command.angular_z
        ):
            return command
        return VelocityCommand(
            linear_x=self._linear_x,
            angular_z=self._angular_z,
            reason=f"{command.reason}_rate_limited",
        )


def tracking_velocity(
    distance_m: float,
    bearing_deg: float,
    target_distance_m: float,
    config: TrackingConfig,
    *,
    perception_valid: bool = True,
    emergency_stop: bool = False,
) -> VelocityCommand:
    """Calculate a normalized rover command toward an astronaut.

    Positive bearing is left in the ZED frame and therefore produces a
    positive angular command. The controller never reverses toward a nearby
    person: at or inside the target standoff it stops.
    """
    if emergency_stop:
        return stopped_command("emergency_stop")
    values = (distance_m, bearing_deg, target_distance_m)
    if not perception_valid or not all(math.isfinite(v) for v in values):
        return stopped_command("invalid_perception")
    if distance_m <= 0.0 or target_distance_m <= 0.0:
        return stopped_command("invalid_perception")

    bearing_rad = math.radians(bearing_deg)
    angular = config.angular_gain * bearing_rad
    angular = max(-config.maximum_angular, min(config.maximum_angular, angular))
    if abs(bearing_deg) <= config.bearing_deadband_deg:
        angular = 0.0

    if abs(bearing_deg) >= config.rotate_in_place_deg:
        return VelocityCommand(angular_z=angular, reason="aligning")

    distance_error = distance_m - target_distance_m
    if distance_error <= config.distance_deadband_m:
        return VelocityCommand(angular_z=angular, reason="at_standoff")

    linear = min(config.maximum_linear, config.linear_gain * distance_error)
    # Reduce forward speed while the target is off-axis, without changing the
    # configured hard velocity limit.
    linear *= max(0.0, math.cos(bearing_rad))
    return VelocityCommand(
        linear_x=linear,
        angular_z=angular,
        reason="approaching",
    )
