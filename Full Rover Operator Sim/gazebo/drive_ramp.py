"""Wheel-surface acceleration limit for the compliant Gazebo rover."""
from math import isfinite

# Gentle simulated rollout, not a measured motor or traction limit.
DRIVE_ACCEL_M_S2 = .85


def ramp_wheels(previous, target, dt, enabled):
    if not enabled:
        return [0.] * len(target)
    if not isfinite(dt) or not 0. < dt <= .15:
        return [0.] * len(target)
    delta = [b-a for a,b in zip(previous,target,strict=True)]
    peak = max(map(abs,delta),default=0.)
    scale = min(1.,DRIVE_ACCEL_M_S2 * min(dt,.05) / peak) if peak else 1.
    return [a+scale*d for a,d in zip(previous,delta,strict=True)]