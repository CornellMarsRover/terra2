"""Residual-current disturbance observer and tunable operator controls."""

from dataclasses import asdict, dataclass
import json
from pathlib import Path

import numpy as np

from arm_sim_current import MotorCurrents


@dataclass(frozen=True)
class ControlTuning:
    force_deadband_n: float = 2.
    admittance_damping: float = 450.
    clutch_distance_m: float = .06
    min_clutch: float = .1
    observer_time_s: float = .035
    bias_time_s: float = 2.
    acceleration: float = 5.
    jerk: float = 30.

    @classmethod
    def load(cls, path=None):
        if path is None:
            return cls()
        data = json.loads(Path(path).read_text(encoding="utf8"))
        config = cls(**data.get("selected", data))
        values = np.array(list(asdict(config).values()), float)
        if (not np.isfinite(values).all() or not 0. <= config.force_deadband_n <= 10.
                or not 100. <= config.admittance_damping <= 2000.
                or not .015 <= config.clutch_distance_m <= .15 or not .05 <= config.min_clutch <= .5
                or not .01 <= config.observer_time_s <= .2 or not .3 <= config.bias_time_s <= 10.
                or not 1. <= config.acceleration <= 12. or not 5. <= config.jerk <= 100.):
            raise ValueError("invalid control tuning parameters")
        return config


class DisturbanceObserver:
    """Learn bounded normal-current bias during known unloaded intervals."""

    def __init__(self, tuning=None):
        self.tuning = tuning or ControlTuning()
        self.bias = np.zeros(6)
        self.filtered = np.zeros(6)
        self.last = None
        self.quiet_since = None

    def update(self, sample, now, unloaded=False):
        if sample is None or not sample.valid(now):
            self.last = self.quiet_since = None
            self.filtered.fill(0.)
            return None
        if self.last is not None and sample.stamp <= self.last:
            return None
        dt = 1. / 30 if self.last is None else min(.15, sample.stamp - self.last)
        self.last = sample.stamp
        residual = sample.residual
        if unloaded:
            if self.quiet_since is None:
                self.quiet_since = now
            if now - self.quiet_since >= .25:
                innovation = np.clip(residual - self.bias, -.4, .4)
                self.bias = np.clip(self.bias + (1. - np.exp(-dt / self.tuning.bias_time_s)) * innovation, -2., 2.)
        else:
            self.quiet_since = None
        corrected = residual - self.bias
        self.filtered += (1. - np.exp(-dt / self.tuning.observer_time_s)) * (corrected - self.filtered)
        baseline = sample.expected_iq + self.bias
        return MotorCurrents(sample.stamp, baseline + self.filtered, sample.id, baseline)
