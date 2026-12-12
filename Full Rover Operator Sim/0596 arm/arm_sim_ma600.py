"""Idealized single-turn MA600 feedback from the physical output of each joint."""

from collections import deque

import numpy as np

DEFAULT_MA600_BITS = 13
TURN = 2 * np.pi
FEEDBACK_MAX_AGE = .10


class MA600Feedback:
    def __init__(self, bits=DEFAULT_MA600_BITS, zero_error=None, zero_correction=None, noise_rad=0., seed=596):
        if not 12 <= bits <= 15:
            raise ValueError("MA600 effective angle resolution must be 12 to 15 bits")
        self.noise_rad = noise_rad
        self.rng = np.random.default_rng(seed)
        self.counts_per_turn = 1 << bits
        self.radians_per_count = TURN / self.counts_per_turn
        # The simulator starts with the joint turn references established at CAD zero.
        self.measured = np.zeros(6)
        self.zero_error = np.zeros(6) if zero_error is None else np.asarray(zero_error)
        self.zero_correction = np.zeros(6) if zero_correction is None else np.asarray(zero_correction)

    def counts(self, output_angles):
        """Quantize the six output shafts to absolute counts within one turn."""
        noise = self.rng.normal(0., self.noise_rad, 6) if self.noise_rad else 0.
        turns = np.remainder(output_angles + self.zero_error + noise, TURN)
        return np.rint(turns / self.radians_per_count).astype(int) % self.counts_per_turn

    def sample(self, output_angles):
        """Decode counts and retain the turn nearest the previous measurement."""
        absolute = self.counts(output_angles) * self.radians_per_count - self.zero_correction
        delta = (absolute - self.measured + np.pi) % TURN - np.pi
        self.measured = self.measured + delta
        return self.measured


class MA600Channel:
    """Timestamp and transport samples from the virtual encoder to the controller."""

    def __init__(self, delay=0.):
        self.delay = delay
        self.pending = deque()
        self.last = None
        self.last_stamp = -float("inf")

    def submit(self, stamp, angles):
        if not np.isfinite(stamp) or not np.isfinite(angles).all():
            self.pending.clear()
            self.last = None
            return
        if stamp > self.last_stamp:
            self.last_stamp = stamp
            self.pending.append((stamp, angles.copy()))

    def read(self, now):
        while self.pending and self.pending[0][0] + self.delay <= now:
            self.last = self.pending.popleft()
        if self.last is not None and 0. <= now - self.last[0] < FEEDBACK_MAX_AGE:
            return self.last[1].copy()
        return None
