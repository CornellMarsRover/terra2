"""Idealized single-turn MA600 feedback from the physical output of each joint."""

import numpy as np

DEFAULT_MA600_BITS = 13
TURN = 2 * np.pi


class MA600Feedback:
    def __init__(self, bits=DEFAULT_MA600_BITS):
        if not 12 <= bits <= 15:
            raise ValueError("MA600 effective angle resolution must be 12 to 15 bits")
        self.counts_per_turn = 1 << bits
        self.radians_per_count = TURN / self.counts_per_turn
        # The simulator starts with the joint turn references established at CAD zero.
        self.measured = np.zeros(6)

    def counts(self, output_angles):
        """Quantize the six output shafts to absolute counts within one turn."""
        turns = np.remainder(output_angles, TURN)
        return np.rint(turns / self.radians_per_count).astype(int) % self.counts_per_turn

    def sample(self, output_angles):
        """Decode counts and retain the turn nearest the previous measurement."""
        absolute = self.counts(output_angles) * self.radians_per_count
        delta = (absolute - self.measured + np.pi) % TURN - np.pi
        self.measured = self.measured + delta
        return self.measured
