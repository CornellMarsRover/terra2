"""Quasi-static shoulder gearbox play and the controller's loaded-flank estimate."""

import numpy as np

from arm_sim_contact import guarded_motion

SHOULDER = 1
LOAD_DEADBAND_M = .012


def shoulder_output(encoder, previous, half_gap, flank):
    """Keep the output in the gear gap, or seat it against the loaded flank."""
    if flank:
        return encoder + flank * half_gap
    return float(np.clip(previous, encoder - half_gap, encoder + half_gap))


class ShoulderBacklash:
    def __init__(self, arm, gap_rad=0., compensation=False, calibrated_bias=None):
        self.arm = arm
        self.half_gap = gap_rad / 2
        home = np.zeros(6)
        self.bias = 0.
        if compensation and gap_rad:
            self.bias = (self.flank(home) * self.half_gap if calibrated_bias is None
                         else calibrated_bias)
        self.estimate = home
        self.actual = self.preview(home)

    def flank(self, q):
        # For a dominant downward tool load, torque is proportional to -dz/dq.
        lever = -self.arm.kinematics(q)[-1][2, SHOULDER]
        return int(np.sign(lever)) if abs(lever) > LOAD_DEADBAND_M else 0

    def encoder(self, estimate):
        q = estimate.copy()
        q[SHOULDER] -= self.bias
        return q

    def preview(self, estimate):
        if not self.half_gap:
            return estimate.copy()
        encoder = self.encoder(estimate)
        previous = getattr(self, "actual", encoder)[SHOULDER]
        flank = self.flank(estimate)
        encoder[SHOULDER] = shoulder_output(encoder[SHOULDER], previous, self.half_gap, flank)
        return encoder

    def move(self, goal):
        """Drive the encoder command and check contact on the physical link path."""
        actual = self.preview(goal)
        reached, blocked = guarded_motion(self.arm, self.actual, actual)
        if not blocked:
            self.estimate, self.actual = goal, actual
        elif not self.half_gap:
            self.estimate = self.actual = reached
        else:
            # Keep encoder and output coherent when a contact stops a move partway.
            start = self.estimate
            delta = goal - start
            low, high = 0., 1.
            for _ in range(8):
                fraction = (low + high) / 2
                estimate = start + fraction * delta
                trial = self.preview(estimate)
                _, contact = guarded_motion(self.arm, self.actual, trial)
                if contact:
                    high = fraction
                else:
                    low = fraction
            if low:
                self.estimate = start + low * delta
                self.actual = self.preview(self.estimate)
        return self.estimate, blocked
