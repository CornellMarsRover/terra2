"""Pair captured images with timestamped joint feedback."""

from collections import deque

import numpy as np

from arm_sim_ma600 import FEEDBACK_MAX_AGE


class CapturePose:
    def __init__(self):
        self.samples = deque(maxlen=128)
        self.frame = None

    def add(self, stamp, angles):
        if np.isfinite(angles).all() and (not self.samples or stamp > self.samples[-1][0]):
            self.samples.append((stamp, angles.copy()))

    def angles_at(self, stamp):
        after = None
        for time, angles in reversed(self.samples):
            if time == stamp:
                return angles
            if time < stamp:
                if after is not None and after[0] - time < FEEDBACK_MAX_AGE:
                    fraction = (stamp - time) / (after[0] - time)
                    return angles + fraction * (after[1] - angles)
                break
            after = time, angles
        return None

    def ready(self, now, camera_pose, packet=None):
        if packet is not None:
            self.frame = packet
        if self.frame is None:
            return None
        stamp, pixels = self.frame[:2]
        if now - stamp >= FEEDBACK_MAX_AGE:
            self.frame = None
            return None
        angles = self.angles_at(stamp)
        if angles is None:
            return None
        self.frame = None
        return stamp, pixels, *camera_pose(angles)
