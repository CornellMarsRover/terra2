"""Freshness gate for simulated ROS jogs; no dependency on ROS or the renderer."""

from math import isfinite

TIMEOUT_NS = 250_000_000
TIMEOUT_S = TIMEOUT_NS / 1_000_000_000


class JogInput:
    def __init__(self):
        self.command = None
        self.received_at = 0.

    def receive(self, axes, age_ns, received_at):
        # Port the fail-closed, half-open window from cmr_rovernet_cpp's command mux.
        self.command = None
        if (not 0 <= age_ns < TIMEOUT_NS or not isfinite(received_at)
                or not all(isfinite(axis) for axis in axes)):
            return
        self.command = tuple(max(-1., min(1., axis)) for axis in axes)
        self.received_at = received_at

    def read(self, now):
        if not 0 <= now - self.received_at < TIMEOUT_S:
            return None
        return self.command if self.command and any(self.command) else None
