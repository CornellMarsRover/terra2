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
    def __init__(self, arm, gap_rad=0., compensation=False, calibrated_bias=None, feedback=None, channel=None, fixture=None, transmission=None):
        self.arm = arm
        self.fixture = fixture
        self.transmission = transmission
        self.feedback = feedback
        self.channel = channel
        self.sensing = channel is None
        self.jog_armed = channel is None
        self.load_override = None
        self.sample_age = 0.
        self.last_jog_sign = 0
        self.takeup_ticks = 0
        self.half_gap = gap_rad / 2
        home = np.zeros(6)
        self.bias = 0.
        if compensation and gap_rad:
            self.bias = (self.flank(home) * self.half_gap if calibrated_bias is None
                         else calibrated_bias)
        self.estimate = home
        self.motor = home.copy()
        self.motor[SHOULDER] -= self.bias
        self.actual = self.preview(home)
        if self.feedback:
            self.estimate = self.feedback.sample(self.actual)

    def flank(self, q):
        # For a dominant downward tool load, torque is proportional to -dz/dq.
        lever = -self.arm.kinematics(q)[-1][2, SHOULDER]
        return int(np.sign(lever)) if abs(lever) > LOAD_DEADBAND_M else 0

    def encoder(self, estimate):
        if self.feedback:
            # Increment the motor setpoint by measured output error. The plant still
            # decides how much of that motor motion crosses the gearbox play.
            return self.motor + (estimate - self.estimate)
        q = estimate.copy()
        q[SHOULDER] -= self.bias
        return q

    def preview(self, estimate):
        encoder = self.encoder(estimate)
        previous = getattr(self, "actual", encoder)
        if self.half_gap:
            flank = self.flank(estimate) if self.load_override is None else self.load_override
            encoder[SHOULDER] = shoulder_output(encoder[SHOULDER], previous[SHOULDER], self.half_gap, flank)
        return encoder if self.transmission is None else self.transmission.output(encoder, previous)

    def accept(self, goal, actual):
        self.motor = self.encoder(goal)
        if self.feedback:
            # Sample intermediate physical angles for a long slider jump to keep the
            # single-turn reading unambiguous. A regular jog needs only one sample.
            change = actual - self.actual
            samples = max(1, int(np.ceil(np.max(np.abs(change)) / (np.pi / 2))))
            for i in range(1, samples + 1):
                measured = self.feedback.sample(self.actual + change * (i / samples))
                if self.channel is None:
                    self.estimate = measured
        else:
            self.estimate = goal
        self.actual = actual

    def refresh(self, now, *, received=True, valid=True):
        """Poll timestamped output measurements, including while the arm is still."""
        if self.channel is None:
            return self.estimate
        if received:
            measurement = (self.feedback.sample(self.actual) if self.feedback.noise_rad else
                           self.feedback.measured) if valid else np.full(6, np.nan)
            self.channel.submit(now, measurement)
        angles = self.channel.read(now)
        self.sensing = angles is not None
        if self.sensing:
            self.estimate = angles
            self.sample_age = now - self.channel.last[0]
        else:
            self.jog_armed = False
            self.last_jog_sign = self.takeup_ticks = 0
        return self.estimate

    def allow_jog(self, active):
        if self.sensing and not active:
            self.jog_armed = True
        return self.sensing and self.jog_armed

    def update_transmission_load(self, torque):
        if self.transmission is None:
            return
        self.transmission.update_load(torque)
        # Passive elastic deflection while the motor holds its last position.
        physical = self.preview(self.estimate)
        reached, _ = guarded_motion(self.arm, self.actual, physical, self.fixture)
        self.actual = reached
        if self.feedback:
            measured = self.feedback.sample(self.actual)
            if self.channel is None:
                self.estimate = measured

    def set_load(self, flank):
        """Apply external shoulder load while the motor command stays fixed."""
        if flank not in (-1, 0, 1):
            raise ValueError("Load flank must be -1, 0, or 1")
        self.load_override = flank
        physical = self.preview(self.estimate)
        reached, _ = guarded_motion(self.arm, self.actual, physical, self.fixture)
        self.accept(self.estimate, reached)

    def limit_takeup(self, goal, dt):
        """Limit output-error correction after a reversal of the motor command."""
        # A delayed sensor has not observed recent commands yet. Lower the outer
        # position gain instead of accumulating the same error at the full rate.
        error_vector = (goal - self.estimate) / (1. + self.sample_age / dt)
        error = error_vector[SHOULDER]
        sign = int(np.sign(error))
        if sign and self.last_jog_sign and sign != self.last_jog_sign:
            self.takeup_ticks = 6
        if sign:
            self.last_jog_sign = sign
        cap = np.deg2rad(35. if self.takeup_ticks else 100.) * dt
        self.takeup_ticks = max(0, self.takeup_ticks - 1)
        limited = self.estimate + error_vector
        limited[SHOULDER] = self.estimate[SHOULDER] + np.clip(error, -cap, cap)
        return limited

    def move(self, goal, jog_period=None):
        """Drive the encoder command and check contact on the physical link path."""
        if not self.sensing:
            return self.estimate, True
        if self.channel is not None and jog_period is not None:
            goal = self.limit_takeup(goal, jog_period)
        actual = self.preview(goal)
        reached, blocked = guarded_motion(self.arm, self.actual, actual, self.fixture)
        if not blocked:
            self.accept(goal, actual)
        elif not self.half_gap and not self.feedback and self.transmission is None:
            self.accept(reached, reached)
        else:
            # Keep encoder and output coherent when a contact stops a move partway.
            start = self.estimate
            delta = goal - start
            low, high = 0., 1.
            for _ in range(8):
                fraction = (low + high) / 2
                estimate = start + fraction * delta
                trial = self.preview(estimate)
                _, contact = guarded_motion(self.arm, self.actual, trial, self.fixture)
                if contact:
                    high = fraction
                else:
                    low = fraction
            if low:
                goal = start + low * delta
                self.accept(goal, self.preview(goal))
        return self.estimate, blocked
