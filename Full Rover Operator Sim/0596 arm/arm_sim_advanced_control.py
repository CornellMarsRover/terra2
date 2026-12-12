"""Current-derived force, virtual fixtures and bounded operator motion shaping."""

from collections import deque
from dataclasses import dataclass

import numpy as np

from arm_sim_contact import clearances_at
from arm_sim_current import CURRENT_MAX_AGE
from arm_sim_observer import ControlTuning

DEFAULT_TUNING = ControlTuning()


@dataclass(frozen=True)
class ForceEstimate:
    wrench: np.ndarray
    confidence: float
    fit_error_nm: float
    stamp: float | None = None


def estimate_force(jacobian, sample, config, now):
    if sample is None or not sample.valid(now):
        return None
    # Residual effort is holding torque, so the environmental wrench has
    # the opposite sign. Scale moments by a characteristic 0.15 m lever arm.
    tau = -sample.residual * config.kt * config.sign
    scale = np.array([1., 1., 1., .15, .15, .15])
    matrix = jacobian.T * scale
    u, singular, vh = np.linalg.svd(matrix, full_matrices=False)
    estimate = vh.T @ ((singular / (singular**2 + .025**2)) * (u.T @ tau))
    fit = np.linalg.norm(matrix @ estimate - tau)
    confidence = max(0., 1. - fit / max(np.linalg.norm(tau), .1))
    confidence *= min(1., singular[-1] / .025)
    # Small residuals relative to baseline load cannot confidently be attributed to contact.
    uncertainty = np.linalg.norm((.10 * abs(sample.expected_iq) + .05) * config.kt)
    confidence *= float(np.clip((np.linalg.norm(tau) / max(uncertainty, .01) - 1.) / 2., 0., 1.))
    return ForceEstimate(estimate * scale, float(confidence), float(fit), sample.stamp)


class ForceHistory:
    """Match current samples to measured-output angle timestamps."""
    def __init__(self):
        self.samples = deque(maxlen=16)

    def add(self, sample):
        if sample is None:
            self.samples.clear()
        else:
            self.samples.append(sample)

    def match(self, stamp, now):
        if not self.samples or not 0. <= now - stamp <= CURRENT_MAX_AGE:
            return None
        sample = min(self.samples, key=lambda value: abs(value.stamp - stamp))
        if abs(sample.stamp - stamp) > .025 or not sample.valid(now):
            return None
        return sample


def constrain_translation(delta, normal, mode):
    if mode == "free":
        return delta
    if mode == "rotation":
        return np.zeros_like(delta)
    axis = np.asarray(normal, float)
    axis = axis / max(np.linalg.norm(axis), 1e-12)
    axial = axis * (delta @ axis)
    return axial if mode == "axis" else delta - axial


def clutch_scale(distance, tuning):
    return np.clip(distance / tuning.clutch_distance_m, tuning.min_clutch, 1.)


def admittance_release(opposing, movement, elapsed, tuning):
    return np.minimum(np.minimum(.020, np.maximum(0., opposing - tuning.force_deadband_n)
                                 / tuning.admittance_damping) * elapsed, 2. * movement)


def assist_delta(delta, normal, fixture_mode, distance, estimate, elapsed, target_force=0., tuning=DEFAULT_TUNING):
    """Scale only toward a known obstacle, then yield against measured resistance."""
    command = np.asarray(delta, float)
    if not command.any() or elapsed <= 0.:
        return command
    normal = np.asarray(normal, float)
    normal = normal / max(np.linalg.norm(normal), 1e-12)
    result = command.copy()
    axial = float(command @ normal)
    if axial > 0.:
        # Full speed outside 60 mm; a gradual clutch near contact.
        scale = float(clutch_scale(distance, tuning))
        result -= normal * axial * (1. - scale)
    if estimate is not None and estimate.confidence >= .20:
        force = estimate.wrench[:3]
        # Let the operator withdraw freely. While pushing into external load,
        # give up to 20 mm/s in the opposite direction.
        direction = result / max(np.linalg.norm(result), 1e-12)
        opposing = -force @ direction
        if opposing > tuning.force_deadband_n:
            release = admittance_release(opposing, np.linalg.norm(result), elapsed, tuning)
            result -= release * direction
    projected = constrain_translation(result, normal, fixture_mode)
    if (fixture_mode == "surface" and target_force > 0. and distance < .012
            and estimate is not None and estimate.confidence >= .20 and projected.any()):
        pressure = max(0., -estimate.wrench[:3] @ normal)
        correction = np.clip((target_force - pressure) / 650., -.010, .010) * elapsed
        correction = np.clip(correction, -np.linalg.norm(projected), np.linalg.norm(projected))
        projected += normal * correction
    return projected


def jerk_step(rate, acceleration, requested, elapsed, accel_limit, jerk_limit):
    """In-place scalar or vector jerk shaping used by live control and tuning."""
    neutral_or_reversed = (requested == 0.) | (requested * rate < 0.)
    rate[neutral_or_reversed] = acceleration[neutral_or_reversed] = 0.
    error = requested - rate
    target_acc = np.sign(error) * np.minimum(accel_limit, np.sqrt(2 * jerk_limit * abs(error)))
    acceleration += np.clip(target_acc - acceleration, -jerk_limit * elapsed, jerk_limit * elapsed)
    change = acceleration * elapsed
    reached = (change * error > 0.) & (abs(change) >= abs(error))
    rate += change
    rate[reached] = requested[reached]
    acceleration[reached] = 0.
    rate[requested == 0.] = acceleration[requested == 0.] = 0.


class JerkRamp:
    """Acceleration/jerk-limited nonzero input, immediate neutral/reversal stop."""
    def __init__(self, acceleration=5., jerk=30.):
        self.rate = np.zeros(4)
        self.acceleration = np.zeros(4)
        self.accel_limit, self.jerk_limit = acceleration, jerk

    def update(self, command, elapsed):
        if command is None:
            self.rate.fill(0.)
            self.acceleration.fill(0.)
            return None
        requested = np.r_[command[0], command[1]]
        jerk_step(self.rate, self.acceleration, requested, elapsed, self.accel_limit, self.jerk_limit)
        return self.rate[:3].copy(), float(self.rate[3])


class JogTransport:
    """Bounded simulated delay, random loss, and conservative input prediction."""
    def __init__(self, delay=0., dropout=0., lead=0., seed=596):
        self.delay, self.dropout, self.lead = delay, dropout, lead
        self.rng = np.random.default_rng(seed)
        self.queue = deque(maxlen=128)
        self.previous = self.latest = None

    def clear(self):
        self.queue.clear()
        self.previous = self.latest = None

    def exchange(self, command, now):
        axes = np.zeros(4) if command is None else np.r_[command[0], command[1]]
        if self.rng.random() >= self.dropout:
            self.queue.append((now, axes))
        while self.queue and self.queue[0][0] + self.delay <= now:
            self.previous, self.latest = self.latest, self.queue.popleft()
        if self.latest is None or now - self.latest[0] > .15:
            return None
        stamp, axes = self.latest
        adjusted = axes.copy()
        if self.previous is not None and self.lead > 0. and stamp > self.previous[0]:
            before = self.previous[1]
            trend = (axes - before) / (stamp - self.previous[0])
            safe = (axes * before > 0.) & (abs(axes) >= abs(before))
            adjustment = np.clip(trend * min(self.lead, max(0., now - stamp)), -.15, .15)
            adjusted[safe] += adjustment[safe]
        adjusted = np.clip(adjusted, -1., 1.)
        return (adjusted[:3], float(adjusted[3])) if adjusted.any() else None


def segment_distance(a, b, c, d):
    """Minimum distance between two finite centerline segments."""
    u, v, w = b - a, d - c, a - c
    uu, vv = u @ u, v @ v
    uv, uw, vw = u @ v, u @ w, v @ w
    denominator = uu * vv - uv * uv
    s = np.clip((uv * vw - vv * uw) / denominator, 0., 1.) if denominator > 1e-12 else 0.
    t = np.clip((uv * s + vw) / max(vv, 1e-12), 0., 1.)
    s = np.clip((uv * t - uw) / max(uu, 1e-12), 0., 1.)
    return np.linalg.norm(w + s * u - t * v)


def self_penetration(arm, q):
    return capsule_penetration(arm.forward(q)[0])


def capsule_penetration(links):
    links = links[1:, :3, 3]
    # Conservative nonadjacent limb capsules, excluding nearby joint housings.
    radius = (.04, .045, .035, .03, .025)
    return np.array([max(0., radius[i] + radius[j] - segment_distance(*links[i:i+2], *links[j:j+2]))
                     for i in range(5) for j in range(i+3, 5)])


def predictive_goal(arm, start, goal, fixture=None):
    """Look ahead three jog increments using contact envelopes and self capsules."""
    delta = goal - start
    if not delta.any():
        return goal
    def penetration_at(q):
        links, point, attitude, _ = arm.forward(q)
        return np.r_[clearances_at(links, point, attitude, fixture), capsule_penetration(links)]

    initial = penetration_at(start)
    # Sample the real segment before the short projected braking horizon.
    steps = max(4, int(np.ceil(np.max(abs(delta)) / np.deg2rad(.5))))
    previous = 0.
    for factor in np.r_[np.linspace(0., 1., steps + 1)[1:], 1.5, 2., 3.]:
        candidate = arm.bound(start + factor * delta)
        penetration = penetration_at(candidate)
        if np.any(penetration > initial + 1e-6):
            fraction = previous if factor <= 1. else min(1., factor / 3.)
            return arm.bound(start + fraction * delta)
        initial, previous = penetration, factor
    return goal
