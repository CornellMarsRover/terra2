"""Simulated moteus q/d-current telemetry and current-residual haptics.

Angles and torques are in joint coordinates. Currents use a provisional
output torque / q-current coefficient, to be measured with the x1 installed.
"""

import asyncio
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np


JOINTS = ("Base", "Shoulder", "Elbow", "Rotate 1", "Wrist", "Rotate 2")
MOTORS = ("EC-42 (100:1)", "AKH70-48", "AK80-64", "AK60-39 V3", "AK60-39 V3", "AK45-36")
BASE_REDUCTION = 100.
# The winding and gearbox efficiency are pending identification and measurement.
BASE_MOTOR_KT = .05  # Nm/A, provisional motor-shaft coefficient
BASE_GEAR_EFFICIENCY = .8
# Other coefficients are manufacturer nominal output values (elbow 48 Nm / 7 A).
# Current convention, sign and gearbox losses require calibration.
DEFAULT_KT = (BASE_MOTOR_KT * BASE_REDUCTION * BASE_GEAR_EFFICIENCY,
              8.8123, 48. / 7., 3.4616, 3.4616, 3.9790)
CURRENT_MAX_AGE = .15


@dataclass
class CurrentConfig:
    # URDF has visual geometry only. Link masses, COM fractions and inertia
    # below are adjustable simulation assumptions, including mounted motors.
    kt: tuple = DEFAULT_KT
    masses: tuple = (1.4, 2.4, 1.1, 1.2, .65, .45)
    com_fraction: tuple = (.5, .5, .5, .5, .5, .5)
    inertia: tuple = (.25, .65, .24, .025, .035, .008)
    drag: tuple = (.7, .9, .6, .2, .2, .1)
    sign: tuple = (1., 1., 1., 1., 1., 1.)
    deadband_a: tuple = (.15, .15, .15, .12, .12, .12)
    full_scale_a: tuple = (1.6, 1.6, 1.6, 1., 1., 1.)

    @classmethod
    def load(cls, path=None):
        config = cls(**json.loads(Path(path).read_text(encoding="utf8"))) if path else cls()
        for key, values in vars(config).items():
            array = np.asarray(values, float)
            if array.shape != (6,) or not np.isfinite(array).all():
                raise ValueError(f"{key} requires six finite values in joint order")
            setattr(config, key, array)
        if (np.any(config.kt <= 0.) or np.any(config.masses < 0.) or np.any(config.inertia < 0.)
                or np.any(config.drag < 0.) or np.any(abs(config.sign) != 1.)
                or np.any((config.com_fraction < 0.) | (config.com_fraction > 1.))
                or np.any(config.deadband_a < 0.) or np.any(config.full_scale_a <= config.deadband_a)):
            raise ValueError("Invalid current model coefficients or haptic thresholds")
        return config


@dataclass
class MotorCurrents:
    stamp: float
    iq: np.ndarray
    id: np.ndarray
    expected_iq: np.ndarray

    def valid(self, now):
        return (0. <= now - self.stamp <= CURRENT_MAX_AGE
                and all(np.shape(value) == (6,) and np.isfinite(value).all()
                        for value in (self.iq, self.id, self.expected_iq)))

    @property
    def residual(self):
        return self.iq - self.expected_iq


class CurrentModel:
    """Approximate free-motion torque plus a virtual compliant contact reaction."""

    def __init__(self, arm, config=None, actuator=None):
        self.arm = arm
        self.config = config or CurrentConfig.load()
        self.previous = None
        self.velocity = np.zeros(6)
        self.contact = np.zeros(6)
        self.contact_until = -np.inf
        self.dynamics = self.electrical = self.nominal_electrical = None
        self.torque_feedforward = np.zeros(6)
        if actuator is not None:
            from arm_sim_dynamics import ElectricalPlant, RigidDynamics

            self.dynamics = RigidDynamics(arm, self.config, actuator)
            self.electrical = ElectricalPlant(self.config, actuator)
            self.nominal_electrical = ElectricalPlant(self.config, actuator)

    def expected_torque(self, q, velocity, acceleration):
        c = self.config
        if self.dynamics is not None:
            return self.dynamics.torque(q, velocity, acceleration)
        pivots, rotations, point, _, jacobian = self.arm.kinematics(q)
        ends = np.vstack((pivots[1:], point + rotations[-1] @ np.array([.08, 0., 0.])))
        centers = pivots + np.asarray(c.com_fraction)[:, None] * (ends - pivots)
        axes = jacobian[3:].T
        gravity = np.zeros(6)
        for joint in range(6):
            lever = centers[joint:] - pivots[joint]
            gravity[joint] = np.cross(lever, np.asarray(c.masses)[joint:, None] * [0., 0., 9.81]).sum(axis=0) @ axes[joint]
        return gravity + c.drag * velocity + c.inertia * acceleration

    def reaction(self, q, requested=None, blocked=False, clipped=None, now=0.):
        # Use the actual rejected joint displacement. This is a virtual
        # spring, with no change to the kinematic collision solver.
        torque = np.zeros(6)
        if blocked and requested is not None:
            error = np.clip(np.asarray(requested) - q, -.04, .04)
            torque = np.asarray([85., 280., 200., 65., 90., 65.]) * error
            # Model a small breakaway/contact preload even for a clutch-sized jog.
            jacobian = self.arm.kinematics(q)[-1]
            linear, angular = np.split(jacobian @ error, 2)
            length, angle = np.linalg.norm(linear), np.linalg.norm(angular)
            if length > max(.0000001, .10 * angle):
                torque += jacobian[:3].T @ (6. * linear / length)
            elif angle > 1e-6:
                torque += jacobian[3:].T @ (1.2 * angular / angle)
        if clipped is not None:
            displacement = np.asarray(clipped, float)
            length = np.linalg.norm(displacement)
            if length > 1e-8:
                force = displacement / length * min(28., 5. + 2200. * length)
                torque += self.arm.kinematics(q)[-1][:3].T @ force
        # Repeated contact attempts refresh the load; a clear jog cancels it.
        self.contact = torque
        self.contact_until = now + .12

    def sample(self, now, q, button_travel=0., *, key_turn=0.):
        c = self.config
        acceleration = np.zeros(6)
        dt = 1. / 30
        if self.previous is not None:
            stamp, old_q = self.previous
            dt = now - stamp
            if dt > 1e-6:
                # Clamp the acceleration proxy for discontinuous keyboard/FK commands.
                next_velocity = np.clip((q - old_q) / dt, -2.5, 2.5)
                acceleration = np.clip((next_velocity - self.velocity) / dt, -12., 12.)
                self.velocity = next_velocity
        self.previous = now, q.copy()
        self.torque_feedforward = self.expected_torque(q, self.velocity, acceleration)
        expected = self.torque_feedforward / c.kt * c.sign
        torque = self.contact.copy() if now < self.contact_until else np.zeros(6)
        if button_travel > 0. or key_turn:
            jacobian = self.arm.kinematics(q)[-1]
            # A 10 mm button spring reaches 12 N. A seated key has a
            # provisional 1.2 Nm turning resistance.
            torque += jacobian.T @ np.array([1200. * button_travel, 0., 0., 1.2 * key_turn, 0., 0.])
        actual = expected + torque / c.kt * c.sign
        if self.electrical is not None:
            actual = self.electrical.step(actual, self.velocity * c.sign, dt).iq
            expected = self.nominal_electrical.step(expected, self.velocity * c.sign, dt).iq
        return MotorCurrents(now, actual, np.zeros(6), expected)


class CurrentHaptics:
    """Convert normal-motion-subtracted current to low/high-frequency rumble."""

    def __init__(self, config, gain=1.):
        self.config = config
        self.gain = gain
        self.level = np.zeros(2)
        self.last = None

    def update(self, sample, now, enabled=True):
        if not enabled or sample is None or not sample.valid(now):
            self.level[:] = 0.
            self.last = None
            return 0., 0.
        c = self.config
        residual = abs(sample.residual)
        scaled = np.clip((residual - c.deadband_a) / (c.full_scale_a - c.deadband_a), 0., 1.)
        # DS4's large (low-frequency) motor conveys proximal load; small
        # (high-frequency) motor conveys distal load. Use max, not a sum.
        target = np.clip(self.gain * np.array([max(scaled[:3]), max(scaled[3:])]), 0., 1.)
        dt = 1. / 60 if self.last is None else max(0., min(.15, now - self.last))
        self.last = now
        tau = np.where(target > self.level, .035, .080)
        self.level += (target - self.level) * (1. - np.exp(-dt / tau))
        self.level[self.level < .015] = 0.
        return tuple(map(float, self.level))


async def query_moteus_currents(controllers, transport, moteus, timeout=.08):
    """Read q/d current and fault on an existing transport, without motor commands.

    Controllers must be ordered J1..J6. Call in the existing CAN owner/event
    loop. Missing/faulted/nonfinite replies invalidate the whole sample.
    """
    fields = {moteus.Register.Q_CURRENT: moteus.F32,
              moteus.Register.D_CURRENT: moteus.F32,
              moteus.Register.FAULT: moteus.INT8}
    controllers = tuple(controllers)
    if len(controllers) != 6 or len({controller.id for controller in controllers}) != 6:
        raise ValueError("Expected six distinct moteus controllers in joint order")
    commands = [controller.make_custom_query(fields) for controller in controllers]
    try:
        results = await asyncio.wait_for(transport.cycle(commands), timeout)
    except (TimeoutError, OSError):
        return None
    by_id = {result.id: result.values for result in results}
    iq, id_ = [], []
    for controller in controllers:
        values = by_id.get(controller.id, {})
        if values.get(moteus.Register.FAULT) != 0:
            return None
        iq.append(values.get(moteus.Register.Q_CURRENT, np.nan))
        id_.append(values.get(moteus.Register.D_CURRENT, np.nan))
    currents = np.array([iq, id_], dtype=float)
    return currents if currents.shape == (2, 6) and np.isfinite(currents).all() else None
