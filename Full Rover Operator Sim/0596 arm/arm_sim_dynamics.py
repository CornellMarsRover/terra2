"""Rigid-body feedforward and provisional x1/actuator plant for the arm simulator."""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np


@dataclass
class ActuatorConfig:
    # Per-joint values are provisional and configurable. Winding resistance/
    # inductance use a q-axis convention, all inertias are output-referred.
    ratios: tuple = (100., 48., 64., 39., 39., 36.)
    efficiency: tuple = (.8, .8, .8, .8, .8, .8)
    resistance: tuple = (.5, .28, .25, .30, .30, .40)
    inductance: tuple = (.0003, .00018, .00018, .00016, .00016, .00015)
    current_limit: tuple = (10., 12., 12., 10., 10., 8.)
    link_inertia: tuple = (.01, .055, .02, .018, .005, .002)
    coulomb: tuple = (.3, .5, .4, .15, .15, .10)
    backlash_deg: tuple = (.10, 0., .12, .16, .16, .12)
    stiffness: tuple = (800., 1800., 1400., 600., 500., 450.)
    thermal_capacity: tuple = (90., 145., 130., 75., 75., 50.)
    thermal_resistance: tuple = (3., 2., 2., 3., 3., 4.)
    driver_resistance: tuple = (.018, .018, .018, .018, .018, .018)
    driver_thermal_capacity: tuple = (25., 25., 25., 25., 25., 25.)
    driver_thermal_resistance: tuple = (5., 5., 5., 5., 5., 5.)
    supply_v: float = 24.
    bus_resistance: float = .08
    ambient_c: float = 25.
    derate_c: float = 75.
    shutdown_c: float = 100.

    @classmethod
    def load(cls, path=None):
        c = cls(**json.loads(Path(path).read_text(encoding="utf8"))) if path else cls()
        for name, value in vars(c).items():
            array = np.asarray(value, float)
            if not np.isfinite(array).all() or array.shape not in ((), (6,)):
                raise ValueError(f"Invalid actuator parameter {name}")
            if isinstance(getattr(cls(), name), tuple):
                if array.shape != (6,) or np.any(array < 0.):
                    raise ValueError(f"{name} must contain six nonnegative values")
                setattr(c, name, array)
            elif array.shape != ():
                raise ValueError(f"{name} must be a scalar")
        positive = (c.ratios, c.efficiency, c.resistance, c.inductance, c.current_limit,
                    c.stiffness, c.thermal_capacity, c.thermal_resistance,
                    c.driver_thermal_capacity, c.driver_thermal_resistance)
        if (any(np.any(x <= 0.) for x in positive) or np.any(c.efficiency > 1.)
                or np.any(c.backlash_deg > 10.) or c.supply_v <= 0 or c.bus_resistance < 0
                or not c.ambient_c < c.derate_c < c.shutdown_c):
            raise ValueError("Invalid actuator model ranges")
        return c


def cross3(a, b):
    """Cross product for two length-three vectors in the recursive hot path."""
    return np.array([a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]])


def mass_geometry(arm, q, com_fraction):
    pivots, rotations, point, _, jacobian = arm.kinematics(q)
    ends = np.vstack((pivots[1:], point + rotations[-1] @ np.array([.08, 0., 0.])))
    return pivots, jacobian[3:].T, np.asarray(com_fraction)[:, None] * (ends - pivots)


class RigidDynamics:
    def __init__(self, arm, current, actuator):
        self.arm, self.current, self.actuator = arm, current, actuator

    def matrices(self, q):
        c = self.current
        pivots, axes, offsets = mass_geometry(self.arm, q, c.com_fraction)
        centers = pivots + offsets
        mass = np.diag(c.inertia.copy())
        gravity = np.zeros(6)
        for link in range(6):
            linear = np.cross(axes[:link + 1], centers[link] - pivots[:link + 1]).T
            angular = axes[:link + 1].T
            sl = np.s_[:link + 1, :link + 1]
            mass[sl] += c.masses[link] * (linear.T @ linear)
            mass[sl] += self.actuator.link_inertia[link] * (angular.T @ angular)
            gravity[:link + 1] += linear.T @ [0., 0., c.masses[link] * 9.81]
        return mass, gravity

    def torque(self, q, velocity, acceleration):
        """Recursive Newton-Euler inverse dynamics for point masses and isotropic inertias."""
        c = self.current
        pivots, axes, offsets = mass_geometry(self.arm, q, c.com_fraction)
        omega, alpha, pivot_acceleration = np.zeros(3), np.zeros(3), np.array([0., 0., 9.81])
        forces, moments = np.empty((6, 3)), np.empty((6, 3))
        for i, axis in enumerate(axes):
            if i:
                lever = pivots[i] - pivots[i - 1]
                pivot_acceleration += cross3(alpha, lever) + cross3(omega, cross3(omega, lever))
            joint_velocity = axis * velocity[i]
            alpha += axis * acceleration[i] + cross3(omega, joint_velocity)
            omega += joint_velocity
            center = offsets[i]
            linear_acc = pivot_acceleration + cross3(alpha, center) + cross3(omega, cross3(omega, center))
            forces[i] = c.masses[i] * linear_acc
            moments[i] = self.actuator.link_inertia[i] * alpha + cross3(center, forces[i])
        torque = np.empty(6)
        for i in range(5, -1, -1):
            torque[i] = axes[i] @ moments[i]
            if i:
                moments[i - 1] += moments[i] + cross3(pivots[i] - pivots[i - 1], forces[i])
                forces[i - 1] += forces[i]
        return (torque + c.inertia * acceleration + c.drag * velocity
                + self.actuator.coulomb * np.tanh(velocity / .025))


@dataclass(frozen=True)
class ElectricalState:
    bus_v: float
    bus_a: float
    iq: np.ndarray
    motor_c: np.ndarray
    driver_c: np.ndarray
    capacity: np.ndarray


class ElectricalPlant:
    """Averaged FOC current loop, shared source impedance and two thermal nodes."""

    def __init__(self, current, actuator):
        self.c = actuator
        self.kt = np.asarray(current.kt) / (actuator.ratios * actuator.efficiency)
        self.iq = np.zeros(6)
        self.motor_c = np.full(6, actuator.ambient_c)
        self.driver_c = self.motor_c.copy()
        self.bus_v = actuator.supply_v
        self.state = ElectricalState(self.bus_v, 0., self.iq.copy(), self.motor_c.copy(),
                                     self.driver_c.copy(), np.ones(6))

    def step(self, demanded, velocity, dt):
        c = self.c
        dt = max(.0001, min(.15, dt))
        hottest = np.maximum(self.motor_c, self.driver_c)
        thermal = np.clip((c.shutdown_c - hottest) / (c.shutdown_c - c.derate_c), 0., 1.)
        limit = c.current_limit * thermal
        target = np.clip(demanded, -limit, limit)
        emf = self.kt * velocity * c.ratios
        resistance = c.resistance * (1. + .0039 * (self.motor_c - 25.))
        resistance = np.maximum(resistance, c.resistance * .5)
        decay = np.exp(-resistance * dt / c.inductance)
        # Analytical RL solution over the tick with constant applied voltage;
        # compute the voltage that would reach the requested current.
        desired_v = emf + resistance * (target - self.iq * decay) / np.maximum(1. - decay, 1e-9)
        voltage = np.clip(desired_v, -self.bus_v, self.bus_v)
        equilibrium = (voltage - emf) / resistance
        self.iq = np.clip(equilibrium + (self.iq - equilibrium) * decay, -limit, limit)
        power = np.maximum(voltage * self.iq, 0.) + c.driver_resistance * self.iq**2
        bus_a = float(power.sum() / max(self.bus_v, .1))
        self.bus_v = max(.1, c.supply_v - c.bus_resistance * bus_a)
        self.motor_c += dt * (resistance * self.iq**2 - (self.motor_c - c.ambient_c) / c.thermal_resistance) / c.thermal_capacity
        self.driver_c += dt * (c.driver_resistance * self.iq**2 - (self.driver_c - c.ambient_c) / c.driver_thermal_resistance) / c.driver_thermal_capacity
        # Capacity reflects current tracking plus thermal/voltage derating;
        # a quiet joint remains at full capacity when not derated.
        demand = abs(demanded)
        tracking = np.where(demand > .1, np.minimum(1., abs(self.iq) / np.maximum(demand, .1)), 1.)
        tracking = np.where(self.iq * demanded < 0., 0., tracking)
        capacity = np.minimum(thermal, tracking)
        self.state = ElectricalState(float(self.bus_v), bus_a, self.iq.copy(),
                                     self.motor_c.copy(), self.driver_c.copy(), capacity)
        return self.state


class Transmission:
    """Quasistatic output compliance and play in motor-referred joint coordinates."""

    def __init__(self, actuator):
        self.half_gap = np.deg2rad(actuator.backlash_deg) / 2
        self.stiffness = actuator.stiffness
        self.load = np.zeros(6)

    def update_load(self, torque):
        # The load estimate is noisy and applied at a slower rate than motor commutation.
        self.load += .25 * (np.asarray(torque, float) - self.load)

    def output(self, motor, previous):
        flex = np.clip(self.load / self.stiffness, -.04, .04)
        center = motor - flex
        result = np.clip(previous, center - self.half_gap, center + self.half_gap)
        # Existing shoulder loading and backlash implementation remains authoritative.
        return result
