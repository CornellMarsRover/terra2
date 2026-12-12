"""Fixed-lag joint EKF using motor encoders, MA600 and calibrated landmarks."""

from dataclasses import dataclass, field

import numpy as np


JOINTS = 6
STATE = 18
POSITION = np.s_[:6]
VELOCITY = np.s_[6:12]
DEFLECTION = np.s_[12:]
I6 = np.eye(JOINTS)
I18 = np.eye(STATE)
COVARIANCE_DIAGONAL = np.diag_indices(STATE)
PROCESS_VARIANCE_RATE = np.repeat([.00022**2, .025**2, .00035**2], JOINTS) * 60.
MOTOR_H = np.hstack((I6, np.zeros((6, 6)), I6))
OUTPUT_H = np.hstack((I6, np.zeros((6, 12))))


@dataclass
class Measurement:
    kind: str
    value: np.ndarray
    variance: np.ndarray
    model: object = None


@dataclass
class Frame:
    stamp: float
    rate: np.ndarray
    flex: np.ndarray
    measurements: list = field(default_factory=list)
    x: np.ndarray = None
    covariance: np.ndarray = None


class JointEKF:
    """Position, velocity and motor-minus-output deflection; replay late samples."""

    def __init__(self, stamp, position, motor, *, output_sigma=.001, lag=.35):
        position, motor = np.asarray(position, float), np.asarray(motor, float)
        x = np.r_[position, np.zeros(6), motor - position]
        covariance = np.diag(np.repeat([.004**2, .15**2, .008**2], 6))
        self.frames = [Frame(stamp, np.zeros(6), np.zeros(6), x=x, covariance=covariance)]
        self.last_motor = motor.copy()
        self.last_command = motor.copy()
        self.lag = lag
        self.output_sigma = max(float(output_sigma), .0002)
        self.base_stamp = stamp
        self.base_x, self.base_covariance = x.copy(), covariance.copy()
        self.last_output = -np.inf
        self.last_camera = -np.inf

    @property
    def stamp(self):
        return self.frames[-1].stamp

    @property
    def position(self):
        return self.frames[-1].x[POSITION].copy()

    @property
    def velocity(self):
        return self.frames[-1].x[VELOCITY].copy()

    @property
    def deflection(self):
        return self.frames[-1].x[DEFLECTION].copy()

    def position_at(self, stamp):
        frame = min(self.frames, key=lambda item: abs(item.stamp - stamp))
        return frame.x[POSITION].copy() if abs(frame.stamp - stamp) <= .025 else None

    @property
    def sigma(self):
        return np.sqrt(np.maximum(0., self.frames[-1].covariance.diagonal()[POSITION]))

    @staticmethod
    def predict(x, covariance, dt, rate, flex):
        if dt <= 0.:
            return x.copy(), covariance.copy()
        a, b = 1. - np.exp(-dt / .12), 1. - np.exp(-dt / .045)
        change = a * (flex - x[DEFLECTION])
        velocity = (1. - b) * x[VELOCITY] + b * (rate - change / dt)
        result = np.empty_like(x)
        result[POSITION] = x[POSITION] + .5 * dt * (x[VELOCITY] + velocity)
        result[VELOCITY] = velocity
        result[DEFLECTION] = x[DEFLECTION] + change
        f = I18.copy()
        f[POSITION, VELOCITY] = I6 * (.5 * dt * (2. - b))
        f[POSITION, DEFLECTION] = I6 * (.5 * b * a)
        f[VELOCITY, VELOCITY] = I6 * (1. - b)
        f[VELOCITY, DEFLECTION] = I6 * (b * a / dt)
        f[DEFLECTION, DEFLECTION] = I6 * (1. - a)
        # Process uncertainty accounts for unmodelled gear play and acceleration.
        predicted = f @ covariance @ f.T
        predicted[COVARIANCE_DIAGONAL] += PROCESS_VARIANCE_RATE * dt
        return result, predicted

    @staticmethod
    def correct(x, covariance, measurement):
        if measurement.kind == "motor":
            h, prediction = MOTOR_H, MOTOR_H @ x
        elif measurement.kind == "output":
            h, prediction = OUTPUT_H, x[POSITION]
        else:
            prediction, jacobian = measurement.model(x[POSITION])
            h = np.zeros((prediction.size, STATE))
            h[:, POSITION] = jacobian
        residual = measurement.value - prediction
        if measurement.kind in ("motor", "output"):
            residual = (residual + np.pi) % (2 * np.pi) - np.pi
        variance = measurement.variance
        cross = covariance @ h.T
        innovation = h @ cross
        innovation.flat[::residual.size + 1] += variance
        if measurement.kind == "camera":
            # Include the residual in the solve only for observations that need a gate.
            solved = np.linalg.solve(innovation, np.column_stack((residual, cross.T)))
            if residual @ solved[:, 0] > 16.3 * max(1, residual.size / 3):
                return x, covariance
            gain = solved[:, 1:].T
        else:
            gain = np.linalg.solve(innovation, cross.T).T
        x = x + gain @ residual
        remaining = I18 - gain @ h
        covariance = remaining @ covariance @ remaining.T + (gain * variance) @ gain.T
        return x, (covariance + covariance.T) * .5

    def _replay(self, index):
        if index:
            previous = self.frames[index - 1]
            stamp, x, covariance = previous.stamp, previous.x, previous.covariance
        else:
            stamp, x, covariance = self.base_stamp, self.base_x, self.base_covariance
        for frame in self.frames[index:]:
            x, covariance = self.predict(x, covariance, frame.stamp - stamp, frame.rate, frame.flex)
            for observation in frame.measurements:
                x, covariance = self.correct(x, covariance, observation)
            frame.x, frame.covariance, stamp = x, covariance, frame.stamp

    def advance(self, stamp, motor, flex, command=None):
        dt = stamp - self.frames[-1].stamp
        motor, flex = np.asarray(motor, float), np.asarray(flex, float)
        commanded = motor if command is None else np.asarray(command, float)
        if (not np.isfinite(stamp) or dt <= 0. or
                any(v.shape != (JOINTS,) or not np.isfinite(v).all() for v in (motor, flex, commanded))):
            return
        if dt > 1.:
            # Recover after a long scheduling pause instead of extrapolating through it.
            self.__init__(stamp, motor - self.deflection, motor,
                          output_sigma=self.output_sigma, lag=self.lag)
            return
        rate = np.clip((.8 * (motor - self.last_motor) + .2 * (commanded - self.last_command)) / dt, -3., 3.)
        self.last_motor = motor.copy()
        self.last_command = commanded.copy()
        flex = np.clip(flex, -.04, .04)
        observation = Measurement("motor", motor.copy(), np.full(6, .00035**2))
        self.frames.append(Frame(stamp, rate, flex, [observation]))
        self._replay(len(self.frames) - 1)
        while len(self.frames) > 2 and stamp - self.frames[1].stamp > self.lag:
            frame = self.frames.pop(0)
            self.base_stamp, self.base_x, self.base_covariance = frame.stamp, frame.x, frame.covariance

    def _insert(self, stamp, observation):
        if stamp < self.frames[0].stamp - .009 or stamp > self.frames[-1].stamp + .009:
            return False
        index = min(range(len(self.frames)), key=lambda i: abs(self.frames[i].stamp - stamp))
        if abs(self.frames[index].stamp - stamp) > .025:
            return False
        self.frames[index].measurements.append(observation)
        self._replay(index)
        return True

    def output(self, stamp, position):
        position = np.asarray(position, float)
        if (not np.isfinite(stamp) or stamp <= self.last_output or
                position.shape != (JOINTS,) or not np.isfinite(position).all()):
            return False
        accepted = self._insert(stamp, Measurement("output", position.copy(),
                                                   np.full(JOINTS, self.output_sigma**2)))
        if accepted:
            self.last_output = stamp
        return accepted

    def camera(self, stamp, optical, model, sigma=.002):
        optical = np.asarray(optical, float)
        if (not np.isfinite(stamp) or stamp <= self.last_camera or not np.isfinite(sigma) or sigma <= 0. or
                optical.ndim != 1 or not optical.size or optical.size % 3 or not np.isfinite(optical).all()):
            return False
        accepted = self._insert(stamp, Measurement("camera", optical.copy(),
                                                   np.full(optical.size, sigma**2), model))
        if accepted:
            self.last_camera = stamp
        return accepted


def landmark_observation(arm, camera, camera_link, landmarks, detections):
    """Raw camera-optical PnP positions vs independently configured fixed landmarks."""
    pairs = [(landmarks[tag], optical, error) for tag, optical, error in detections if tag in landmarks]
    if not pairs:
        return None
    centers = np.array([item[0] for item in pairs])
    observed = np.concatenate([item[1] for item in pairs])
    sigma = max(.0015, max(item[2] for item in pairs) * .004)

    def projection(q):
        lens, frame = camera.pose(arm.forward(q)[0][camera_link])
        camera_coordinates = (centers - lens) @ frame
        return (camera_coordinates[:, [1, 2, 0]] * [-1., -1., 1.]).ravel()

    def model(q):
        estimate = projection(q)
        step = 1e-5
        derivatives = np.column_stack([(projection(q + axis * step) - estimate) / step for axis in I6])
        return estimate, derivatives

    return observed, model, sigma
