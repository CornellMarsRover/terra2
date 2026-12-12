"""Regression coverage for timestamped state fusion and controller calibration."""

import tempfile
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from collections import deque

import numpy as np

from arm_sim_camera import ArmCamera
from arm_sim_current import CurrentConfig, MotorCurrents
from arm_sim_dynamics import ActuatorConfig, RigidDynamics
from arm_sim_estimator import JointEKF, landmark_observation
from arm_sim_model import Arm0596
from arm_sim_observer import DisturbanceObserver, ControlTuning
from arm_sim_tuning import tune


class EstimatorTests(unittest.TestCase):
    def test_late_encoder_replay_and_dropout(self):
        rng = np.random.default_rng(596)
        filt = JointEKF(0., np.zeros(6), np.zeros(6), output_sigma=.001)
        samples = deque()
        delayed = np.zeros(6)
        raw, filtered = [], []
        for i in range(1, 401):
            t = i / 60.
            q = .25 * np.sin(t * np.array([.7, .9, 1.2, .8, 1., .6]))
            flex = .006 * np.sin(t * np.array([1., .8, .9, .7, 1.1, .6]))
            motor = q + flex + rng.normal(0., .00025, 6)
            filt.advance(t, motor, .8 * flex)
            if rng.random() > .08:
                samples.append((t, q + rng.normal(0., .001, 6)))
            while samples and samples[0][0] + .06 <= t:
                stamp, delayed = samples.popleft()
                filt.output(stamp, delayed)
            if i > 30:
                raw.append(np.linalg.norm(q - delayed))
                filtered.append(np.linalg.norm(q - filt.position))
        self.assertLess(np.linalg.norm(filtered), .25 * np.linalg.norm(raw))
        self.assertTrue(np.all(filt.sigma > 0.))
        self.assertGreater(np.linalg.eigvalsh(filt.frames[-1].covariance).min(), 0.)
        self.assertFalse(filt.output(0., np.zeros(6)))
        filt.advance(10., motor, flex)
        self.assertTrue(np.isfinite(filt.position).all())

    def test_bad_samples_do_not_poison_future_updates(self):
        zero = np.zeros(6)
        filt = JointEKF(0., zero, zero)
        filt.advance(.02, zero, [np.nan] * 6)
        self.assertEqual(filt.stamp, 0.)
        filt.advance(.02, zero, zero)
        self.assertFalse(filt.output(np.nan, zero))
        self.assertFalse(filt.output(1., zero))
        self.assertFalse(filt.output(.02, zero[:5]))
        self.assertTrue(filt.output(.02, zero))
        model = lambda q: (q[:3], np.eye(6)[:3])
        self.assertFalse(filt.camera(1., zero[:3], model))
        self.assertFalse(filt.camera(.02, zero[:3], model, 0.))
        self.assertTrue(filt.camera(.02, zero[:3], model))
        self.assertTrue(np.isfinite(filt.sigma).all())

    def test_calibrated_camera_corrects_and_rejects_outliers(self):
        arm, camera = Arm0596(), ArmCamera((0., 0., 0.), (0., 0., 0.))
        q = np.array([.3, .2, -.5, .3, -.6, .25])
        link = arm.links.index("wrist_flange")
        world = {1: np.array([.7, .1, .65]), 2: np.array([.7, .25, .8])}
        lens, frame = camera.pose(arm.forward(q)[0][link])
        detections = [(tag, ((center - lens) @ frame)[[1, 2, 0]] * [-1., -1., 1.], .1)
                      for tag, center in world.items()]
        observed, model, sigma = landmark_observation(arm, camera, link, world, detections)
        initial = q + [.006, .004, 0., 0., 0., 0.]
        filt = JointEKF(0., initial, initial)
        error_before = np.linalg.norm(model(filt.position)[0] - observed)
        filt.camera(0., observed, model, sigma)
        error_after = np.linalg.norm(model(filt.position)[0] - observed)
        self.assertLess(error_after, error_before)
        filt.advance(.02, initial, np.zeros(6))
        before = filt.position
        filt.camera(.02, observed + 1., model, sigma)
        np.testing.assert_allclose(filt.position, before, atol=1e-12)

    def test_disturbance_baseline_learns_only_unloaded(self):
        observer = DisturbanceObserver(ControlTuning(bias_time_s=.5))
        zero = np.zeros(6)
        for i in range(180):
            t = i / 30.
            sample = MotorCurrents(t, np.full(6, .3), zero, zero)
            corrected = observer.update(sample, t, unloaded=True)
        self.assertLess(np.max(abs(corrected.residual)), .02)
        bias = observer.bias.copy()
        for i in range(180, 190):
            t = i / 30.
            corrected = observer.update(MotorCurrents(t, np.full(6, 2.), zero, zero), t)
        np.testing.assert_allclose(observer.bias, bias)
        self.assertGreater(corrected.residual.min(), 1.6)
        self.assertIsNone(observer.update(sample, 9.))

    def test_reproducible_tuning_and_validation(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "profile.json"
            with redirect_stdout(StringIO()):
                result = tune(path, 596, trials=128, candidates=32)
                copy = path.read_bytes()
                repeated = tune(path, 596, trials=128, candidates=32)
            self.assertEqual(result, repeated)
            self.assertEqual(copy, path.read_bytes())
            self.assertLessEqual(result["validation"]["loss"], result["baseline"]["loss"])
            self.assertIsInstance(ControlTuning.load(path), ControlTuning)

    def test_recursive_inverse_dynamics_matches_mass_matrix_derivatives(self):
        model = RigidDynamics(Arm0596(), CurrentConfig.load(), ActuatorConfig.load())
        rng = np.random.default_rng(596)
        for _ in range(5):
            q, v, a = rng.uniform(-1., 1., (3, 6))
            mass, gravity = model.matrices(q)
            derivative = np.array([(model.matrices(q + axis * 1e-4)[0] - model.matrices(q - axis * 1e-4)[0]) / 2e-4
                                   for axis in np.eye(6)])
            coriolis = np.einsum("i,ijk,k->j", v, derivative, v) - .5 * np.einsum("j,ijk,k->i", v, derivative, v)
            reference = mass @ a + gravity + coriolis + model.current.drag * v + model.actuator.coulomb * np.tanh(v / .025)
            np.testing.assert_allclose(model.torque(q, v, a), reference, atol=1e-6)


if __name__ == "__main__":
    unittest.main()
