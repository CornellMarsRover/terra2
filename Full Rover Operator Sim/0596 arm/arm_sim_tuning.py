"""Deterministic, vectorized pressure-approach gain selection with held-out trials."""

from dataclasses import asdict
import json

import numpy as np

from arm_sim_observer import ControlTuning
from arm_sim_advanced_control import jerk_step, clutch_scale, admittance_release


def scenarios(seed, count):
    rng = np.random.default_rng(seed)
    return dict(distance=rng.uniform(.045, .13, count),
                stiffness=rng.uniform(500., 1800., count),
                target=rng.uniform(4., 9., count),
                bias=rng.normal(0., 1.2, count),
                noise=rng.normal(0., .65, (180, count)),
                delay=rng.integers(0, 4, count),
                loss=rng.uniform(0., 1., (180, count)) < .05)


def evaluate(config, cases):
    dt = 1. / 30.
    position = -cases["distance"].copy()
    n = position.size
    force = np.zeros(n)
    raw = np.zeros(n)
    filtered = np.zeros(n)
    bias = np.zeros(n)
    rate = np.zeros(n)
    acceleration = np.zeros(n)
    quiet = np.zeros(n)
    pressure_history = np.zeros((4, n))
    columns = np.arange(n)
    learn_gain = 1. - np.exp(-dt / config.bias_time_s)
    filter_gain = 1. - np.exp(-dt / config.observer_time_s)
    peak = np.zeros(n)
    reached = np.full(n, 6.)
    tracking = np.zeros(n)
    for tick, noise in enumerate(cases["noise"]):
        pressure_history[tick % len(pressure_history)] = force
        index = np.maximum(0, tick - cases["delay"]) % len(pressure_history)
        measured = pressure_history[index, columns] + cases["bias"] + noise
        received = ~cases["loss"][tick]
        raw[received] = measured[received]
        quiet = np.where(position < -.04, quiet + dt, 0.)
        learn = (quiet >= .25) & received
        bias[learn] += learn_gain * np.clip(raw[learn] - bias[learn], -.4, .4)
        filtered += filter_gain * (raw - bias - filtered)
        # Operator advances until the estimated target pressure is reached;
        # a small reverse command is allowed for pressure recovery.
        desired = np.clip((cases["target"] - filtered) / 2., -.35, 1.)
        jerk_step(rate, acceleration, desired, dt, config.acceleration, config.jerk)
        delta = .065 * rate * dt
        toward = delta > 0.
        delta[toward] *= clutch_scale(-position[toward], config)
        release = admittance_release(filtered, abs(delta), dt, config)
        delta[toward] -= release[toward]
        position = np.minimum(.018, position + delta)
        force = np.maximum(0., position) * cases["stiffness"]
        peak = np.maximum(peak, force)
        newly_reached = (force >= .8 * cases["target"]) & (reached == 6.)
        reached[newly_reached] = tick * dt
        if tick >= 90:
            tracking += abs(force - cases["target"])
    overshoot = np.maximum(0., peak - cases["target"])
    settled = tracking / (len(cases["noise"]) - 90)
    success = (reached < 6.) & (settled < 2.5) & (overshoot < 5.)
    loss = float(np.mean(settled + .4 * overshoot + .35 * reached + 3. * (~success)))
    return dict(loss=loss, success=float(np.mean(success)), pressure_mae_n=float(np.mean(settled)),
                overshoot_p95_n=float(np.percentile(overshoot, 95)), median_reach_s=float(np.median(reached)))


def tune(report, seed, trials=1024, candidates=96):
    rng = np.random.default_rng(seed)
    training = scenarios(seed, 96)
    baseline = ControlTuning()
    best, score = baseline, evaluate(baseline, training)
    for _ in range(candidates):
        config = ControlTuning(force_deadband_n=float(rng.uniform(.5, 4.)),
                               admittance_damping=float(rng.uniform(250., 1400.)),
                               clutch_distance_m=float(rng.uniform(.025, .09)),
                               min_clutch=float(rng.uniform(.1, .5)),
                               observer_time_s=float(rng.uniform(.01, .12)),
                               bias_time_s=float(rng.uniform(.3, 3.)),
                               acceleration=float(rng.uniform(3., 9.)),
                               jerk=float(rng.uniform(15., 70.)))
        result = evaluate(config, training)
        if result["loss"] < score["loss"]:
            best, score = config, result
    validation = scenarios(seed + 1, trials)
    output = {"seed": seed, "training_cases": 96, "candidates": candidates + 1,
              "validation_cases": trials, "selected": asdict(best),
              "baseline": evaluate(baseline, validation), "validation": evaluate(best, validation)}
    report.write_text(json.dumps(output, indent=2) + "\n", encoding="utf8")
    print(json.dumps(output, indent=2))
    return output
