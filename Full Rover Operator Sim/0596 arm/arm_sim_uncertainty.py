"""Seeded uncertainty study for the force estimate and actuator/communication model."""

import copy
import json
from collections import deque

import numpy as np
from scipy.stats import spearmanr

from arm_sim_advanced_control import estimate_force, assist_delta, JogTransport
from arm_sim_current import MotorCurrents
from arm_sim_dynamics import ElectricalPlant, RigidDynamics, Transmission
from arm_sim_ma600 import MA600Feedback, MA600Channel


def run_benchmark(arm, current, actuator, report, trials, seed):
    rng = np.random.default_rng(seed)
    rows = []
    q0 = np.array([.3, .2, -.5, .3, -.6, .25])
    dt = 1. / 30
    for case in range(trials):
        inputs = dict(mass_scale=rng.uniform(.75, 1.25),
                      inertia_scale=rng.uniform(.7, 1.3),
                      kt_scale=rng.uniform(.8, 1.2),
                      resistance_scale=rng.uniform(.7, 1.3),
                      efficiency_scale=rng.uniform(.8, 1.05),
                      stiffness_scale=rng.uniform(.6, 1.4),
                      backlash_scale=rng.uniform(.5, 2.),
                      encoder_noise_deg=rng.uniform(0., .15),
                      delay_ms=rng.uniform(0., 80.),
                      loss=rng.uniform(0., .2),
                      bus_resistance=rng.uniform(.03, .18),
                      contact_n=rng.uniform(4., 24.))
        truth = copy.deepcopy(current)
        truth.masses *= inputs["mass_scale"]
        truth.inertia *= inputs["inertia_scale"]
        truth.kt *= inputs["kt_scale"] * inputs["efficiency_scale"]
        plant_cfg = copy.deepcopy(actuator)
        plant_cfg.resistance *= inputs["resistance_scale"]
        plant_cfg.efficiency = np.clip(plant_cfg.efficiency * inputs["efficiency_scale"], .1, 1.)
        plant_cfg.stiffness *= inputs["stiffness_scale"]
        plant_cfg.backlash_deg *= inputs["backlash_scale"]
        plant_cfg.bus_resistance = inputs["bus_resistance"]
        dynamics = RigidDynamics(arm, truth, plant_cfg)
        nominal = RigidDynamics(arm, current, actuator)
        power = ElectricalPlant(truth, plant_cfg)
        gear = Transmission(plant_cfg)
        encoder = MA600Feedback(noise_rad=np.deg2rad(inputs["encoder_noise_deg"]), seed=seed + case)
        channel = MA600Channel(inputs["delay_ms"] / 1000.)
        link = JogTransport(inputs["delay_ms"] / 1000., inputs["loss"], .025, seed + case)
        baseline_link = JogTransport(inputs["delay_ms"] / 1000., inputs["loss"], 0., seed + case)
        q = q0.copy()
        measured = q0.copy()
        errors, position_errors, bus, temps, reductions, input_errors, baseline_errors = [], [], [], [], [], [], []
        stale, reliable = 0, 0
        history = deque(maxlen=16)
        for tick in range(36):
            now = tick * dt
            direction = np.array([.2, -.3, .2, .1, 0., .12])
            target = q0 + direction * np.sin(now * 2.)
            velocity = 2. * direction * np.cos(now * 2.)
            acceleration = -4. * direction * np.sin(now * 2.)
            wrench = np.array([-inputs["contact_n"] if tick >= 12 else 0., 0., 0., 0., 0., 0.])
            jacobian = arm.kinematics(q)[-1]
            tau = dynamics.torque(q, velocity, acceleration) - jacobian.T @ wrench
            state = power.step(tau / truth.kt * truth.sign, velocity, dt)
            gear.update_load(tau)
            q = gear.output(target, q)
            history.append((now, state, velocity, acceleration, wrench))
            if rng.random() >= inputs["loss"]:
                channel.submit(now, encoder.sample(q))
            sensed = channel.read(now)
            requested = (np.array([np.sin(now * 2.), 0., 0.]), 0.)
            for transport, error_log in ((link, input_errors), (baseline_link, baseline_errors)):
                command = transport.exchange(requested, now)
                actual_input = command[0][0] if command is not None else 0.
                error_log.append(abs(actual_input - requested[0][0]))
            if sensed is None:
                stale += 1
            else:
                measured = sensed
                stamp, captured, dq, ddq, captured_wrench = min(history, key=lambda data: abs(data[0] - channel.last[0]))
                estimate_tau = nominal.torque(measured, dq, ddq)
                sample = MotorCurrents(stamp, captured.iq, np.zeros(6), estimate_tau / current.kt * current.sign)
                force = estimate_force(arm.kinematics(measured)[-1], sample, current, now)
                if tick >= 12 and captured_wrench[0] < 0.:
                    errors.append(np.linalg.norm(force.wrench[:3] - captured_wrench[:3]))
                    if force.confidence >= .20 and min(captured.capacity) >= .65:
                        reliable += 1
                    delta = np.array([.001, 0., 0.])
                    adjusted = assist_delta(delta, [1., 0., 0.], "axis", .02,
                                            force if min(captured.capacity) >= .65 else None, dt)
                    reductions.append(float(1 - adjusted[0] / delta[0]))
            position_errors.append(1000 * np.linalg.norm(arm.kinematics(q)[2] - arm.kinematics(measured)[2]))
            bus.append(state.bus_v)
            temps.append(max(state.motor_c.max(), state.driver_c.max()))
        # A separate 30 s simultaneous-load pulse at 80% of the provisional
        # current limits probes bus sag and thermal sensitivity without CAD.
        for _ in range(200):
            state = power.step(.8 * plant_cfg.current_limit, np.zeros(6), .15)
            bus.append(state.bus_v)
            temps.append(max(state.motor_c.max(), state.driver_c.max()))
        rows.append(dict(**inputs, force_rmse_n=float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
                         ee_rms_mm=float(np.sqrt(np.mean(np.square(position_errors)))),
                         min_bus_v=float(min(bus)), peak_temp_c=float(max(temps)),
                         stale_fraction=stale / 36, mean_input_error=float(np.mean(input_errors)),
                         baseline_input_error=float(np.mean(baseline_errors)), confidence_gate_fraction=reliable / 24,
                         mean_push_reduction=float(np.mean(reductions)) if reductions else None))
    output_names = ("force_rmse_n", "ee_rms_mm", "min_bus_v", "peak_temp_c", "stale_fraction",
                    "mean_input_error", "baseline_input_error", "confidence_gate_fraction", "mean_push_reduction")
    summary = {}
    for metric in output_names:
        valid = [row for row in rows if row[metric] is not None]
        values = [row[metric] for row in valid]
        sensitivity = {}
        for feature in inputs:
            x = [row[feature] for row in valid]
            if len(valid) > 2 and np.ptp(x) > 0 and np.ptp(values) > 0:
                rho = float(spearmanr(x, values).statistic)
                if np.isfinite(rho):
                    sensitivity[feature] = rho
        summary[metric] = dict(p05=float(np.percentile(values, 5)) if values else None,
                               p50=float(np.median(values)) if values else None,
                               p95=float(np.percentile(values, 95)) if values else None,
                               sensitivity=dict(sorted(sensitivity.items(), key=lambda item: abs(item[1]), reverse=True)))
    result = dict(seed=seed, trials=trials, summary=summary, cases=rows)
    report.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf8")
    print(json.dumps(dict(seed=seed, trials=trials, summary=summary), indent=2))
