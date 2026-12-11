"""Headless shoulder load-reversal replay for control and fault regression."""

import csv
import json

import numpy as np

from arm_sim_backlash import SHOULDER, ShoulderBacklash
from arm_sim_camera import BOARD_Y, BUTTON_START, BUTTON_Z
from arm_sim_contact import PracticeButton
from arm_sim_ma600 import MA600Channel, MA600Feedback

DT = 1. / 60.
REVERSAL = 35
END_HOLD = 79
SETTLE_WINDOW = 5
SETTLE_MM = .7


def replay(arm, gap, bits, scenario):
    delay = .05 if scenario == "delayed" else 0.
    zero_error = np.deg2rad([0., .20, 0., 0., 0., 0.]) if scenario == "zero_error" else None
    plant = ShoulderBacklash(arm, gap, feedback=MA600Feedback(bits, zero_error),
                             channel=MA600Channel())
    button = PracticeButton()
    approach = np.array([BUTTON_START - .055, BOARD_Y, BUTTON_Z])
    start = arm.solve(approach, plant.estimate, locked=(3, 5), position_tol=.00005)
    if not start.converged:
        raise RuntimeError("Reversal replay could not reach the panel approach pose")
    for i in range(5):
        plant.refresh((i - 5) * DT)
        plant.move(start.q)
    plant.channel.delay = delay
    rows = []
    for tick in range(160):
        now = tick * DT
        if tick == REVERSAL:
            plant.set_load(-plant.flank(plant.estimate) or -1)
        dropped = scenario == "dropped" and 39 <= tick < 67
        invalid = scenario == "invalid" and tick == 39
        plant.refresh(now, received=not dropped, valid=not invalid)
        neutral = tick < 5 or scenario in ("dropped", "invalid") and 73 <= tick < 75
        target = approach.copy()
        target[0] += min(.065, max(0, tick - END_HOLD) * .001)
        tip_before = arm.forward(plant.actual)[1]
        motor_before = plant.motor.copy()
        armed = plant.allow_jog(not neutral)
        if armed and not neutral:
            result = arm.solve(target, plant.estimate, locked=(3, 5), position_tol=.00005)
            if result.converged:
                # Limit the physical experiment to a bounded per-tick joint command.
                step = np.clip(result.q - plant.estimate, -np.deg2rad(100.) * DT,
                               np.deg2rad(100.) * DT)
                plant.move(plant.estimate + step, DT)
        point = arm.forward(plant.actual)[1]
        button.update(point)
        rows.append({
            "scenario": scenario, "time_s": now, "phase": "reversed" if tick >= REVERSAL else "approach",
            "sample": "invalid" if invalid else "dropped" if dropped else "valid",
            "sensor_fresh": plant.sensing, "jog_armed": armed, "neutral": neutral,
            "j2_motor_deg": float(np.rad2deg(plant.motor[SHOULDER])),
            "j2_measured_deg": float(np.rad2deg(plant.estimate[SHOULDER])),
            "j2_actual_deg": float(np.rad2deg(plant.actual[SHOULDER])),
            "target_x_m": target[0], "target_y_m": target[1], "target_z_m": target[2],
            "tool_x_m": point[0], "tool_y_m": point[1], "tool_z_m": point[2],
            "tip_error_before_command_mm": float(np.linalg.norm(tip_before - target) * 1000),
            "tip_error_mm": float(np.linalg.norm(point - target) * 1000),
            "motor_step_deg": float(np.rad2deg(np.max(np.abs(plant.motor - motor_before)))),
            "presses": button.presses,
        })
    return rows


def run(arm, gap_degrees, bits, csv_path):
    all_rows = []
    for scenario in ("nominal", "delayed", "dropped", "invalid", "zero_error"):
        rows = replay(arm, np.deg2rad(gap_degrees), bits, scenario)
        all_rows.extend(rows)
        hold = rows[REVERSAL:END_HOLD]
        settle = next((i for i in range(len(hold) - SETTLE_WINDOW + 1)
                       if all(row["tip_error_mm"] < SETTLE_MM for row in hold[i:i+SETTLE_WINDOW])), None)
        stale = [row for row in rows if not row["sensor_fresh"]]
        print(json.dumps({
            "scenario": scenario,
            "peak_reversal_error_mm": round(max(row["tip_error_before_command_mm"] for row in hold), 3),
            "settled_ms": None if settle is None else round((settle + 1) * DT * 1000),
            "stale_ticks": len(stale),
            "moves_while_stale": sum(row["motor_step_deg"] > 0. for row in stale),
            "presses": rows[-1]["presses"],
        }))
    with csv_path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(all_rows[0]))
        writer.writeheader()
        writer.writerows(all_rows)
