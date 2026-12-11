"""Record lock-relative operator inputs and replay them without a GUI."""

from dataclasses import asdict
import json

import numpy as np

from arm_sim_backlash import ShoulderBacklash
from arm_sim_key import KeyFixture, KeyTask, solve_key_jog
from arm_sim_model import Arm0596


def score(task):
    return {"grasped": bool(task.grasped), "extracted": bool(task.extracted),
            "seated": bool(task.seated), "turned": bool(task.turned),
            "insertion_attempts": task.insertion_attempts, "lock_angle_deg": round(float(np.rad2deg(task.lock_angle)), 3)}


def save(path, task, actions, tcp, tcp_rpy):
    run = {"version": 1, "fixture": asdict(task.fixture), "grasp_shift": task.grasp_shift,
           "blocked": task.blocked, "tcp": tcp, "tcp_rpy_deg": tcp_rpy, "actions": actions,
           "score": score(task)}
    path.write_text(json.dumps(run, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def replay(path):
    run = json.loads(path.read_text(encoding="utf-8"))
    if run["version"] != 1:
        raise ValueError("Unsupported key run format")
    arm = Arm0596(tcp_xyz=run["tcp"], tcp_rpy=np.deg2rad(run["tcp_rpy_deg"]))
    task = KeyTask(KeyFixture(**run["fixture"]), run["grasp_shift"], run["blocked"])
    plant = ShoulderBacklash(arm, fixture=task)
    for action in run["actions"]:
        _, point, attitude, _ = arm.forward(plant.actual)
        name = action["type"]
        if name == "grip":
            task.toggle_grip(point, attitude)
            continue
        if name == "reset":
            task.reset()
            continue
        if name == "joint":
            goal = np.array(action["q"])
        elif name == "jog":
            position, orientation = task.jog_goal(point, attitude, np.array(action["translation"]), action["roll"])
            goal = solve_key_jog(arm, plant.estimate, position, orientation)
            if goal is None:
                continue
        else:
            raise ValueError(f"Unknown key action {name}")
        plant.move(goal)
        _, point, attitude, _ = arm.forward(plant.actual)
        task.update(point, attitude)
    result = score(task)
    return {"score": result, "matches_recording": result == run["score"], "commands": len(run["actions"])}
