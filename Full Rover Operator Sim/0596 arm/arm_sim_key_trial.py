"""Headless, deterministic key fixture checks through the arm IK and motion guard."""

import json

import numpy as np

from arm_sim_backlash import ShoulderBacklash
from arm_sim_key import KeyTask, roll_frame, shaft_roll, solve_key_jog, wrap


def transfer(arm, fixture, start_offset=(0., 0., 0.), fault=None, task=None, actions=None):
    task = task or KeyTask(fixture, grasp_shift=.008 if fault == "shifted" else 0.,
                   blocked=fault == "blocked")
    plant = ShoulderBacklash(arm, fixture=task)

    def advance(target, roll):
        _, start, attitude, _ = arm.forward(plant.actual)
        angle = shaft_roll(attitude)
        delta = target - start
        turn = wrap(roll - angle)
        count = max(1, int(np.ceil(max(np.linalg.norm(delta) / .006, abs(turn) / np.deg2rad(6.)))))
        for i in range(1, count + 1):
            fraction = i / count
            goal = solve_key_jog(arm, plant.estimate, start + delta * fraction,
                                 roll_frame(angle + turn * fraction))
            if goal is None:
                return "ik"
            if actions is not None:
                actions.append({"type": "joint", "q": goal.tolist()})
            _, blocked = plant.move(goal)
            _, point, attitude, _ = arm.forward(plant.actual)
            task.update(point, attitude)
            if blocked:
                return "contact"
        return None

    home = arm.forward(plant.actual)[1]
    grip = task.grip_target()
    if advance(home + start_offset, 0.) or advance(grip, 0.):
        raise RuntimeError("Setup could not reach the source key")
    _, point, attitude, _ = arm.forward(plant.actual)
    if actions is not None:
        actions.append({"type": "grip"})
    task.toggle_grip(point, attitude)
    if not task.held:
        raise RuntimeError("Setup could not grasp the source key")
    safe_x = fixture.panel_x - fixture.grip_offset - .055
    staging = grip.copy()
    staging[0] = safe_x
    if advance(staging, 0.) or not task.extracted:
        raise RuntimeError("Source key did not extract")
    dest = fixture.lock(True)
    staging = dest.copy()
    staging[0] = safe_x
    aligned = fixture.destination_clock
    attempt_roll = aligned + np.deg2rad(25.) if fault == "misclocked" else aligned
    if advance(staging, attempt_roll):
        raise RuntimeError("Setup could not reach the destination approach")
    seat = dest + [fixture.depth - fixture.grip_offset - .0002, 0., 0.]
    first = advance(seat, attempt_roll)
    first_seated = task.seated
    if fault is not None:
        _, position, _, _ = arm.forward(plant.actual)
        advance(position, aligned + fixture.turn_angle)
        prevented = not task.turned
        # Rehearse a deliberate withdrawal before correcting the setup.
        _, position, orientation, _ = arm.forward(plant.actual)
        position[0] = safe_x
        if advance(position, shaft_roll(orientation)):
            raise RuntimeError("Could not withdraw from rejected insertion")
        task.blocked = False
        if task.grasp_shift:
            # Script a visual correction for the deliberate in-jaw translation.
            # Gamepad users make the same correction from the rendered key pose.
            seat -= roll_frame(aligned) @ [0., task.grasp_shift, 0.]
            staging[1:] = seat[1:]
        if advance(staging, aligned) or advance(seat, aligned):
            raise RuntimeError("Corrected retry did not reach the seated pose")
    else:
        prevented = False
    if task.grasp_shift:
        # Rotate about the corrected key shaft during the recovery test.
        tip, _ = task.key_pose(*arm.forward(plant.actual)[1:3])
        offset, _ = task.attachment
        for roll in np.linspace(aligned, aligned + fixture.turn_angle, 20)[1:]:
            if advance(tip - roll_frame(roll) @ offset, roll):
                break
    else:
        advance(seat, aligned + fixture.turn_angle)
    return {
        "fault": fault or "none",
        "first_insertion": first or "clear",
        "seated_first_attempt": first_seated,
        "false_turn_prevented": prevented,
        "attempts": task.insertion_attempts,
        "completed": task.turned,
        "lock_angle_deg": round(float(np.rad2deg(task.lock_angle)), 2),
    }


def run(arm, fixture):
    cases = [((0., 0., 0.), None), ((-.028, -.045, .025), None),
             ((-.04, .060, -.045), None), ((0., 0., 0.), "shifted"),
             ((0., 0., 0.), "misclocked"), ((0., 0., 0.), "blocked")]
    for offset, fault in cases:
        result = transfer(arm, fixture, offset, fault)
        print(json.dumps(result), flush=True)
        if not result["completed"]:
            raise RuntimeError("Transfer did not complete")
        if fault and (result["seated_first_attempt"] or not result["false_turn_prevented"]):
            raise RuntimeError(f"Fixture accepted {fault} insertion")
