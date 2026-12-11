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

def compare_controls(arm, fixture, report, seed, tcp, tcp_rpy):
    """Repeat matched scripted operator commands and retain the worst replay."""
    from arm_sim_key_trace import replay, save

    offsets = np.random.default_rng(seed).uniform(-1., 1., (5, 3))
    offsets *= [.005, .008, .008]
    cases = [("nominal", np.zeros(3))]
    cases.extend(("seeded", offset) for offset in offsets[1:])
    cases.extend([
        ("lateral_inside", np.array([0., .5 * fixture.radial_clearance, 0.])),
        ("lateral_outside", np.array([0., 1.5 * fixture.radial_clearance, 0.])),
        ("axial_short", np.array([-.002, 0., 0.])),
        ("axial_deep", np.array([.002, 0., 0.])),
    ])
    runs, worst = [], None
    for index, (case, offset) in enumerate(cases):
        for guarded in (False, True):
            result, task, actions = controlled_transfer(arm, fixture, offset, guarded)
            result.update(scenario=index, case=case, controller="guarded" if guarded else "manual",
                          estimate_offset_mm=(1000 * offset).round(3).tolist())
            runs.append(result)
            rank = (not result["completed"], result["recovery_s"], result["peak_alignment_mm"] or 0.)
            if worst is None or rank > worst[0]:
                worst = rank, result, task, actions
    replay_path = report.with_name(report.stem + "-worst-replay.json")
    _, worst_run, task, actions = worst
    save(replay_path, task, actions, tcp, tcp_rpy)
    if not replay(replay_path)["matches_recording"]:
        raise RuntimeError("Worst-case trace did not reproduce its final score")
    payload = {"seed": seed, "runs": runs, "worst_scenario": worst_run["scenario"],
               "worst_controller": worst_run["controller"], "worst_replay": replay_path.name}
    report.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf8")
    for controller in ("manual", "guarded"):
        trials = [run for run in runs if run["controller"] == controller]
        for group, names in (("nominal", {"nominal"}), ("seeded", {"seeded"}),
                             ("isolated", {"lateral_inside", "lateral_outside", "axial_short", "axial_deep"})):
            group_trials = [run for run in trials if run["case"] in names]
            print(json.dumps({"controller": controller, "group": group,
                              "completed": sum(run["completed"] for run in group_trials),
                              "first_attempt": sum(run["first_attempt"] for run in group_trials),
                              "trials": len(group_trials)}))
    print(report)


def controlled_transfer(arm, fixture, offset, guarded):
    from arm_sim_key_control import KeyApproach, guarded_key_goal, insertion_input

    task = KeyTask(fixture)
    plant = ShoulderBacklash(arm, fixture=task)
    actions = []
    tick = 1. / 60
    mouth_errors, clearances = [], []

    def state():
        return arm.forward(plant.actual)

    def move(target, attitude, *, evaluate=False, limit=guarded):
        _, point, frame, jacobian = state()
        goal = (guarded_key_goal(arm, plant.estimate, point, frame, jacobian, target, attitude, tick)[0]
                if limit else solve_key_jog(arm, plant.estimate, target, attitude))
        if goal is None:
            return False
        actions.append({"type": "joint", "q": goal.tolist()})
        _, blocked = plant.move(goal, tick)
        links, point, frame, _ = state()
        task.update(point, frame)
        if evaluate:
            radial, _, _ = task.alignment(task.tip, task.key_frame, True)
            if task.tip[0] >= fixture.panel_x - .003:
                mouth_errors.append(radial)
            clearances.append(task.body_margin(links, point))
        return not blocked

    def advance(target, roll, *, evaluate=False, limit=guarded):
        _, point, frame, _ = state()
        angle = shaft_roll(frame)
        count = max(1, int(np.ceil(max(np.linalg.norm(target - point) / .002,
                                      abs(wrap(roll - angle)) / np.deg2rad(1.)))))
        for step in range(1, count + 1):
            fraction = step / count
            if not move(point + fraction * (target - point), roll_frame(angle + fraction * wrap(roll - angle)),
                        evaluate=evaluate, limit=limit):
                return False
        return True

    def approach(*, retract=False, estimate=offset):
        plan = KeyApproach(task, *state()[1:3], retract=retract, offset=estimate)
        if not plan.waypoints:
            return False
        for _ in range(500):
            waypoint = plan.step(*state()[1:3])
            if waypoint is None:
                return True
            if not move(*waypoint, evaluate=True):
                return False
        return False

    def insert(x):
        if not guarded:
            point, frame = state()[1:3]
            target = point.copy()
            target[0] = x
            return advance(target, shaft_roll(frame), evaluate=True)
        for _ in range(180):
            point, frame = state()[1:3]
            remaining = x - point[0]
            if remaining <= .00003:
                return True
            translation, roll = insertion_input(np.array([min(remaining, .001), 0., 0.]), 0., True)
            if not move(*task.jog_goal(point, frame, translation, roll), evaluate=True):
                return False
        return False

    grip = task.grip_target()
    if not advance(grip, 0., limit=False):
        raise RuntimeError("Control comparison could not reach the source key")
    actions.append({"type": "grip"})
    task.toggle_grip(*state()[1:3])
    destination = fixture.lock(True)
    staging = destination - [fixture.grip_offset + .055, 0., 0.]
    source_stage = np.array([staging[0], *grip[1:]])
    if not advance(source_stage, 0., limit=False) or not task.extracted:
        raise RuntimeError("Control comparison could not extract the source key")

    aligned = fixture.destination_clock
    seated_x = destination[0] + fixture.depth - fixture.grip_offset - .0002
    if guarded:
        reached = approach()
    else:
        reached = advance(staging + offset, aligned, evaluate=True)
    reached_depth_target = reached and insert(seated_x + offset[0])
    first_attempt = task.seated
    radial, _, _ = task.alignment(task.tip, task.key_frame, True)
    first_result = ("seated" if first_attempt else "approach_stopped" if not reached
                    else "off_center" if radial > fixture.radial_clearance
                    else "depth_target_short" if reached_depth_target else "insertion_stopped")
    first_depth_mm = round(1000 * (task.tip[0] - fixture.panel_x), 3)
    recovery = 0
    if not first_attempt:
        retry_start = len(actions)
        point, frame = state()[1:3]
        retreat = np.array([staging[0], *point[1:]])
        backed_out = approach(retract=True) if guarded else advance(retreat, shaft_roll(frame), evaluate=True)
        if backed_out:
            # A scripted operator corrects the injected estimate error after a failed attempt.
            corrected = approach(estimate=np.zeros(3)) if guarded else advance(staging, aligned, evaluate=True)
            if corrected:
                insert(seated_x)
        recovery = len(actions) - retry_start
    if task.seated:
        advance(state()[1], aligned + fixture.turn_angle, evaluate=True)
    return {
        "completed": bool(task.turned), "first_attempt": bool(first_attempt),
        "first_result": first_result, "first_depth_mm": first_depth_mm,
        "first_radial_error_mm": round(1000 * radial, 3),
        "peak_alignment_mm": round(1000 * max(mouth_errors), 3) if mouth_errors else None,
        "minimum_panel_clearance_mm": round(1000 * min(clearances), 3) if clearances else None,
        "recovery_s": round(recovery * tick, 3), "joint_steps": len(actions) - 1,
    }, task, actions
