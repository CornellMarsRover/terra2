"""Repeatable panel approach with PnP feedback from rendered camera frames."""

import json
from time import perf_counter

import cv2
import numpy as np
from scipy.optimize import least_squares

from arm_sim_backlash import SHOULDER, ShoulderBacklash, shoulder_output
from arm_sim_camera import BOARD_X, BOARD_Y, BOARD_Z, BUTTON_START, BUTTON_Z, MARKERS, MARKER_SIZE
from arm_sim_contact import PracticeButton
from arm_sim_ma600 import MA600Feedback
from arm_sim_view import FEED_RECT, pg
from arm_sim_vision import TagDetector, panel_button_reference, tag_in_base


def observe(arm, camera, view, plant, detector):
    links, point, attitude, _ = arm.forward(plant.actual)
    estimate = arm.forward(plant.estimate)[0][view.camera_link]
    reference = camera.pose(estimate)
    packet = view.draw_scene(links, point, attitude, None, capture=True, estimated_camera=reference)
    deadline = perf_counter() + 2.
    while packet is None and perf_counter() < deadline:
        pg.event.pump()
        view.present(cap=120)
        packet = view.poll_camera()
    if packet is None:
        raise RuntimeError("No arm-camera frame arrived")
    _, pixels, _, _, reference = packet
    width, height = FEED_RECT[2:]
    rgb = np.frombuffer(pixels, np.uint8).reshape(height, width, 3)
    observations = {}
    panel = []
    lens, frame = reference
    optical_to_base = frame[:, [1, 2, 0]] * [-1, -1, 1]
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    for marker, _, xyz, error, rotation in detector.detect(gray, include_rotation=True):
        if error <= .75:
            observations[marker] = xyz
            panel.append((marker, tag_in_base(xyz, lens, frame), optical_to_base @ rotation, error))
    return observations, reference, panel_button_reference(panel, packet[0], lens)


def calibrate(arm, camera, view, gap, detector):
    """Fit a single seated encoder bias using fixed, surveyed board-tag centers."""
    plant = ShoulderBacklash(arm, gap)
    board = {tag: np.array([BOARD_X-depth, BOARD_Y+y, BOARD_Z+z])
             for tag, y, z, depth, _ in MARKERS if tag != 42}
    samples = []
    for yaw in (-.08, 0., .08):
        q = np.array([yaw, 0., 0., 0., 0., 0.])
        plant.move(q)
        observations, _, _ = observe(arm, camera, view, plant, detector)
        for identifier, measured in observations.items():
            if identifier in board:
                samples.append((q, measured, board[identifier]))
    if len(samples) < 3:
        raise RuntimeError("Calibration needs at least three fixed-tag observations from the home sweep")

    def residual(offset):
        errors = []
        for encoder, observation, surveyed in samples:
            q = encoder.copy()
            q[SHOULDER] += offset[0]
            links = arm.forward(q)[0]
            errors.extend(tag_in_base(observation, *camera.pose(links[view.camera_link])) - surveyed)
        return errors

    fit = least_squares(residual, [0.], bounds=(-np.deg2rad(5.), np.deg2rad(5.)),
                        loss="soft_l1", f_scale=.002)
    return float(fit.x[0]), len(samples)


def compare(arm, camera, view, gap_degrees, bias_degrees, ma600_bits):
    gap = np.deg2rad(gap_degrees)
    detector = TagDetector(*FEED_RECT[2:], camera.fov, MARKER_SIZE)
    center = np.array([BUTTON_START, BOARD_Y, BUTTON_Z])
    samples = 0
    if gap and bias_degrees is None:
        bias, samples = calibrate(arm, camera, view, gap, detector)
    else:
        bias = 0. if bias_degrees is None else np.deg2rad(bias_degrees)
    for mode in ("off", "loaded", "camera", "camera_panel", "ma600"):
        sensor = MA600Feedback(ma600_bits) if mode == "ma600" else None
        plant = ShoulderBacklash(arm, gap, mode in ("loaded", "camera", "camera_panel"), bias, sensor)
        button = PracticeButton()
        commanded = center.copy()
        commanded[0] -= .05
        misses = 0
        inferred = 0
        first_press_error = None
        # Match the live assist's 1 mm deadband and 45 percent correction gain.
        # The same axial increments are used in all modes.
        for step in range(61):
            pg.event.pump()
            if mode in ("camera", "camera_panel") and (step == 0 or step % 8 == 1):
                observations, reference, fallback = observe(arm, camera, view, plant, detector)
                observed = None
                deadband, gain = .001, 1.
                if 42 in observations:
                    observed = tag_in_base(observations[42], *reference)
                elif mode == "camera_panel" and fallback is not None:
                    observed = fallback.target
                    deadband, gain = fallback.lateral_deadband, fallback.correction_gain
                    inferred += 1
                else:
                    misses += 1
                if observed is not None:
                    correction = observed[1:] - commanded[1:]
                    if np.linalg.norm(correction) > deadband:
                        commanded[1:] += .45 * gain * correction
            commanded[0] = min(BUTTON_START + .010, BUTTON_START - .05 + .001 * step)
            solved = arm.solve(commanded, plant.estimate, locked=(3, 5), position_tol=.00002)
            if not solved.converged:
                raise RuntimeError(f"Panel approach IK failed at step {step} for mode {mode}")
            plant.move(solved.q)
            actual_point = arm.forward(plant.actual)[1]
            button.update(actual_point)
            if button.pressed and first_press_error is None:
                first_press_error = float(np.linalg.norm(actual_point[1:] - center[1:]) * 1000)
        # Flip a hypothetical external torque at the final encoder position.
        # This is a quasi-static flank-to-flank jump, not dynamic overshoot.
        encoder = plant.encoder(plant.estimate)
        left, right = encoder.copy(), encoder.copy()
        left[SHOULDER] = shoulder_output(encoder[SHOULDER], plant.actual[SHOULDER], gap / 2, -1)
        right[SHOULDER] = shoulder_output(encoder[SHOULDER], plant.actual[SHOULDER], gap / 2, 1)
        jump = np.linalg.norm(arm.forward(right)[1] - arm.forward(left)[1]) * 1000
        print(json.dumps({
            "mode": mode,
            "shoulder_gap_deg": gap_degrees,
            "bias_deg": round(float(np.rad2deg(plant.bias)), 4),
            "calibration_samples": samples if mode in ("loaded", "camera", "camera_panel") else 0,
            "ma600_bits": ma600_bits if sensor else None,
            "first_press_lateral_error_mm": (None if first_press_error is None
                                               else round(first_press_error, 3)),
            "final_lateral_error_mm": round(float(np.linalg.norm(actual_point[1:] - center[1:]) * 1000), 3),
            "presses": button.presses,
            "missed_button_observations": misses,
            "inferred_button_observations": inferred,
            "flank_reversal_jump_mm": round(float(jump), 3),
        }), flush=True)
