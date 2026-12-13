#!/usr/bin/env python3
"""Run the standalone Terra 0596 arm simulator."""

import argparse
import json
import os
import signal
from time import perf_counter
from pathlib import Path
from warnings import catch_warnings, simplefilter

import numpy as np
from scipy.spatial.transform import Rotation

from arm_sim_model import Arm0596, cylindrical_jog
from arm_sim_assist import CLUTCH_SCALE, MAX_OBSERVATION_AGE, blend_jog, smooth_observation
from arm_sim_control import JogRamp, solve_forearm_jog
from arm_sim_contact import PracticeButton
from arm_sim_backlash import ShoulderBacklash
from arm_sim_capture import CapturePose
from arm_sim_current import CurrentConfig, CurrentHaptics, CurrentModel
from arm_sim_dynamics import ActuatorConfig, Transmission
from arm_sim_estimator import JointEKF, landmark_observation
from arm_sim_observer import ControlTuning, DisturbanceObserver
from arm_sim_advanced_control import ForceHistory, JerkRamp, JogTransport, assist_delta, estimate_force, predictive_goal
from arm_sim_key import KeyFixture, KeyTask, lock_tag_cue, lock_markers
from arm_sim_key_control import KeyApproach, guarded_key_goal, insertion_input, seated_roll_input
from arm_sim_ma600 import DEFAULT_MA600_BITS, MA600Channel, MA600Feedback
from arm_sim_camera import (
    DEFAULT_CAMERA_FOV, DEFAULT_CAMERA_LINK, DEFAULT_CAMERA_RPY, DEFAULT_CAMERA_XYZ, MARKER_SIZE, ArmCamera,
    BOARD_X, BOARD_Y, BOARD_Z, MARKERS, stop_at_panel,
    GRIPPER_CAMERAS, GRIPPER_CAMERA_HFOV, GRIPPER_CAMERA_LINK, GRIPPER_CAMERA_NEAR_M, GRIPPER_CAMERA_VFOV,
)


MODES = ("Forearm-aligned jog", "Hold tool attitude", "Rotate tool")


def run(args):
    if args.tune_controllers:
        from arm_sim_tuning import tune

        tune(args.tune_controllers, args.key_seed, args.tuning_trials)
        return
    if args.uncertainty_benchmark:
        from arm_sim_uncertainty import run_benchmark

        run_benchmark(Arm0596(tcp_xyz=args.tcp, tcp_rpy=np.deg2rad(args.tcp_rpy)),
                      args.current_config, args.actuator_config, args.uncertainty_benchmark,
                      args.uncertainty_trials, args.key_seed)
        return
    if args.key_replay:
        from arm_sim_key_trace import replay

        result = replay(args.key_replay)
        print(json.dumps(result))
        if not result["matches_recording"]:
            raise RuntimeError("Key replay score differs from the recording")
        return
    if args.key_control_benchmark:
        from arm_sim_key_trial import compare_controls

        compare_controls(Arm0596(tcp_xyz=args.tcp, tcp_rpy=np.deg2rad(args.tcp_rpy)), key_fixture(args),
                         args.key_control_benchmark, args.key_seed, args.tcp, args.tcp_rpy)
        return
    if args.key_benchmark:
        from arm_sim_key_trial import run as key_benchmark

        key_benchmark(Arm0596(tcp_xyz=args.tcp, tcp_rpy=np.deg2rad(args.tcp_rpy)), key_fixture(args))
        return
    if args.reversal_benchmark:
        from arm_sim_reversal import run as reversal

        arm = Arm0596(tcp_xyz=args.tcp, tcp_rpy=np.deg2rad(args.tcp_rpy))
        reversal(arm, args.shoulder_backlash_deg, args.ma600_bits, args.reversal_benchmark)
        return
    from arm_sim_view import (
        ASSIST_BUTTON, CLUTCH_BUTTON, FEED_HZ, FEED_RECT, KEY_APPROACH_BUTTON, KEY_INSERT_BUTTON,
        KEY_RETRACT_BUTTON, SLIDER_ROW, SLIDER_START,
        SLIDER_WIDTH, SLIDER_Y, UPRIGHT_BUTTON, VIEW, View, gl, pg,
    )

    started = perf_counter()
    arm = Arm0596(tcp_xyz=args.tcp, tcp_rpy=np.deg2rad(args.tcp_rpy))
    camera = ArmCamera(args.camera_xyz, args.camera_rpy, args.camera_vfov,
                       horizontal_fov=GRIPPER_CAMERA_HFOV if args.gripper_camera is not None else None)
    if args.vision:
        os.environ.setdefault("SDL_VIDEO_WINDOW_POS", "12,70")
    task = KeyTask(key_fixture(args), grasp_shift=args.key_grasp_error_mm / 1000.,
                   blocked=args.key_blocked) if args.key_task or args.key_camera_benchmark else None
    camera_size = (args.key_camera_width, args.key_camera_width * 3 // 4) if task else FEED_RECT[2:]
    if args.gripper_camera is not None:
        camera_size = (args.gripper_camera_width, args.gripper_camera_width * 9 // 16)
    recording = [] if args.key_record else None
    view = View(arm, args.skeleton, camera=camera, camera_link=arm.links.index(args.camera_link),
                show_camera=not args.no_wrist_camera, key_task=task, camera_size=camera_size,
                gripper_camera_occlusion=args.gripper_camera_occlusion,
                camera_label=(f"Gripper camera {args.gripper_camera} · CAD pose"
                              if args.gripper_camera is not None else None),
                camera_near=GRIPPER_CAMERA_NEAR_M if args.gripper_camera is not None else .015)
    stream = ros = gamepad = None
    stop_requested = False
    signal_handlers = {}

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    try:
        if args.key_camera_benchmark:
            from arm_sim_key_camera_trial import run as key_vision_benchmark

            key_vision_benchmark(arm, view, task)
            return
        if args.backlash_benchmark:
            from arm_sim_backlash_trial import compare

            compare(arm, camera, view, args.shoulder_backlash_deg, args.shoulder_bias_deg, args.ma600_bits)
            return
        if args.vision:
            from arm_sim_vision import VisionStream
            stream = VisionStream(*camera_size, camera.fov, .01 if task else MARKER_SIZE, args.yolo_weights,
                                  publish_poses=args.ros or task is not None, panel_fallback=not task and not args.no_panel_fallback,
                                  publish_landmarks=args.ekf, horizontal_fov=camera.horizontal_fov)
        next_frame = next_state = 0.
        if args.ros:
            from rclpy.signals import SignalHandlerOptions

            from arm_sim_ros import RosBridge, rclpy

            # Stop the render loop before shutting down the ROS context.
            for signum in (signal.SIGINT, signal.SIGTERM):
                signal_handlers[signum] = signal.signal(signum, request_stop)
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            ros = RosBridge(*camera_size, camera, arm, tag_size=.01 if task else MARKER_SIZE)
        if args.ps4:
            from arm_sim_gamepad import Gamepad
            gamepad = Gamepad()
        gamepad_status = ""
        ramp = JerkRamp(args.tuning.acceleration, args.tuning.jerk) if args.advanced_control else JogRamp()
        input_link = (JogTransport(args.input_delay_ms / 1000., args.input_loss,
                                   args.input_predict_ms / 1000., args.key_seed)
                      if args.input_delay_ms or args.input_loss or args.input_predict_ms else None)
        sensor_rng = np.random.default_rng(args.key_seed)
        clutch = False
        assist = args.backlash_compensation == "camera" and not task
        observation = None
        observation_after = 0.
        key_camera_sample = None
        pg.key.set_repeat(250, 70)
        bias = None if args.shoulder_bias_deg is None else np.deg2rad(args.shoulder_bias_deg)
        feedback = (MA600Feedback(args.ma600_bits, np.deg2rad(args.ma600_zero_error_deg),
                                   np.deg2rad(args.ma600_zero_correction_deg),
                                   noise_rad=np.deg2rad(args.ma600_noise_deg), seed=args.key_seed)
                    if args.joint_feedback == "ma600" else None)
        channel = MA600Channel(args.ma600_delay_ms / 1000.) if feedback else None
        transmission = Transmission(args.actuator_config) if args.advanced_plant else None
        plant = ShoulderBacklash(arm, np.deg2rad(args.shoulder_backlash_deg),
                                 args.backlash_compensation != "off", bias, feedback, channel, task, transmission)
        capture_pose = CapturePose() if channel and (stream or ros) else None
        next_sensor = 0.
        sensor_samples = 0
        separate_output = bool(plant.half_gap or feedback or transmission)
        q = plant.estimate
        commanded_motor = plant.motor.copy()
        estimator = (JointEKF(perf_counter(), q, plant.motor,
                              output_sigma=np.hypot(feedback.radians_per_count / np.sqrt(12), np.deg2rad(args.ma600_noise_deg)))
                     if args.ekf else None)
        observer = DisturbanceObserver(args.tuning) if args.advanced_control else None
        landmarks = ({tag: position + [-.0002, 0., 0.] for destination in (False, True)
                      for tag, position in lock_markers(task.fixture, destination)} if task else
                     {tag: np.array([BOARD_X - depth, BOARD_Y + y, BOARD_Z + z])
                      for tag, y, z, depth, _ in MARKERS if tag != 42})
        button = PracticeButton()
        current_model = CurrentModel(arm, args.current_config, args.actuator_config if args.advanced_plant else None)
        force_estimate = None
        force_history = ForceHistory()
        fixture_mode = args.fixture_mode
        assist_modes = ("free", "axis", "surface", "rotation")
        motion_limit = ""
        f_key_held = False
        haptics = CurrentHaptics(args.current_config, args.haptic_gain)
        haptics_on = not args.no_haptics
        current_sample = current_model.sample(perf_counter(), plant.actual)
        haptic_level = (0., 0.)
        next_current = 0.
        previous_lock_angle = 0.
        h_key_held = False
        upright = arm.upright_pose()
        upright_move = None
        mode = 0
        target = None
        status = "Waiting for MA600 feedback" if channel else task.status if task else "CAD home"
        dragging = None
        grip_key_held = False
        key_motion = None
        insertion_mode = False
        key_buttons = set()
        pad_retract = mouse_retract = False
        next_key_step = 0.
        key_command_at = -float('inf')
        links, point, attitude, _ = arm.forward(q)
        if task:
            task.update(point, attitude)
        directions = {
            pg.K_RIGHT: (0, 1), pg.K_LEFT: (0, -1),
            pg.K_UP: (1, 1), pg.K_DOWN: (1, -1),
            pg.K_PAGEUP: (2, 1), pg.K_PAGEDOWN: (2, -1),
        }

        def record(kind, **value):
            if recording is not None:
                recording.append({"type": kind, "time_s": perf_counter() - started, **value})

        def fixture_geometry():
            _, tip, orientation, _ = arm.forward(q)
            normal = np.array([1., 0., 0.])
            if observation is not None and observation.normal is not None and (
                0. <= perf_counter() - observation.captured_at <= MAX_OBSERVATION_AGE and not task
            ):
                normal = observation.normal.copy()
                if normal @ (observation.target - tip) < 0.:
                    normal *= -1.
                distance = max(0., float(normal @ (observation.target - tip)))
            elif task:
                if task.held:
                    tip += orientation @ task.nominal_tip
                distance = max(0., task.fixture.panel_x - tip[0])
            elif abs(tip[1] - BOARD_Y) < .22 and BOARD_Z - .22 < tip[2] < BOARD_Z + .10:
                distance = max(0., BOARD_X - tip[0])
            else:
                distance = .10
            return normal, distance

        def control_delta(delta, elapsed):
            if not args.advanced_control:
                return delta
            normal, distance = fixture_geometry()
            return assist_delta(delta, normal, "axis" if insertion_mode else fixture_mode,
                                distance, force_estimate if plant.sensing else None, elapsed,
                                target_force=args.target_force_n, tuning=args.tuning)

        def move(goal, jog_period=None, record_joint=True, clipped=None):
            nonlocal q, observation_after, observation, motion_limit, commanded_motor
            motion_limit = ""
            if current_model.electrical is not None:
                active = abs(goal - q) > 1e-7
                if active.any():
                    capacity = min(current_model.electrical.state.capacity[active])
                    if capacity < .999:
                        goal = q + capacity * (goal - q)
                        motion_limit = "Actuator derating"
            predicted_stop = False
            if args.advanced_control and plant.sensing:
                candidate = plant.preview(plant.estimate + goal - q if estimator else goal)
                delta = candidate - plant.actual
                if np.linalg.norm(delta) > 1e-10:
                    safe = predictive_goal(arm, plant.actual, candidate, task)
                    fraction = np.clip((safe - plant.actual) @ delta / (delta @ delta), 0., 1.)
                    if fraction < .999:
                        goal = q + fraction * (goal - q)
                        motion_limit = "Predictive collision limit"
                        predicted_stop = fraction < 1e-6
            if recording is not None and record_joint:
                record("joint", q=goal.tolist())
            previous_flank = plant.flank(q) if plant.half_gap else 0
            command_goal = plant.estimate + goal - q if estimator else goal
            commanded_motor = plant.encoder(command_goal)
            measured, blocked = plant.move(command_goal, jog_period)
            q = arm.bound(estimator.position) if estimator else measured
            if plant.sensing:
                current_model.reaction(plant.actual, goal, blocked, clipped, perf_counter())
            if task:
                _, actual_point, actual_attitude, _ = arm.forward(plant.actual)
                task.update(actual_point, actual_attitude)
            if plant.half_gap and plant.flank(q) != previous_flank:
                observation_after, observation = perf_counter(), None
            return blocked or predicted_stop

        def jog_key(translation, roll, period=None):
            nonlocal target, key_motion
            key_motion = None
            translation, roll = insertion_input(translation, roll, insertion_mode)
            translation = control_delta(translation, .07 if period is None else period)
            if not translation.any() and not roll:
                return "Insertion mode holds lateral position and roll"
            _, current, orientation, jacobian = arm.forward(q)
            if args.advanced_control:
                translation, roll = seated_roll_input(task, current, orientation, translation, roll)
            target, desired = task.jog_goal(current, orientation, translation, roll)
            goal, limited = guarded_key_goal(arm, q, current, orientation, jacobian, target, desired, period)
            if goal is None:
                return "Joint limit or pose out of reach"
            if move(goal, period):
                return "Contact - back out to retry" if not task.at_destination else task.status
            return "Joint limit or speed - reduced jog" if limited else task.status

        def start_key_motion(retract=False):
            nonlocal key_motion, next_key_step, status, upright_move, insertion_mode
            upright_move, key_motion, insertion_mode = None, None, False
            if not plant.sensing:
                status = "Output feedback unavailable"
                return
            candidate = KeyApproach(task, *arm.forward(q)[1:3], retract=retract,
                                    offset=np.asarray(args.key_estimate_offset_mm) / 1000.,
                                    standoff=args.key_standoff_mm / 1000.)
            if not candidate.waypoints:
                status = "Hold a key to retract" if retract else "Extract and clear the key before pre-insert"
                return
            key_motion, next_key_step = candidate, perf_counter()
            status = candidate.label + " moving"

        def toggle_insertion():
            nonlocal key_motion, insertion_mode, status
            key_motion = None
            insertion_mode = not insertion_mode and task.held and task.extracted and plant.sensing
            status = "Insertion mode - depth only" if insertion_mode else "Free jog"

        def camera_at(angles):
            return camera.pose(arm.forward(angles)[0][view.camera_link])

        def publish_camera(packet):
            if stream:
                stream.send(packet)
            if ros:
                ros.send_image(packet[:4])

        def grip_key():
            nonlocal key_motion, insertion_mode
            key_motion, insertion_mode = None, False
            if plant.sensing:
                record("grip")
                _, actual_point, actual_attitude, _ = arm.forward(plant.actual)
                task.toggle_grip(actual_point, actual_attitude)

        def start_upright():
            nonlocal key_motion, insertion_mode
            key_motion, insertion_mode = None, False
            delta, duration = arm.joint_move(q, upright)
            return q.copy(), delta, perf_counter(), duration

        def slider(index, x):
            nonlocal key_motion, insertion_mode
            key_motion, insertion_mode = None, False
            fraction = np.clip((x - VIEW - SLIDER_START) / SLIDER_WIDTH, 0., 1.)
            limit = np.pi / 2 if index == 1 else np.pi
            goal = q.copy()
            goal[index] = arm.zero[index] + (2 * fraction - 1) * limit
            return move(arm.bound(goal))

        def advanced_status():
            if not (args.advanced_control or args.advanced_plant):
                return ""
            pieces = []
            if args.advanced_control:
                pieces.append(f"F:{fixture_mode}")
                pieces.append("-- N" if force_estimate is None or force_estimate.confidence < .20 else f"{np.linalg.norm(force_estimate.wrench[:3]):.1f} N")
            if estimator:
                pieces.append(f"E{np.rad2deg(max(estimator.sigma)):.2f}°")
            if current_model.electrical is not None:
                electrical = current_model.electrical.state
                pieces.append(f"{electrical.bus_v:.1f} V")
                pieces.append(f"{max(electrical.motor_c.max(), electrical.driver_c.max()):.0f} C")
            return "  ".join(pieces)

        def draw(fine=False, capture=False):
            with catch_warnings():
                simplefilter("ignore", UserWarning)  # Euler readout at gimbal lock.
                rpy = Rotation.from_matrix(attitude).as_euler("xyz", degrees=True)
            step = ("0.25°" if fine else "2°") if mode == 2 else ("1 mm" if fine else "5 mm")
            if task:
                step = "0.5 mm / 1°" if fine else "3 mm / 5°"
            camera_reference = None
            actual_links, actual_point, actual_attitude = links, point, attitude
            if separate_output and not args.render_benchmark:
                actual_links, actual_point, actual_attitude, _ = arm.forward(plant.actual)
                camera_reference = camera.pose(links[view.camera_link])
            packet = view.draw_scene(actual_links, actual_point, actual_attitude, target, capture=capture,
                                     estimated_camera=camera_reference)
            label = observation.label if observation is not None else ""
            shoulder_readout = ""
            if separate_output and not args.render_benchmark:
                encoder = arm.display_angles(plant.encoder(q))[1]
                if feedback:
                    sensed = arm.display_angles(q)[1]
                    shoulder_readout = f"J2 motor {encoder:+.2f}°  MA600 {sensed:+.2f}°"
                else:
                    output = arm.display_angles(plant.actual)[1]
                    shoulder_readout = f"J2 enc {encoder:+.2f}°  out {output:+.2f}°"
            key_mode = "Insertion (depth only)" if insertion_mode else "Lock-relative jog"
            cue = "" if task is None else (
                lock_tag_cue(task.extracted, key_camera_sample, perf_counter(), observation_after)
                if stream else "Lock tags off (use --vision)" if not args.vision else "Lock tag tracking unavailable")
            view.draw_panel(arm.display_angles(q), point, rpy, key_mode if task else MODES[mode],
                            step, motion_limit or status,
                            gamepad_status, clutch, assist, label, upright_move is not None,
                            button.presses, shoulder_readout, cue, current_sample,
                            haptics_on, haptic_level, gamepad.rumble_supported if gamepad else None,
                            advanced_status())
            if packet is not None:
                paired = capture_pose.ready(perf_counter(), camera_at, packet) if capture_pose else packet
                if paired is not None:
                    publish_camera(paired)

        draw()
        if args.screenshot:
            view.screenshot(args.screenshot)
        view.present(cap=0)
        if args.render_benchmark:
            startup = perf_counter() - started
            start = perf_counter()
            samples = []
            for frame in range(args.render_benchmark):
                pg.event.pump()
                tick = perf_counter()
                q[0] = 0.4 * np.sin(frame / 40)
                q[2] = 0.3 * np.sin(frame / 70)
                links, point, attitude, _ = arm.forward(q)
                draw()
                view.present(cap=0)
                gl.glFinish()
                samples.append((perf_counter() - tick) * 1000)
            print(json.dumps({
                "renderer": gl.glGetString(gl.GL_RENDERER).decode(),
                "triangles": sum(count // 3 for _, _, count, _, _ in view.meshes),
                "first_frame_s": round(startup, 3),
                "frame_p95_ms": round(float(np.percentile(samples, 95)), 2),
                "mean_fps": round(args.render_benchmark / (perf_counter() - start), 1),
            }))
            return
        if args.screenshot:
            return

        next_tick = perf_counter()
        tick_period = 1. / 60
        while not stop_requested:
            changed = False
            events = pg.event.get()
            redraw = bool(events)
            sensor_now = perf_counter()
            if channel and sensor_now >= next_sensor:
                next_sensor = sensor_now + tick_period
                sensor_samples += 1
                dropped = ((args.ma600_drop_every and sensor_samples % args.ma600_drop_every == 0)
                           or sensor_rng.random() < args.ma600_drop_prob)
                previous_q, healthy = q, plant.sensing
                measured = plant.refresh(sensor_now, received=not dropped)
                if estimator:
                    torque = (current_sample.iq * args.current_config.kt * args.current_config.sign
                              if current_sample is not None and current_sample.valid(sensor_now) else np.zeros(6))
                    estimator.advance(sensor_now, plant.motor, torque / args.actuator_config.stiffness, commanded_motor)
                    if plant.sensing:
                        estimator.output(*channel.last)
                    q = arm.bound(estimator.position)
                else:
                    q = measured
                changed = not np.array_equal(q, previous_q)
                redraw |= changed or healthy != plant.sensing
                if capture_pose and plant.sensing:
                    capture_pose.add(*((estimator.stamp, q) if estimator else channel.last))
                    paired = capture_pose.ready(sensor_now, camera_at)
                    if paired is not None:
                        publish_camera(paired)
                if not plant.sensing:
                    if capture_pose:
                        capture_pose.frame = None
                        capture_pose.samples.clear()
                    key_motion, insertion_mode = None, False
                    upright_move = None
                    ramp.update(None, 0.)
                    observation_after, observation = sensor_now, None
                if healthy != plant.sensing:
                    status = "Output feedback ready" if plant.sensing else "MA600 feedback stale"
                if changed:
                    links, point, attitude, _ = arm.forward(q)
            poses = stream.read_poses() if stream else None
            if stream and estimator:
                detected = stream.read_landmarks()
                if detected is not None and plant.sensing:
                    stamp, detections = detected
                    measurement = landmark_observation(arm, camera, view.camera_link, landmarks, detections)
                    if measurement is not None and estimator.camera(stamp, *measurement):
                        q = arm.bound(estimator.position)
                        links, point, attitude, _ = arm.forward(q)
                        redraw = True
            if task and poses is not None:
                key_camera_sample = poses
            if ros:
                ros.spin()
                if poses is not None:
                    ros.send_tags(poses)
                if ros.clutch is not None:
                    clutch, ros.clutch = ros.clutch, None
                    redraw = True
                if ros.upright:
                    ros.upright = False
                    upright_move, target, status = start_upright(), None, "Moving to upright preset"
                    redraw = True
            previous_observation = observation
            observation = stream.read_target(observation) if stream and stream.alive() else None
            if observation is not None and (
                observation.captured_at < observation_after
                or perf_counter() - observation.captured_at > MAX_OBSERVATION_AGE
            ):
                observation = None
            observation = smooth_observation(previous_observation, observation)
            redraw |= (getattr(previous_observation, "label", None) != getattr(observation, "label", None))
            for event in events:
                if event.type == pg.QUIT or (event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE):
                    return
                if task and event.type == pg.KEYUP:
                    key_buttons.discard(event.key)
                if event.type == pg.KEYUP and event.key == pg.K_f:
                    f_key_held = False
                if event.type == pg.KEYUP and event.key == pg.K_h:
                    h_key_held = False
                if event.type == pg.KEYUP and event.key == pg.K_g:
                    grip_key_held = False
                if event.type == pg.WINDOWFOCUSLOST:
                    grip_key_held = pad_retract = h_key_held = f_key_held = False
                    if input_link:
                        input_link.clear()
                    if gamepad:
                        gamepad.stop_rumble()
                    key_buttons.clear()
                    if key_motion:
                        key_motion, status = None, "Key motion stopped"
                if event.type in (pg.WINDOWFOCUSLOST, pg.MOUSEBUTTONUP):
                    dragging = None
                    mouse_retract = False
                    if event.type == pg.WINDOWFOCUSLOST and upright_move:
                        upright_move, status = None, "Upright move stopped"
                    if gamepad and event.type == pg.WINDOWFOCUSLOST:
                        gamepad.armed = False
                        ramp.update(None, 0.)
                elif event.type == pg.MOUSEWHEEL and pg.mouse.get_pos()[0] < VIEW:
                    view.zoom(event.y)
                elif event.type == pg.MOUSEMOTION and event.buttons[2] and event.pos[0] < VIEW:
                    view.orbit(*event.rel)
                elif event.type == pg.MOUSEBUTTONDOWN and event.button == 1:
                    x, y = event.pos
                    if task and pg.Rect(KEY_APPROACH_BUTTON).collidepoint(x - VIEW, y):
                        start_key_motion()
                        continue
                    if task and pg.Rect(KEY_RETRACT_BUTTON).collidepoint(x - VIEW, y):
                        mouse_retract = True
                        start_key_motion(retract=True)
                        continue
                    if task and pg.Rect(KEY_INSERT_BUTTON).collidepoint(x - VIEW, y):
                        toggle_insertion()
                        continue
                    if pg.Rect(UPRIGHT_BUTTON).collidepoint(x - VIEW, y):
                        if upright_move:
                            upright_move, status = None, "Upright move stopped"
                        else:
                            upright_move = start_upright()
                            dragging, target, status = None, None, "Moving to upright preset"
                        continue
                    if pg.Rect(CLUTCH_BUTTON).collidepoint(x - VIEW, y):
                        clutch = not clutch
                        continue
                    if pg.Rect(ASSIST_BUTTON).collidepoint(x - VIEW, y):
                        if task:
                            grip_key()
                            status = task.status
                            continue
                        assist = not assist if stream else False
                        if not stream:
                            status = "Launch with --vision for target assist"
                        continue
                    row, remainder = divmod(y - SLIDER_Y, SLIDER_ROW)
                    if 0 <= row < 6 and 2 <= remainder <= 23 and (
                        VIEW + SLIDER_START - 8 <= x <= VIEW + SLIDER_START + SLIDER_WIDTH + 8
                    ):
                        upright_move = None
                        dragging = row
                        blocked = slider(row, x)
                        changed, target, status = True, None, "Contact limit" if blocked else "Joint control"
                elif event.type == pg.MOUSEMOTION and dragging is not None:
                    blocked = slider(dragging, event.pos[0])
                    changed, target, status = True, None, "Contact limit" if blocked else "Joint control"
                elif event.type == pg.KEYDOWN and pg.key.get_focused():
                    if event.key == pg.K_f and args.advanced_control and not f_key_held:
                        f_key_held = True
                        fixture_mode = assist_modes[(assist_modes.index(fixture_mode) + 1) % len(assist_modes)]
                        motion_limit = ""
                    elif event.key == pg.K_h and not h_key_held:
                        h_key_held = True
                        haptics_on = not haptics_on
                        if gamepad and not haptics_on:
                            gamepad.stop_rumble()
                    elif event.key == pg.K_HOME:
                        key_motion, insertion_mode = None, False
                        upright_move = None
                        blocked = move(np.zeros(6))
                        changed, target, status = True, None, "Contact limit" if blocked else "CAD home"
                    elif task and event.key == pg.K_r:
                        key_motion, insertion_mode = None, False
                        record("reset")
                        task.reset()
                        observation_after = perf_counter()
                        blocked = move(np.zeros(6))
                        changed, target, status = True, None, "Contact limit" if blocked else task.status
                    elif task and event.key == pg.K_g and not grip_key_held:
                        grip_key_held = True
                        grip_key()
                        status = task.status
                    elif task and event.key in (pg.K_p, pg.K_b, pg.K_i):
                        if event.key not in key_buttons:
                            if event.key == pg.K_i:
                                toggle_insertion()
                            else:
                                start_key_motion(retract=event.key == pg.K_b)
                        key_buttons.add(event.key)
                    elif task and (event.key in directions or event.key in (pg.K_q, pg.K_e)):
                        upright_move = None
                        fine = bool(event.mod & pg.KMOD_SHIFT)
                        scale = CLUTCH_SCALE if clutch else 1.
                        translation = np.zeros(3)
                        roll = 0.
                        if event.key in directions:
                            axis, sign = directions[event.key]
                            translation[(1, 2, 0)[axis]] = sign * (.0005 if fine else .003) * scale
                        else:
                            roll = np.deg2rad(1. if fine else 5.) * scale * (1 if event.key == pg.K_e else -1)
                        status = jog_key(translation, roll)
                        changed = True
                    elif event.key == pg.K_TAB and not task:
                        mode = (mode + 1) % len(MODES)
                        target, status = None, ""
                    elif event.key == pg.K_c:
                        view.show_camera = not view.show_camera
                    elif event.key == pg.K_v and not task:
                        assist = not assist if stream else False
                    elif event.key in directions:
                        upright_move = None
                        if changed:
                            links, point, attitude, _ = arm.forward(q)
                            changed = False
                        axis, sign = directions[event.key]
                        fine = bool(event.mod & pg.KMOD_SHIFT)
                        delta = np.eye(3)[axis] * sign
                        scale = CLUTCH_SCALE if clutch else 1.
                        target = point.copy()
                        desired = attitude if mode else None
                        if mode == 2 or args.advanced_control and fixture_mode == "rotation":
                            if args.advanced_control and fixture_mode in ("axis", "rotation"):
                                normal, _ = fixture_geometry()
                                delta = normal * (delta @ normal)
                            rotation = Rotation.from_rotvec(delta * np.deg2rad(0.25 if fine else 2) * scale)
                            desired = rotation.as_matrix() @ attitude
                        else:
                            target += control_delta(delta * (0.001 if fine else 0.005) * scale, .07)
                        guarded = stop_at_panel(point, target)
                        contact = guarded is not target
                        clipped = target - guarded if contact else None
                        target = guarded
                        locked = (3, 5) if mode == 0 and fixture_mode != "rotation" else ()
                        if assist and mode != 2:
                            nudged = stop_at_panel(
                                point, blend_jog(point, target, observation, .07 * scale, perf_counter()))
                        else:
                            nudged = target
                        settings = dict(locked=locked, position_tol=.000005, angle_tol=np.deg2rad(.005))
                        limited = False
                        if mode == 0 and not (args.advanced_control and fixture_mode == "rotation"):
                            solution, assisted, limited = solve_forearm_jog(
                                arm, q, point, target, nudged, .07 * scale)
                        else:
                            solution = arm.solve(nudged, q, desired, **settings)
                            assisted = nudged is not target and solution.converged
                            if not solution.converged and nudged is not target:
                                solution = arm.solve(target, q, desired, **settings)
                        if solution is not None and solution.converged:
                            blocked = move(solution.q, clipped=clipped)
                            changed = True
                            status = "Panel contact" if blocked or contact else ("Assisted jog" if assisted else
                                "Reach or speed limit · reduced jog" if limited else
                                "Assist armed · manual jog" if assist and mode != 2 else "Target reached")
                        else:
                            if contact and plant.sensing:
                                current_model.reaction(plant.actual, clipped=clipped, now=perf_counter())
                            status = "Target blocked"
            if changed:
                links, point, attitude, _ = arm.forward(q)
            now = perf_counter()
            if (gamepad or ros) and now >= next_tick:
                ticks = min(3, int((now - next_tick) / tick_period) + 1)
                next_tick += ticks * tick_period
                if next_tick <= now:
                    next_tick = now + tick_period
                elapsed = tick_period
                if gamepad:
                    focused = pg.key.get_focused()
                    next_status, command, toggle = gamepad.read(focused)
                    if task:
                        preinsert, retract, insertion = gamepad.key_controls(focused)
                        if preinsert or retract and not pad_retract:
                            start_key_motion(retract=retract)
                            redraw = True
                        pad_retract = retract
                        if insertion:
                            toggle_insertion()
                            redraw = True
                    if task and gamepad.grip_pressed(focused):
                        grip_key()
                        status = task.status
                        redraw = True
                else:
                    command = ros.read()
                    next_status, toggle = "ROS 2 jog" if command else "ROS 2 jog idle", False
                if toggle:
                    clutch = not clutch
                    redraw = True
                if input_link:
                    if (gamepad and (not focused or not gamepad.armed)) or (ros and not gamepad and command is None):
                        input_link.clear()
                        command = None
                    else:
                        command = input_link.exchange(command, now)
                if channel and not plant.allow_jog(command is not None):
                    next_status = "Release jog to resume" if plant.sensing else "MA600 feedback stale"
                    command = None
                redraw |= next_status != gamepad_status
                gamepad_status = next_status
                for _ in range(1 if channel else ticks):
                    shaped = ramp.update(command, elapsed)
                    if shaped is None:
                        break
                    upright_move = None
                    jog, forearm_roll = shaped
                    dt = elapsed * (CLUTCH_SCALE if clutch else 1.)
                    if task:
                        translation = np.asarray(jog, dtype=float).copy()
                        if gamepad:
                            translation[1] *= -1.  # Left stick right moves toward panel-right.
                        status = jog_key(translation * .065 * dt, forearm_roll * np.deg2rad(60.) * dt, dt)
                        links, point, attitude, _ = arm.forward(q)
                        redraw = True
                        continue
                    if args.advanced_control and fixture_mode == "rotation":
                        normal, _ = fixture_geometry()
                        _, current, orientation, jacobian = arm.forward(q)
                        desired = Rotation.from_rotvec(normal * forearm_roll * np.deg2rad(60.) * dt).as_matrix() @ orientation
                        goal, _ = guarded_key_goal(arm, q, current, orientation, jacobian, current, desired, dt)
                        if goal is not None:
                            status = "Rotation contact" if move(goal, dt) else "Rotation fixture"
                        links, point, attitude, _ = arm.forward(q)
                        redraw = True
                        continue
                    pivot = arm.offsets[0, :2]
                    manual = cylindrical_jog(point, pivot, jog, dt)
                    manual = point + control_delta(manual - point, dt)
                    target = stop_at_panel(point, manual)
                    contact = target is not manual
                    start = q.copy()
                    start[3] += forearm_roll * (np.deg2rad(70) * dt)
                    nudged = stop_at_panel(
                        point, blend_jog(point, target, observation, dt, now)) if assist else target
                    solution, assisted, limited = solve_forearm_jog(
                        arm, start, point, target, nudged, dt)
                    if solution is not None:
                        blocked = move(solution.q, dt, clipped=manual - target if contact else None)
                        status = "Panel contact" if blocked or contact else ("Assisted jog" if assisted else
                            "Reach or speed limit — reduced jog" if limited else
                            "Assist armed · manual jog" if assist else "Controller jog")
                    else:
                        if contact and plant.sensing:
                            current_model.reaction(plant.actual, clipped=manual - target, now=perf_counter())
                        status = "Target blocked"
                    links, point, attitude, _ = arm.forward(q)
                    redraw = True
            if key_motion and key_motion.label == "Retract" and not (pad_retract or mouse_retract or pg.K_b in key_buttons):
                key_motion, status, redraw = None, "Retract released", True
            caught_up = not channel or plant.sensing and channel.last[0] > key_command_at
            if key_motion and now >= next_key_step and caught_up:
                next_key_step = now + tick_period
                _, current, orientation, jacobian = arm.forward(q)
                waypoint = key_motion.step(current, orientation, distance=.0001 if clutch else .001)
                if waypoint is None:
                    status = key_motion.label + " complete"
                    key_motion = None
                else:
                    target, desired = waypoint
                    goal, _ = guarded_key_goal(arm, q, current, orientation, jacobian, target, desired, tick_period)
                    if goal is None or move(goal, tick_period):
                        status = key_motion.label + " stopped by limit or contact"
                        key_motion = None
                    key_command_at = perf_counter()
                    links, point, attitude, _ = arm.forward(q)
                redraw = True
            if upright_move:
                start, delta, started_at, duration = upright_move
                progress = min(1., (perf_counter() - started_at) / duration)
                smooth = progress**3 * (10 + progress * (-15 + 6 * progress))
                blocked = move(arm.bound(start + smooth * delta))
                links, point, attitude, _ = arm.forward(q)
                redraw = True
                if blocked:
                    upright_move, status = None, "Upright move blocked by contact"
                elif progress == 1.:
                    upright_move, status = None, "Upright preset reached"
            actual_links, actual_point = (arm.forward(plant.actual)[:2]
                                          if separate_output else (links, point))
            button.update(actual_point)
            if now >= next_current:
                sample_now = perf_counter()
                next_current = sample_now + 1. / 30
                old_sample, old_level = current_sample, haptic_level
                old_supported = gamepad.rumble_supported if gamepad else None
                turning = 0.
                if task:
                    change = task.lock_angle - previous_lock_angle
                    turning = np.sign(change) if task.seated and abs(change) > 1e-5 else 0.
                    previous_lock_angle = task.lock_angle
                current_sample = (current_model.sample(sample_now, plant.actual, 0. if task else button.travel,
                                                       key_turn=turning) if plant.sensing else None)
                corrected_sample = current_sample
                if observer:
                    _, distance = fixture_geometry()
                    unloaded = distance > .075 and (task is None or not task.held) and not motion_limit
                    corrected_sample = observer.update(current_sample, sample_now, unloaded)
                haptic_level = haptics.update(corrected_sample, sample_now, haptics_on and (not gamepad or pg.key.get_focused()))
                if gamepad:
                    gamepad.rumble(*haptic_level, focused=pg.key.get_focused())
                if (old_sample is None) != (current_sample is None):
                    redraw = True
                elif current_sample is not None:
                    redraw |= (not np.array_equal(old_sample.iq.round(1), current_sample.iq.round(1))
                               or not np.array_equal(old_sample.residual.round(1), current_sample.residual.round(1)))
                redraw |= tuple(np.round(old_level, 1)) != tuple(np.round(haptic_level, 1))
                if gamepad:
                    redraw |= old_supported != gamepad.rumble_supported
                if args.advanced_control:
                    force_history.add(corrected_sample)
                    paired = (force_history.match(channel.last[0], sample_now)
                              if channel and plant.sensing else corrected_sample)
                    paired_q = estimator.position_at(paired.stamp) if estimator and paired is not None else q
                    force_estimate = (estimate_force(arm.kinematics(paired_q)[-1], paired, args.current_config, sample_now)
                                      if paired_q is not None else None)
                    if current_model.electrical is not None and min(current_model.electrical.state.capacity) < .65:
                        force_estimate = None
                    redraw = True
                if transmission is not None and current_sample is not None:
                    torque = current_sample.iq * args.current_config.kt * args.current_config.sign
                    plant.update_transmission_load(torque)
                    if task:
                        task.update(*arm.forward(plant.actual)[1:3])
                    # Refresh a coherent actual pose for ROS after elastic settling.
                    actual_links, actual_point = arm.forward(plant.actual)[:2]
                    redraw = True
                if ros and current_sample is not None:
                    electrical = current_model.electrical.state if current_model.electrical else None
                    ros.send_currents(current_sample, electrical, current_model.torque_feedforward, force_estimate,
                                      observer_sample=corrected_sample if observer else None, estimator=estimator)
            if ros and now >= next_state:
                if feedback:
                    if plant.sensing:
                        ros.send_state(q, links, button.presses, sample_at=estimator.stamp if estimator else channel.last[0],
                                       velocity=estimator.velocity if estimator else None)
                else:
                    ros.send_state(plant.actual if plant.half_gap or transmission else q, actual_links, button.presses)
                next_state = now + 1. / 30
            if stream and not stream.alive():
                stream.close()
                stream = None
                redraw = True
            capture = bool((stream or ros) and now >= next_frame)
            if capture:
                next_frame = max(next_frame + 1. / FEED_HZ, now)
            if redraw or capture or view.pending_camera:
                draw(bool(pg.key.get_mods() & pg.KMOD_SHIFT), capture)
                view.present()
            else:
                view.clock.tick(60)
    finally:
        if gamepad:
            gamepad.stop_rumble()
        if stream:
            stream.close()
        if ros:
            ros.close()
        for signum, handler in signal_handlers.items():
            signal.signal(signum, handler)
        view.close()
        if recording is not None:
            from arm_sim_key_trace import save

            save(args.key_record, task, recording, args.tcp, args.tcp_rpy)


def key_fixture(args):
    return KeyFixture(panel_x=args.key_panel_x_mm / 1000.,
                      destination_yz=(-.025 + args.key_spacing_mm / 1000., .63),
                      depth=args.key_depth_mm / 1000., radial_clearance=args.key_clearance_mm / 1000.,
                      destination_clock=np.deg2rad(args.key_clock_deg),
                      turn_angle=np.deg2rad(args.key_turn_deg))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tcp", type=float, nargs=3, default=(0, 0, 0),
                        metavar=("X", "Y", "Z"), help="tool offset in flange coordinates, metres")
    parser.add_argument("--tcp-rpy", type=float, nargs=3, default=(0, 0, 0),
                        metavar=("ROLL", "PITCH", "YAW"), help="tool rotation relative to flange, degrees")
    parser.add_argument("--skeleton", action="store_true", help="display the joint chain without CAD")
    parser.add_argument("--ps4", action="store_true", help="enable DualShock gamepad controls")
    parser.add_argument("--current-config", type=Path, help="JSON overrides for the six-joint current model")
    parser.add_argument("--haptic-gain", type=float, default=1., help="current-feedback vibration gain")
    parser.add_argument("--no-haptics", action="store_true", help="disable PS4 vibration")
    parser.add_argument("--advanced", action="store_true", help="enable advanced controls and actuator physics")
    parser.add_argument("--ekf", action="store_true", help="fuse delayed encoders, current and calibrated visual landmarks")
    parser.add_argument("--tuning-config", type=Path, help="controller tuning JSON or tuning report")
    parser.add_argument("--tuning-trials", type=int, default=1024)
    parser.add_argument("--advanced-control", action="store_true", help="enable jerk, force, and predictive collision assist")
    parser.add_argument("--advanced-plant", action="store_true", help="simulate electrical, thermal and transmission dynamics")
    parser.add_argument("--actuator-config", type=Path, help="JSON actuator physics parameters")
    parser.add_argument("--fixture-mode", choices=("free", "axis", "surface", "rotation"), default="free")
    parser.add_argument("--target-force-n", type=float, default=0., help="optional surface-following pressure in N")
    parser.add_argument("--input-delay-ms", type=float, default=0.)
    parser.add_argument("--input-loss", type=float, default=0.)
    parser.add_argument("--input-predict-ms", type=float, default=0.)
    parser.add_argument("--ma600-noise-deg", type=float, default=0.)
    parser.add_argument("--ma600-drop-prob", type=float, default=0.)
    parser.add_argument("--uncertainty-trials", type=int, default=200)
    parser.add_argument("--ros", action="store_true", help="enable ROS 2 jog, camera, and joint state interfaces")
    parser.add_argument("--joint-feedback", choices=("motor", "ma600"),
                        help="use the motor estimate or simulated MA600 output encoders for FK and IK")
    parser.add_argument("--ma600-bits", type=int, choices=range(12, 16), default=DEFAULT_MA600_BITS,
                        help="idealized MA600 effective resolution, 13 bits by default")
    parser.add_argument("--ma600-delay-ms", type=float, default=0., metavar="MS",
                        help="inject transport delay into simulated output feedback")
    parser.add_argument("--ma600-zero-error-deg", type=float, nargs=6, default=[0.] * 6,
                        metavar="DEG", help="inject six simulated mounting zero errors, J1 through J6")
    parser.add_argument("--ma600-zero-correction-deg", type=float, nargs=6, default=[0.] * 6,
                        metavar="DEG", help="subtract six measured MA600 zero offsets, J1 through J6")
    parser.add_argument("--ma600-drop-every", type=int, default=0, metavar="N",
                        help="drop every Nth simulated output sample")
    parser.add_argument("--reversal-benchmark", type=Path, metavar="CSV",
                        help="log MA600 position recovery under shoulder load reversal and injected faults")
    parser.add_argument("--shoulder-backlash-deg", type=float, default=None, metavar="DEGREES",
                        help="full shoulder gearbox play in degrees, zero by default")
    parser.add_argument("--shoulder-bias-deg", type=float, metavar="DEGREES",
                        help="signed calibrated output minus encoder angle at the loaded flank")
    parser.add_argument("--backlash-compensation", choices=("off", "loaded", "camera"), default="off",
                        help="choose encoder-only, loaded-flank, or camera-assisted compensation")
    parser.add_argument("--backlash-benchmark", action="store_true",
                        help="compare backlash compensation and output feedback on a scripted panel approach")
    parser.add_argument("--no-panel-fallback", action="store_true",
                        help="require the selected practice button tag itself to remain visible")
    key_modes = parser.add_mutually_exclusive_group()
    key_modes.add_argument("--tune-controllers", type=Path, metavar="JSON")
    key_modes.add_argument("--uncertainty-benchmark", type=Path, metavar="JSON")
    key_modes.add_argument("--key-task", action="store_true", help="train a virtual two-lock key transfer")
    key_modes.add_argument("--key-benchmark", action="store_true", help="check transfer and key-task failures")
    key_modes.add_argument("--key-camera-benchmark", action="store_true", help="measure rendered tag tracking")
    key_modes.add_argument("--key-control-benchmark", type=Path, metavar="JSON",
                           help="compare seeded key controls and write the worst replay")
    parser.add_argument("--key-seed", type=int, default=596)
    parser.add_argument("--key-estimate-offset-mm", type=float, nargs=3, default=(0., 0., 0.),
                        metavar=("X", "Y", "Z"), help="inject a base-frame error in the nominal lock position")
    parser.add_argument("--key-standoff-mm", type=float, default=35., help="pre-insertion tip distance from fixture")
    parser.add_argument("--key-closeup", action="store_true", help="test a virtual close-up wrist camera")
    parser.add_argument("--key-camera-width", choices=(320, 640), type=int, default=320)
    parser.add_argument("--key-record", type=Path, metavar="JSON", help="record key-task inputs to JSON")
    key_modes.add_argument("--key-replay", type=Path, metavar="JSON", help="replay recorded key-task inputs")
    parser.add_argument("--key-panel-x-mm", type=float, default=590.)
    parser.add_argument("--key-spacing-mm", type=float, default=170.)
    parser.add_argument("--key-clock-deg", type=float, default=30.)
    parser.add_argument("--key-turn-deg", type=float, default=75.)
    parser.add_argument("--key-depth-mm", type=float, default=14.)
    parser.add_argument("--key-clearance-mm", type=float, default=3.)
    parser.add_argument("--key-grasp-error-mm", type=float, default=0.)
    parser.add_argument("--key-blocked", action="store_true", help="block the destination short of seating")
    parser.add_argument("--vision", action="store_true", help="open the pixel-based ArUco tracking window")
    parser.add_argument("--yolo-weights", type=Path, help="local YOLO detection checkpoint (.pt or .onnx)")
    parser.add_argument("--gripper-camera", choices=tuple(GRIPPER_CAMERAS), type=int,
                        help="use Camera Module 3 mount 1 or 2 from ARM-0617 CAD")
    parser.add_argument("--gripper-camera-width", choices=(320, 640), type=int, default=640,
                        help="width of the native-aspect gripper camera simulation")
    parser.add_argument("--camera-link",
                        choices=("base_link", "base_yaw_link", "lower_arm_link", "elbow_link",
                                 "upper_arm_link", "wrist_link", "wrist_flange"),
                        help="arm link that carries the camera")
    parser.add_argument("--camera-xyz", type=float, nargs=3,
                        metavar=("X", "Y", "Z"), help="camera lens position relative to its link, metres")
    parser.add_argument("--camera-rpy", type=float, nargs=3,
                        metavar=("ROLL", "PITCH", "YAW"), help="camera orientation relative to its link, degrees")
    parser.add_argument("--camera-vfov", type=float,
                        metavar="DEGREES", help="vertical field of view of the simulated camera")
    parser.add_argument("--no-arm-camera", "--no-wrist-camera", dest="no_wrist_camera",
                        action="store_true", help="hide the camera feed at startup")
    parser.add_argument("--gripper-camera-occlusion", action="store_true",
                        help="show the installed CAD gripper in the arm camera, including blocked targets")
    parser.add_argument("--render-benchmark", type=int, metavar="FRAMES")
    parser.add_argument("--screenshot", metavar="PNG")
    args = parser.parse_args()
    try:
        args.current_config = CurrentConfig.load(args.current_config)
        args.actuator_config = ActuatorConfig.load(args.actuator_config)
        args.tuning = ControlTuning.load(args.tuning_config)
    except (OSError, ValueError, TypeError) as exc:
        parser.error(f"invalid motor, actuator or controller configuration: {exc}")
    args.advanced_control |= args.advanced or args.ekf or args.tuning_config is not None or args.fixture_mode != "free" or args.target_force_n > 0.
    args.advanced_plant |= args.advanced
    args.joint_feedback = args.joint_feedback or ("ma600" if args.advanced_plant or args.ekf or args.ma600_noise_deg or args.ma600_drop_prob else "motor")
    if args.ekf and args.joint_feedback != "ma600":
        parser.error("--ekf requires MA600 output feedback")
    if not 1 <= args.tuning_trials <= 10000:
        parser.error("tuning trials must be 1 to 10000")
    if not np.isfinite([args.input_delay_ms, args.input_loss, args.input_predict_ms, args.ma600_noise_deg,
                        args.ma600_drop_prob, args.target_force_n]).all() or not (
        0 <= args.input_delay_ms <= 500 and 0 <= args.input_loss <= 1 and 0 <= args.input_predict_ms <= 40
        and 0 <= args.ma600_noise_deg <= 2 and 0 <= args.ma600_drop_prob <= 1 and 1 <= args.uncertainty_trials <= 5000
        and 0 <= args.target_force_n <= 20.
    ):
        parser.error("Invalid input, encoder or force settings")
    if args.key_record and args.advanced_plant:
        parser.error("key recording requires the kinematic plant")
    if not np.isfinite(args.haptic_gain) or not 0. <= args.haptic_gain <= 3.:
        parser.error("haptic gain must be between 0 and 3")
    if not np.isfinite((args.key_clock_deg, args.key_turn_deg, args.key_depth_mm,
                        args.key_clearance_mm, args.key_grasp_error_mm, args.key_panel_x_mm,
                        args.key_spacing_mm)).all():
        parser.error("key fixture settings must be finite")
    if not (3. <= args.key_depth_mm <= 30. and .2 <= args.key_clearance_mm <= 10.
            and 10. <= abs(args.key_turn_deg) <= 165. and abs(args.key_grasp_error_mm) <= 25.
            and 530. <= args.key_panel_x_mm <= 670. and 75. <= args.key_spacing_mm <= 230.):
        parser.error("key fixture settings are outside the supported practice range")
    if not np.isfinite(args.key_estimate_offset_mm).all() or max(map(abs, args.key_estimate_offset_mm)) > 25.:
        parser.error("key lock estimate offsets must be finite and within 25 mm")
    if args.key_standoff_mm - args.key_estimate_offset_mm[0] < 5.:
        parser.error("key stand-off must allow 5 mm before the panel with the injected axial offset")
    if not 15. <= args.key_standoff_mm <= 65.:
        parser.error("key stand-off must be between 15 and 65 mm")
    if args.gripper_camera is not None:
        if args.key_closeup or args.skeleton or args.camera_link is not None or args.camera_xyz is not None or args.camera_rpy is not None:
            parser.error("--gripper-camera requires CAD and cannot be combined with a different camera pose")
        args.camera_link = GRIPPER_CAMERA_LINK
        args.camera_xyz, args.camera_rpy = GRIPPER_CAMERAS[args.gripper_camera]
        if args.camera_vfov is None:
            args.camera_vfov = GRIPPER_CAMERA_VFOV
        args.gripper_camera_occlusion = True
    else:
        args.camera_link = args.camera_link or DEFAULT_CAMERA_LINK
        args.camera_xyz = args.camera_xyz or DEFAULT_CAMERA_XYZ
        args.camera_rpy = args.camera_rpy or DEFAULT_CAMERA_RPY
        if args.camera_vfov is None:
            args.camera_vfov = DEFAULT_CAMERA_FOV
    if args.key_closeup:
        if not (args.key_task or args.key_camera_benchmark):
            parser.error("--key-closeup requires --key-task or --key-camera-benchmark")
        args.camera_link = "wrist_flange"
        args.camera_xyz = (.008, .0, .048)
        args.camera_rpy = (0., 12., 0.)
        args.camera_vfov = 58.
    if args.key_record and (not args.key_task or args.joint_feedback != "motor"
                            or args.shoulder_backlash_deg or args.ros):
        parser.error("key recording currently requires --key-task with default motor feedback and no ROS")
    if args.shoulder_backlash_deg is None:
        args.shoulder_backlash_deg = .55 if args.backlash_benchmark or args.reversal_benchmark or args.advanced_plant else 0.
    if not np.isfinite(args.ma600_delay_ms) or not 0. <= args.ma600_delay_ms <= 1000.:
        parser.error("MA600 feedback delay must be between 0 and 1000 ms")
    if not np.isfinite((*args.ma600_zero_error_deg, *args.ma600_zero_correction_deg)).all():
        parser.error("MA600 zero errors and corrections must be finite")
    if args.ma600_drop_every < 0:
        parser.error("MA600 drop interval must be nonnegative")
    if not np.isfinite(args.shoulder_backlash_deg) or not 0. <= args.shoulder_backlash_deg <= 10.:
        parser.error("shoulder backlash must be between 0 and 10 degrees")
    if args.shoulder_bias_deg is not None and (
        not np.isfinite(args.shoulder_bias_deg) or abs(args.shoulder_bias_deg) > 5.
    ):
        parser.error("shoulder bias must be finite and within ±5 degrees")
    if args.backlash_compensation == "camera":
        args.vision = True
    if args.yolo_weights is not None:
        args.yolo_weights = str(args.yolo_weights.resolve())
        args.vision = True
    if args.render_benchmark is not None and args.render_benchmark < 1:
        parser.error("--render-benchmark requires at least one frame")
    if not np.isfinite((*args.tcp, *args.tcp_rpy)).all():
        parser.error("tool offset and rotation must be finite")
    if not np.isfinite((*args.camera_xyz, *args.camera_rpy)).all() or not 1 <= args.camera_vfov <= 175:
        parser.error("camera pose must be finite and the vertical field of view must be 1–175 degrees")
    run(args)


if __name__ == "__main__":
    main()
