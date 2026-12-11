#!/usr/bin/env python3
"""Run the standalone Terra 0596 arm simulator."""

import argparse
import json
import os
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
from arm_sim_ma600 import DEFAULT_MA600_BITS, MA600Channel, MA600Feedback
from arm_sim_camera import (
    DEFAULT_CAMERA_FOV, DEFAULT_CAMERA_LINK, DEFAULT_CAMERA_RPY, DEFAULT_CAMERA_XYZ, ArmCamera,
    stop_at_panel,
)


MODES = ("Forearm-aligned jog", "Hold tool attitude", "Rotate tool")


def run(args):
    if args.reversal_benchmark:
        from arm_sim_reversal import run as reversal

        arm = Arm0596(tcp_xyz=args.tcp, tcp_rpy=np.deg2rad(args.tcp_rpy))
        reversal(arm, args.shoulder_backlash_deg, args.ma600_bits, args.reversal_benchmark)
        return
    from arm_sim_view import (
        ASSIST_BUTTON, CLUTCH_BUTTON, FEED_HZ, FEED_RECT, SLIDER_ROW, SLIDER_START,
        SLIDER_WIDTH, SLIDER_Y, UPRIGHT_BUTTON, VIEW, View, gl, pg,
    )

    started = perf_counter()
    arm = Arm0596(tcp_xyz=args.tcp, tcp_rpy=np.deg2rad(args.tcp_rpy))
    camera = ArmCamera(args.camera_xyz, args.camera_rpy, args.camera_vfov)
    if args.vision:
        os.environ.setdefault("SDL_VIDEO_WINDOW_POS", "12,70")
    view = View(arm, args.skeleton, camera=camera, camera_link=arm.links.index(args.camera_link),
                show_camera=not args.no_wrist_camera)
    stream = ros = None
    try:
        if args.backlash_benchmark:
            from arm_sim_backlash_trial import compare

            compare(arm, camera, view, args.shoulder_backlash_deg, args.shoulder_bias_deg, args.ma600_bits)
            return
        if args.vision:
            from arm_sim_camera import MARKER_SIZE
            from arm_sim_vision import VisionStream
            stream = VisionStream(*FEED_RECT[2:], camera.fov, MARKER_SIZE, args.yolo_weights,
                                  publish_poses=args.ros, panel_fallback=not args.no_panel_fallback)
        next_frame = next_state = 0.
        if args.ros:
            from arm_sim_ros import RosBridge, rclpy
            rclpy.init(args=[])
            ros = RosBridge(*FEED_RECT[2:], camera, arm)
        gamepad = None
        if args.ps4:
            from arm_sim_gamepad import Gamepad
            gamepad = Gamepad()
        gamepad_status = ""
        ramp = JogRamp()
        clutch = False
        assist = args.backlash_compensation == "camera"
        observation = None
        observation_after = 0.
        pg.key.set_repeat(250, 70)
        bias = None if args.shoulder_bias_deg is None else np.deg2rad(args.shoulder_bias_deg)
        feedback = (MA600Feedback(args.ma600_bits, np.deg2rad(args.ma600_zero_error_deg),
                                   np.deg2rad(args.ma600_zero_correction_deg))
                    if args.joint_feedback == "ma600" else None)
        channel = MA600Channel(args.ma600_delay_ms / 1000.) if feedback else None
        plant = ShoulderBacklash(arm, np.deg2rad(args.shoulder_backlash_deg),
                                 args.backlash_compensation != "off", bias, feedback, channel)
        next_sensor = 0.
        sensor_samples = 0
        separate_output = bool(plant.half_gap or feedback)
        q = plant.estimate
        button = PracticeButton()
        upright = arm.upright_pose()
        upright_move = None
        mode = 0
        target = None
        status = "Waiting for MA600 feedback" if channel else "CAD home"
        dragging = None
        links, point, attitude, _ = arm.forward(q)
        directions = {
            pg.K_RIGHT: (0, 1), pg.K_LEFT: (0, -1),
            pg.K_UP: (1, 1), pg.K_DOWN: (1, -1),
            pg.K_PAGEUP: (2, 1), pg.K_PAGEDOWN: (2, -1),
        }

        def move(goal, jog_period=None):
            nonlocal q, observation_after, observation
            previous_flank = plant.flank(q) if plant.half_gap else 0
            q, blocked = plant.move(goal, jog_period)
            if plant.half_gap and plant.flank(q) != previous_flank:
                observation_after, observation = perf_counter(), None
            return blocked

        def start_upright():
            delta, duration = arm.joint_move(q, upright)
            return q.copy(), delta, perf_counter(), duration

        def slider(index, x):
            fraction = np.clip((x - VIEW - SLIDER_START) / SLIDER_WIDTH, 0., 1.)
            limit = np.pi / 2 if index == 1 else np.pi
            goal = q.copy()
            goal[index] = arm.zero[index] + (2 * fraction - 1) * limit
            return move(arm.bound(goal))

        def draw(fine=False, capture=False):
            with catch_warnings():
                simplefilter("ignore", UserWarning)  # Euler readout at gimbal lock.
                rpy = Rotation.from_matrix(attitude).as_euler("xyz", degrees=True)
            step = ("0.25°" if fine else "2°") if mode == 2 else ("1 mm" if fine else "5 mm")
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
            view.draw_panel(arm.display_angles(q), point, rpy, MODES[mode], step, status,
                            gamepad_status, clutch, assist, label, upright_move is not None,
                            button.presses, shoulder_readout)
            if packet is not None:
                if feedback:
                    # Report the capture-time measured transform to vision and ROS.
                    # Only the renderer and contact model use the physical link pose.
                    packet = (*packet[:2], *packet[4])
                if stream:
                    stream.send(packet)
                if ros:
                    fresh_pose = not channel or plant.sensing and packet[0] >= observation_after
                    ros.send_image(packet[:4], publish_transform=fresh_pose)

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
        while True:
            changed = False
            events = pg.event.get() if gamepad or stream or upright_move or ros or channel else (pg.event.wait(), *pg.event.get())
            redraw = bool(events)
            sensor_now = perf_counter()
            if channel and sensor_now >= next_sensor:
                next_sensor = sensor_now + tick_period
                sensor_samples += 1
                dropped = args.ma600_drop_every and sensor_samples % args.ma600_drop_every == 0
                previous_q, healthy = q, plant.sensing
                q = plant.refresh(sensor_now, received=not dropped)
                changed = not np.array_equal(q, previous_q)
                redraw |= changed or healthy != plant.sensing
                if not plant.sensing:
                    upright_move = None
                    ramp.update(None, 0.)
                    observation_after, observation = sensor_now, None
                if healthy != plant.sensing:
                    status = "Output feedback ready" if plant.sensing else "MA600 feedback stale"
                if changed:
                    links, point, attitude, _ = arm.forward(q)
            if ros:
                ros.spin()
                poses = stream.read_poses() if stream else None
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
                if event.type in (pg.WINDOWFOCUSLOST, pg.MOUSEBUTTONUP):
                    dragging = None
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
                    if event.key == pg.K_HOME:
                        upright_move = None
                        blocked = move(np.zeros(6))
                        changed, target, status = True, None, "Contact limit" if blocked else "CAD home"
                    elif event.key == pg.K_TAB:
                        mode = (mode + 1) % len(MODES)
                        target, status = None, ""
                    elif event.key == pg.K_c:
                        view.show_camera = not view.show_camera
                    elif event.key == pg.K_v:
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
                        if mode == 2:
                            rotation = Rotation.from_rotvec(delta * np.deg2rad(0.25 if fine else 2) * scale)
                            desired = rotation.as_matrix() @ attitude
                        else:
                            target += delta * (0.001 if fine else 0.005) * scale
                        guarded = stop_at_panel(point, target)
                        contact = guarded is not target
                        target = guarded
                        locked = (3, 5) if mode == 0 else ()
                        if assist and mode != 2:
                            nudged = stop_at_panel(
                                point, blend_jog(point, target, observation, .07 * scale, perf_counter()))
                        else:
                            nudged = target
                        settings = dict(locked=locked, position_tol=.000005, angle_tol=np.deg2rad(.005))
                        limited = False
                        if mode == 0:
                            solution, assisted, limited = solve_forearm_jog(
                                arm, q, point, target, nudged, .07 * scale)
                        else:
                            solution = arm.solve(nudged, q, desired, **settings)
                            assisted = nudged is not target and solution.converged
                            if not solution.converged and nudged is not target:
                                solution = arm.solve(target, q, desired, **settings)
                        if solution is not None and solution.converged:
                            blocked = move(solution.q)
                            changed = True
                            status = "Panel contact" if blocked or contact else ("Assisted jog" if assisted else
                                "Reach or speed limit · reduced jog" if limited else
                                "Assist armed · manual jog" if assist and mode != 2 else "Target reached")
                        else:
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
                    next_status, command, toggle = gamepad.read(pg.key.get_focused())
                else:
                    command = ros.read()
                    next_status, toggle = "ROS 2 jog" if command else "ROS 2 jog idle", False
                if toggle:
                    clutch = not clutch
                    redraw = True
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
                    pivot = arm.offsets[0, :2]
                    manual = cylindrical_jog(point, pivot, jog, dt)
                    target = stop_at_panel(point, manual)
                    contact = target is not manual
                    start = q.copy()
                    start[3] += forearm_roll * (np.deg2rad(70) * dt)
                    nudged = stop_at_panel(
                        point, blend_jog(point, target, observation, dt, now)) if assist else target
                    solution, assisted, limited = solve_forearm_jog(
                        arm, start, point, target, nudged, dt)
                    if solution is not None:
                        blocked = move(solution.q, dt)
                        status = "Panel contact" if blocked or contact else ("Assisted jog" if assisted else
                            "Reach or speed limit — reduced jog" if limited else
                            "Assist armed · manual jog" if assist else "Controller jog")
                    else:
                        status = "Target blocked"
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
            if ros and now >= next_state:
                if feedback:
                    if plant.sensing:
                        ros.send_state(q, links, button.presses, sample_at=channel.last[0])
                else:
                    ros.send_state(plant.actual if plant.half_gap else q, actual_links, button.presses)
                next_state = now + 1. / 30
            if stream and not stream.alive():
                stream.close()
                stream = None
            capture = bool((stream or ros) and now >= next_frame)
            if capture:
                next_frame = max(next_frame + 1. / FEED_HZ, now)
            if redraw or capture or view.pending_camera:
                draw(bool(pg.key.get_mods() & pg.KMOD_SHIFT), capture)
                view.present()
            elif gamepad or stream or ros or channel:
                view.clock.tick(60)
    finally:
        if stream:
            stream.close()
        if ros:
            ros.close()
        view.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tcp", type=float, nargs=3, default=(0, 0, 0),
                        metavar=("X", "Y", "Z"), help="tool offset in flange coordinates, metres")
    parser.add_argument("--tcp-rpy", type=float, nargs=3, default=(0, 0, 0),
                        metavar=("ROLL", "PITCH", "YAW"), help="tool rotation relative to flange, degrees")
    parser.add_argument("--skeleton", action="store_true", help="display the joint chain without CAD")
    parser.add_argument("--ps4", action="store_true", help="enable DualShock gamepad controls")
    parser.add_argument("--ros", action="store_true", help="enable ROS 2 jog, camera, and joint state interfaces")
    parser.add_argument("--joint-feedback", choices=("motor", "ma600"), default="motor",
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
    parser.add_argument("--vision", action="store_true", help="open the pixel-based ArUco tracking window")
    parser.add_argument("--yolo-weights", type=Path, help="local YOLO detection checkpoint (.pt or .onnx)")
    parser.add_argument("--camera-link", default=DEFAULT_CAMERA_LINK,
                        choices=("base_link", "base_yaw_link", "lower_arm_link", "elbow_link",
                                 "upper_arm_link", "wrist_link", "wrist_flange"),
                        help="arm link that carries the camera")
    parser.add_argument("--camera-xyz", type=float, nargs=3, default=DEFAULT_CAMERA_XYZ,
                        metavar=("X", "Y", "Z"), help="camera lens position relative to its link, metres")
    parser.add_argument("--camera-rpy", type=float, nargs=3, default=DEFAULT_CAMERA_RPY,
                        metavar=("ROLL", "PITCH", "YAW"), help="camera orientation relative to its link, degrees")
    parser.add_argument("--camera-vfov", type=float, default=DEFAULT_CAMERA_FOV,
                        metavar="DEGREES", help="vertical field of view of the simulated camera")
    parser.add_argument("--no-arm-camera", "--no-wrist-camera", dest="no_wrist_camera",
                        action="store_true", help="hide the camera feed at startup")
    parser.add_argument("--render-benchmark", type=int, metavar="FRAMES")
    parser.add_argument("--screenshot", metavar="PNG")
    args = parser.parse_args()
    if args.shoulder_backlash_deg is None:
        args.shoulder_backlash_deg = .55 if args.backlash_benchmark or args.reversal_benchmark else 0.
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
