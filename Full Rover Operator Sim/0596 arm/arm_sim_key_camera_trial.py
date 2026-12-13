"""Measure visible practice-lock tags from actual rendered arm-camera pixels."""

import json
from time import perf_counter

import cv2
import numpy as np

from arm_sim_capture import CapturePose
from arm_sim_key import lock_markers, solve_key_jog
from arm_sim_view import pg
from arm_sim_vision import TagDetector, tag_in_base


def run(arm, view, task):
    width, height = view.camera_size
    detector = TagDetector(width, height, view.camera.fov, .01, view.camera.horizontal_fov)
    truth = {identifier: center + [-.0002, 0., 0.]
             for destination in (False, True) for identifier, center in lock_markers(task.fixture, destination)}
    poses = [
        ("source_approach", False, task.fixture.panel_center + [-.11, -.07, .015]),
        ("transfer_high", True, task.fixture.panel_center + [-.11, .025, .08]),
        ("destination_near_high", True, task.fixture.panel_center + [-.065, .075, .055]),
    ]
    destination = task.fixture.lock(True)
    poses.extend([
        ("destination_approach", True, destination + [-.11, 0., .015]),
        ("destination_lateral", True, destination + [-.11, .020, .015]),
        ("destination_farther", True, destination + [-.15, 0., .015]),
    ])
    target_ids = {dest: {i for i, _ in lock_markers(task.fixture, dest)} for dest in (False, True)}
    for pose_name, target_lock, target in poses:
        q = solve_key_jog(arm, np.zeros(6), target, np.eye(3))
        if q is None:
            raise RuntimeError("Camera benchmark pose out of reach")
        links, point, attitude, _ = arm.forward(q)
        task.update(point, attitude)
        # One request per pose: draw_scene continuously submits frames and may
        # return an earlier pose's pending image when moving to the next target.
        lens, frame = view.camera.pose(links[view.camera_link])
        view.draw_feed(links, point, lens, frame)
        packet = view.capture_camera(perf_counter(), lens, frame, None)
        deadline = perf_counter() + 2.
        while packet is None and perf_counter() < deadline:
            pg.event.pump()
            view.present(cap=120)
            packet = view.poll_camera()
        if packet is None:
            raise RuntimeError("Camera benchmark got no frame")
        stamp, pixels, lens, frame = packet
        # Inject a 60 ms consumer delay while the base joint is rotating at 30 degrees/s.
        velocity = np.deg2rad([30., 0., 0., 0., 0., 0.])

        def pose(angles):
            return view.camera.pose(arm.forward(angles)[0][view.camera_link])

        feedback = CapturePose()
        for dt in (-.010, .010, .060):
            feedback.add(stamp + dt, q + dt * velocity)
        paired = feedback.ready(stamp + .060, pose, packet)
        late_pose = pose(q + .060 * velocity)
        image = np.frombuffer(pixels, np.uint8).reshape(height, width, 3)
        gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 1.2)
        masked = gray.copy()
        masked[height//2:, :width//2] = 100
        optical_to_base = frame[:, [1, 2, 0]] * [-1., -1., 1.]
        for name, test_image in (("clean", gray), ("blur", blur), ("occluded", masked)):
            detections = detector.detect(test_image, include_rotation=True)
            position_errors, roll_errors, ids = [], [], []
            capture_errors, arrival_errors = [], []
            target_lateral_errors = []
            for identifier, _, position, _, orientation in detections:
                if identifier in truth:
                    ids.append(identifier)
                    observed = tag_in_base(position, lens, frame)
                    position_errors.append(1000 * np.linalg.norm(observed - truth[identifier]))
                    capture_error = tag_in_base(position, *paired[2:]) - truth[identifier]
                    capture_errors.append(1000 * np.linalg.norm(capture_error))
                    if identifier in target_ids[target_lock]:
                        target_lateral_errors.append(1000 * np.linalg.norm(capture_error[1:]))
                    arrival_errors.append(1000 * np.linalg.norm(tag_in_base(position, *late_pose) - truth[identifier]))
                    up = (optical_to_base @ orientation)[:, 1]
                    roll_errors.append(abs(np.rad2deg(np.arctan2(up[1], up[2]))))
            print(json.dumps({
                "resolution": [width, height], "condition": name, "pose": pose_name,
                "target_lock": "destination" if target_lock else "source",
                "target_lock_tags": sorted(target_ids[target_lock].intersection(ids)),
                "target_tag_lateral_p95_mm": (round(float(np.percentile(target_lateral_errors, 95)), 2)
                                              if target_lateral_errors else None),
                "range_mm": round(float(1000 * np.linalg.norm(task.fixture.panel_center - lens)), 1),
                "lock_tags": ids,
                "position_p95_mm": round(float(np.percentile(position_errors, 95)), 2) if ids else None,
                "capture_pose_p95_mm": round(float(np.percentile(capture_errors, 95)), 2) if ids else None,
                "arrival_pose_p95_mm_at_60ms": round(float(np.percentile(arrival_errors, 95)), 2) if ids else None,
                "roll_p95_deg": round(float(np.percentile(roll_errors, 95)), 2) if ids else None,
            }), flush=True)
