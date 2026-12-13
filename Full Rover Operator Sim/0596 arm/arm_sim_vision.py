"""Pixel-only tag detection and a separate viewer for an arm-mounted camera."""

from queue import Empty, Full
import multiprocessing as mp
from dataclasses import dataclass
from time import perf_counter

import cv2
import numpy as np
from arm_sim_assist import BUTTON_LABEL, MAX_OBSERVATION_AGE, Observation
from arm_sim_yolo import ObjectDetector
from arm_sim_camera import MARKERS, pinhole_matrix


WINDOW = "Terra | Arm Camera Tag Tracking"


class TagDetector:
    def __init__(self, width, height, vertical_fov, tag_size, horizontal_fov=None):
        self.intrinsics = pinhole_matrix(width, height, vertical_fov, horizontal_fov)
        aruco = cv2.aruco
        parameters = (aruco.DetectorParameters() if hasattr(aruco, "ArucoDetector")
                      else aruco.DetectorParameters_create())
        parameters.cornerRefinementMethod = aruco.CORNER_REFINE_APRILTAG
        dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        self.detector = (aruco.ArucoDetector(dictionary, parameters).detectMarkers
                         if hasattr(aruco, "ArucoDetector") else
                         lambda gray: aruco.detectMarkers(gray, dictionary, parameters=parameters))
        half = tag_size / 2
        self.square = np.array([[-half, half, 0], [half, half, 0],
                                [half, -half, 0], [-half, -half, 0]])

    def detect(self, gray, include_rotation=False):
        """Return IDs and optical-frame poses using only image pixels and calibration."""
        corners, ids, _ = self.detector(gray)
        if ids is None:
            return []
        detections = []
        for tag_id, corner in zip(ids.ravel(), corners, strict=True):
            count, rotations, positions, _ = cv2.solvePnPGeneric(
                self.square, corner.reshape(4, 2), self.intrinsics, None,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            candidates = []
            for rvec, tvec in zip(rotations[:count], positions[:count], strict=True):
                rotation, _ = cv2.Rodrigues(rvec)
                xyz = tvec.ravel()
                if np.any((self.square @ rotation.T + xyz)[:, 2] <= 0):
                    continue
                reprojected, _ = cv2.projectPoints(self.square, rvec, tvec, self.intrinsics, None)
                residual = reprojected.reshape(4, 2) - corner.reshape(4, 2)
                error = np.sqrt(np.mean(np.sum(residual**2, axis=1)))
                if np.isfinite(error):
                    candidates.append((error, xyz, rotation))
            if candidates:
                error, xyz, rotation = min(candidates, key=lambda item: item[0])
                detection = (int(tag_id), corner, xyz, error)
                detections.append((*detection, rotation) if include_rotation else detection)
        return sorted(detections, key=lambda item: item[0])


def tag_in_base(position_optical, lens_base, camera_in_base):
    """OpenCV right/down/forward to camera forward/left/up, then into arm base."""
    right, down, forward = position_optical
    return lens_base + camera_in_base @ np.array([forward, -right, -down])



def panel_button_reference(samples, captured_at, camera_origin):
    """Infer the selected button from fresh poses on the known practice panel."""
    button_y, button_z, button_depth = next(marker[1:4] for marker in MARKERS if marker[0] == 42)
    markers = {marker[0]: marker[1:4] for marker in MARKERS if marker[0] != 42}
    candidates = []
    for identifier, center, rotation, error in samples:
        if identifier in markers and error <= .5:
            y, z, depth = markers[identifier]
            # Printed right is -Y, printed up is +Z, and the normal is -X at panel home.
            offset = np.array([y - button_y, button_z - z, button_depth - depth])
            candidates.append((error, center + rotation @ offset, rotation[:, 2]))
    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])
    _, center, normal = candidates[0]
    if any(np.linalg.norm(position - center) > .02 for _, position, _ in candidates[1:]):
        return None
    center = np.mean([position for _, position, _ in candidates], axis=0)
    return Observation(captured_at, BUTTON_LABEL, camera_origin, center, normal=normal,
                       lateral_deadband=.0025, correction_gain=.35)

@dataclass(frozen=True)
class Target:
    label: str
    box: np.ndarray
    observation: Observation
    outline: np.ndarray | None = None
    error: float = 0.
    base_position: np.ndarray | None = None


def overlap(a, b):
    top = np.maximum(a[:2], b[:2])
    bottom = np.minimum(a[2:], b[2:])
    intersection = np.prod(np.maximum(0., bottom - top))
    union = np.prod(a[2:] - a[:2]) + np.prod(b[2:] - b[:2]) - intersection
    return intersection / union if union > 0 else 0.


def publish_latest(queue, value):
    try:
        queue.put_nowait(value)
    except Full:
        try:
            queue.get_nowait()
            queue.put_nowait(value)
        except (Empty, Full):
            pass


def display_stream(frames, targets, poses, stop, width, height, vertical_fov, tag_size, weights,
                   panel_fallback, landmarks=None, horizontal_fov=None):
    detector = TagDetector(width, height, vertical_fov, tag_size, horizontal_fov)
    objects = ObjectDetector(weights)
    cv2.setNumThreads(1)
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    # Keep the two windows visible side by side on a normal desktop.
    cv2.moveWindow(WINDOW, 1100, 80)
    cv2.imshow(WINDOW, np.zeros((height * 2 + 70, width * 2, 3), dtype=np.uint8))
    selection = None
    visible = []
    next_object_frame = 0.

    def select(event, x, y, flags, parameter):
        nonlocal selection
        if event == cv2.EVENT_RBUTTONDOWN:
            selection = None
        elif event == cv2.EVENT_LBUTTONDOWN:
            point = np.array([x / 2, y / 2])
            hits = [item for item in visible if np.all(item.box[:2] <= point)
                    and np.all(point <= item.box[2:])]
            selection = min(hits, key=lambda item: np.prod(item.box[2:] - item.box[:2]),
                            default=None)

    cv2.setMouseCallback(WINDOW, select)
    try:
        while not stop.is_set():
            try:
                captured_at, pixels, lens_base, camera_in_base, *estimate = frames.get(timeout=.025)
            except Empty:
                pass
            else:
                rgb = np.frombuffer(pixels, dtype=np.uint8).reshape(height, width, 3)
                gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
                bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                now = perf_counter()
                estimated_lens, estimated_frame = estimate[0] if estimate else (lens_base, camera_in_base)
                if now >= next_object_frame:
                    objects.submit((bgr, (captured_at, estimated_lens, estimated_frame)))
                    next_object_frame = now + .20
                visible = []
                pose_array = []
                landmark_array = []
                panel_samples = []
                optical = camera_in_base[:, [1, 2, 0]] * [-1, -1, 1]
                estimated_optical = estimated_frame[:, [1, 2, 0]] * [-1, -1, 1]
                for tag_id, corner, optical_xyz, error, rotation in detector.detect(gray, include_rotation=True):
                    outline = corner.reshape(4, 2)
                    box = np.r_[outline.min(axis=0), outline.max(axis=0)]
                    label = BUTTON_LABEL if tag_id == 42 else f"Tag {tag_id}"
                    xyz = tag_in_base(optical_xyz, lens_base, camera_in_base)
                    rotation_base = optical @ rotation
                    if error <= .75:
                        feedback = tag_in_base(optical_xyz, estimated_lens, estimated_frame)
                        normal = estimated_optical @ rotation[:, 2]
                        visible.append(Target(label, box, Observation(
                            captured_at, label, estimated_lens, feedback, normal=normal), outline, error,
                            base_position=xyz))
                        pose_array.append((tag_id, xyz, rotation_base))
                        if landmarks is not None:
                            landmark_array.append((tag_id, optical_xyz.copy(), error))
                        panel_samples.append((tag_id, feedback, estimated_optical @ rotation, error))
                if poses is not None:
                    publish_latest(poses, (captured_at, pose_array))
                if landmarks is not None:
                    publish_latest(landmarks, (captured_at, landmark_array))
                if objects.result is not None:
                    (stamp, origin, frame), boxes = objects.result
                    # Suppress an older box if the moving camera no longer matches its image.
                    if (now - stamp <= MAX_OBSERVATION_AGE and np.linalg.norm(origin - estimated_lens) < .02
                            and np.trace(frame.T @ estimated_frame) > 1 + 2*np.cos(np.deg2rad(3))):
                        fx, fy = detector.intrinsics[0, 0], detector.intrinsics[1, 1]
                        for label, box, _ in boxes:
                            u, v = (box[:2] + box[2:]) / 2 - detector.intrinsics[:2, 2]
                            bearing = frame @ np.array([1., -u / fx, -v / fy])
                            bearing /= np.linalg.norm(bearing)
                            visible.append(Target(label, box, Observation(stamp, label, origin,
                                                                        bearing, bearing_only=True)))
                active = None
                if selection is not None:
                    candidates = [item for item in visible if item.label == selection.label
                                  and item.observation.bearing_only == selection.observation.bearing_only]
                    if selection.observation.bearing_only:
                        matches = [item for item in candidates if overlap(item.box, selection.box) >= .30]
                        active = matches[0] if len(matches) == 1 else None
                        if active is None and now - selection.observation.captured_at > MAX_OBSERVATION_AGE:
                            selection = None
                    else:
                        active = candidates[0] if len(candidates) == 1 else None
                    if active is not None:
                        selection = active
                fallback = None
                if (panel_fallback and active is None and selection is not None
                        and selection.label == BUTTON_LABEL and not selection.observation.bearing_only):
                    fallback = panel_button_reference(panel_samples, captured_at, estimated_lens)
                publish_latest(targets, fallback if active is None else active.observation)
                display = cv2.resize(bgr, None, fx=2, fy=2,
                                     interpolation=cv2.INTER_NEAREST)
                tags = [item for item in visible if not item.observation.bearing_only][:3]
                canvas = cv2.copyMakeBorder(display, 0, 50 + 23 * len(tags), 0, 0,
                                            cv2.BORDER_CONSTANT, value=(34, 29, 25))
                selected = "Click a detection to select" if selection is None else (
                    f"Selected: {selection.label}" + (" (panel reference)" if fallback is not None else
                                                    " (out of view)" if active is None else ""))
                cv2.putText(canvas, selected, (14, height * 2 + 19),
                            cv2.FONT_HERSHEY_SIMPLEX, .54, (196, 204, 201), 1, cv2.LINE_AA)
                status = objects.status.replace("·", "-")
                cv2.putText(canvas, status + "  |  Right-click to clear", (14, height * 2 + 40),
                            cv2.FONT_HERSHEY_SIMPLEX, .46, (185, 195, 191), 1, cv2.LINE_AA)
                for item in visible:
                    color = (58, 223, 255) if item is active else (115, 232, 113)
                    top, bottom = np.rint(item.box.reshape(2, 2) * 2).astype(np.int32)
                    if item.outline is None:
                        cv2.rectangle(canvas, tuple(top), tuple(bottom), color, 2)
                    else:
                        outline = np.rint(item.outline * 2).astype(np.int32)
                        cv2.polylines(canvas, [outline], True, color, 2, cv2.LINE_AA)
                    cv2.putText(canvas, item.label, (top[0], max(14, top[1] - 5)),
                                cv2.FONT_HERSHEY_SIMPLEX, .57, color, 2, cv2.LINE_AA)
                for row, item in enumerate(tags):
                    x, y, z = item.base_position * 1000
                    text = f"{item.label}   Base mm   X {x:7.1f}  Y {y:7.1f}  Z {z:7.1f}    {item.error:.2f} px RMS"
                    cv2.putText(canvas, text, (14, height * 2 + 61 + row * 23),
                                cv2.FONT_HERSHEY_SIMPLEX, .51, (235, 235, 235), 1, cv2.LINE_AA)
                cv2.imshow(WINDOW, canvas)
            if cv2.waitKey(1) == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        cv2.destroyAllWindows()


class VisionStream:
    def __init__(self, width, height, vertical_fov, tag_size, weights=None, publish_poses=False, panel_fallback=True, publish_landmarks=False, *, horizontal_fov=None):
        context = mp.get_context("spawn")
        self.frames = context.Queue(maxsize=1)
        self.targets = context.Queue(maxsize=1)
        self.poses = context.Queue(maxsize=1) if publish_poses else None
        self.landmarks = context.Queue(maxsize=1) if publish_landmarks else None
        self.stop = context.Event()
        self.process = context.Process(
            target=display_stream, args=(self.frames, self.targets, self.poses, self.stop, width, height,
                                         vertical_fov, tag_size, weights, panel_fallback, self.landmarks, horizontal_fov),
            daemon=True,
        )
        self.process.start()

    def alive(self):
        return self.process.is_alive()

    def send(self, frame):
        publish_latest(self.frames, frame)

    def read_target(self, previous):
        try:
            return self.targets.get_nowait()
        except Empty:
            return previous

    def read_poses(self):
        if self.poses is None:
            return None
        try:
            return self.poses.get_nowait()
        except Empty:
            return None

    def read_landmarks(self):
        if self.landmarks is None:
            return None
        try:
            return self.landmarks.get_nowait()
        except Empty:
            return None

    def close(self):
        self.stop.set()
        self.process.join(timeout=.5)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join()
        self.frames.cancel_join_thread()
        self.frames.close()
        self.targets.close()
        if self.poses is not None:
            self.poses.close()
        if self.landmarks is not None:
            self.landmarks.close()
