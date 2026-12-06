#!/usr/bin/env python3
"""Mac webcam demo: is the person's torso purple?

Uses MediaPipe Pose (same as gesture_test.py) to find the shoulders and hips,
then astronaut_autonomy.purple_core to measure how purple the torso is.

    source .venv-gesture/bin/activate
    python purple_demo.py                 # live webcam, press q to quit
    python purple_demo.py --image me.jpg  # one photo instead of the webcam
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import mediapipe as mp

sys.path.insert(0, str(Path(__file__).parent / "src" / "astronaut_autonomy"))
from astronaut_autonomy.purple_core import (  # noqa: E402
    is_purple_torso,
    purple_fraction,
)

# MediaPipe landmark index -> COCO index used by purple_core.
MEDIAPIPE_TO_COCO = {11: 5, 12: 6, 23: 11, 24: 12}


def to_coco_pose(landmarks, width: int, height: int):
    """Convert MediaPipe's normalized landmarks to a 17x3 pixel-space pose."""
    pose = [[0.0, 0.0, 0.0] for _ in range(17)]
    for mp_index, coco_index in MEDIAPIPE_TO_COCO.items():
        point = landmarks[mp_index]
        pose[coco_index] = [point.x * width, point.y * height, point.visibility]
    return pose


def annotate(frame, pose_results, min_fraction: float) -> None:
    height, width = frame.shape[:2]
    if pose_results.pose_landmarks is None:
        text, color = "NO PERSON", (200, 200, 200)
    else:
        pose = to_coco_pose(pose_results.pose_landmarks.landmark, width, height)
        fraction = purple_fraction(frame, pose)
        if fraction is None:
            text, color = "TORSO NOT VISIBLE", (0, 200, 255)
        elif is_purple_torso(frame, pose, min_fraction=min_fraction):
            text, color = f"PURPLE  {fraction:.0%}", (0, 255, 0)
        else:
            text, color = f"NOT PURPLE  {fraction:.0%}", (0, 0, 255)
    cv2.rectangle(frame, (0, 0), (width, 50), (0, 0, 0), -1)
    cv2.putText(frame, text, (10, 35), cv2.FONT_HERSHEY_SIMPLEX, 1.0, color, 2)
    print(text)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", type=int, default=0, help="webcam index")
    parser.add_argument("--image", help="test one image instead of the webcam")
    parser.add_argument(
        "--min-fraction",
        type=float,
        default=0.4,
        help="fraction of torso pixels that must be purple (0-1)",
    )
    args = parser.parse_args()

    with mp.solutions.pose.Pose(model_complexity=0) as pose_model:
        if args.image:
            frame = cv2.imread(args.image)
            if frame is None:
                print(f"cannot read image: {args.image}")
                return 1
            results = pose_model.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            annotate(frame, results, args.min_fraction)
            cv2.imshow("purple demo", frame)
            cv2.waitKey(0)
            return 0

        camera = cv2.VideoCapture(args.camera)
        if not camera.isOpened():
            print("cannot open camera; allow camera access for Terminal in "
                  "System Settings > Privacy & Security > Camera")
            return 1
        while True:
            ok, frame = camera.read()
            if not ok:
                break
            results = pose_model.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            annotate(frame, results, args.min_fraction)
            cv2.imshow("purple demo (q to quit)", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        camera.release()
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
