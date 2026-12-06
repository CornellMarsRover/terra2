#!/usr/bin/env python3
"""Check a USB camera on any computer, no ROS needed. Press q to quit.

    python3 camera_preview.py                 camera 0
    python3 camera_preview.py --camera 1      another camera
    python3 camera_preview.py --marker 0.03   tags with a 3 cm black square
"""

import argparse
import sys

import cv2

from autonomous_typing_package.vision import TagDetector, annotate

# Same numbers as config/typing.yaml.
CAMERA_MATRIX = [518.08, 0.0, 345.59, 0.0, 524.63, 259.48, 0.0, 0.0, 1.0]


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--camera", default="0", help="number or device path")
    parser.add_argument("--marker", type=float, default=0.02, help="tag size in meters")
    args = parser.parse_args()

    source = int(args.camera) if args.camera.isdigit() else args.camera
    capture = cv2.VideoCapture(source)
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    detector = TagDetector(args.marker, CAMERA_MATRIX, [0.0] * 5)
    misses = 0
    while misses < 30:
        ok, frame = capture.read()
        if not ok:
            misses += 1
            cv2.waitKey(30)
            continue
        misses = 0
        size = f"{frame.shape[1]}x{frame.shape[0]}"
        note = size if size == "640x480" else f"{size}: DEPTH IS WRONG, need 640x480"
        tags = detector.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        cv2.imshow("wrist camera", annotate(frame, tags, detector.camera_matrix, note))
        if cv2.waitKey(1) & 0xFF == ord("q"):
            return
    sys.exit(f"No video from camera {args.camera}. Try another --camera number.")


if __name__ == "__main__":
    main()
