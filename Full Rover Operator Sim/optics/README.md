# Optics

Place camera and depth sensor models here. Record each sensor’s mount frame, field of view, image size, and update rate.

See the [existing ROS perception interfaces](../../docs/simulation.md#interfaces-for-the-full-rover) and [camera calibration files](../../calib_dir/) for reference.

Use the [Gazebo camera setup guide](gazebo-cameras.md) to create a profile for each competition camera.

See the [camera optical specifications](camera-optical-specs.md) for the Arducam B0292, AndyMark am-5749, and Raspberry Pi Camera Module 3 variants. The reference includes nominal Gazebo intrinsics and the measurements still needed for calibration.

Use the [Gazebo camera fidelity guide](camera-fidelity.md) to model lens distortion, vibration, shutter timing, image noise, and the competition video path.

## Camera and ArUco demo

Run the demo from the repository root.

```sh
python "Full Rover Operator Sim/optics/run-camera-demo.py"
```

Open [the local camera demo](http://127.0.0.1:8765). If Python cannot import OpenCV or lacks `ArucoDetector`, install OpenCV 4.7 or newer in your Python environment with `python -m pip install "opencv-python>=4.7"`. On systems that use `python3`, use that command in both steps.

The demo shows all three cameras side by side with a baseline and an effects view for each one. Look for tags **12** and **27**. OpenCV identifies each visible tag from the rendered pixels and runs `solvePnP` with its corners and known size. The overlays show the tag ID, its camera-relative XYZ in metres, its rotation vector in radians, and the reprojection RMS in pixels. The page samples all six views at 10 Hz and displays the measured result rate. The rate can drop when rendering or detection falls behind.

Pause or scrub to about **4.2 seconds** to compare the effects of a bump on detection and pose. The synthetic scene uses nominal fields of view and illustrative effect strengths. You can also open [camera-demo.html](camera-demo.html) directly for the offline visual comparison. Start the local server to enable tracking.
