# Make the Gazebo camera feeds match the rover

Use this plan to build and check the images that operators see in ROS 2 Jazzy and Gazebo Harmonic. Start with the [camera setup guide](gazebo-cameras.md) and the [vendor specifications](camera-optical-specs.md). Vendor data gives you a starting projection. Use recordings from the installed cameras to tune the effects in this guide.


This is the planned image path. Run the whole path when you test the operator display.

```mermaid
flowchart LR
    A["Rover and mount pose"] --> B["Gazebo scene render"]
    B --> C["Lens projection and exposure"]
    C --> D["Sensor noise and image processing"]
    D --> E["Stream crop, encode, and transport"]
    E --> F["Operator display"]
```

## Lens distortion

**Keep Ogre2 and apply calibrated distortion in an image processing stage.** In a headless Gazebo Sim 8.15.0 test, Ogre2 logged that its Brown distortion pass was unavailable. The sensor still published the configured coefficient in `CameraInfo`. A nonzero `D` alone cannot tell you whether the image was distorted. Keep the Gazebo source image and its calibration undistorted. Publish the final raw image with its own matching camera model. [Harmonic versions](https://gazebosim.org/docs/harmonic/install/) · [Gazebo camera source](https://github.com/gazebosim/gz-sensors/blob/gz-sensors8/src/CameraSensor.cc) · [Gazebo distortion pass](https://github.com/gazebosim/gz-sensors/blob/gz-sensors8/src/ImageBrownDistortionModel.cc) · [ROS CameraInfo](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/CameraInfo.msg)

1. Lock the camera mode, crop, and focus. Take sharp checkerboard or ChArUco images at several angles and distances. Cover all four corners. Fit a Brown model first for the standard lenses. For the Pi Wide, compare Brown and OpenCV's equidistant model with held-out images. Check corner error separately from center error. The vendor's field of view does not specify a distortion model. [OpenCV calibration](https://legacy-docs.opencv.org/4.x/d9/d0c/group__calib3d.html) · [OpenCV fisheye model](https://legacy-docs.opencv.org/4.x/db/d58/group__calib3d__fisheye.html)
2. Make a lookup table once per mode. For each output pixel in the distorted image, use the fitted model to find the corresponding undistorted ray. Use `cv::undistortPoints` for Brown or `cv::fisheye::undistortPoints` for equidistant. Project the ray with the virtual source camera's intrinsics and use `cv::remap` to sample that image. Give the source render enough field of view and resolution to cover the mapped corners. Use a wider ray-based or multi-view render if one perspective image cannot cover them. [OpenCV geometric transforms](https://legacy-docs.opencv.org/4.x/da/d54/group__imgproc__transform.html)
3. Compare rendered target points with OpenCV's forward projection over the whole frame. Check line curvature, corner coverage, and image orientation. Give the output `CameraInfo` the fitted `K`, distortion model and `D`, and the corresponding rectified projection `P`. Update calibration when switching crop, resolution, or focus profile. A Brown `plumb_bob` fit stores `D` in the order `[k1, k2, p1, p2, k3]`. [ROS CameraInfo](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/CameraInfo.msg)

## Shake, exposure blur, and rolling shutter

1. **Start with the physical mount.** Attach each camera to its real chassis or 0596 arm link. Tune wheel contact, wheel radius, and arm motion enough to produce useful camera motion. A rigid mount then follows the rover over bumps and through arm moves.
2. **Add movement of the bracket when you have data.** Record the camera looking at a fixed target during stationary operation, driving, bumps, and arm moves. Log synchronized IMUs on the camera mount and its parent link if possible. Use the target to check image motion and the IMUs to find repeatable frequencies. Sample the IMUs above twice the highest frequency of interest, with margin and filtering before downsampling. Fit the relative translation and rotation of the mount. Use a trace or a damped response driven by simulated chassis or arm motion. Apply this residual to the camera pose in simulation time. Use a compliant joint with measured spring and damping values if mount flex must affect the physics. [SDFormat joint dynamics](https://sdformat.org/spec/1.10/joint/)
3. **Use exposure time for blur.** Render samples across the exposure and average linear light before tone mapping. Include scene motion as well as camera motion, so nearby objects can move across the background. A prototype can use a depth-aware warp for small motions. Compare it with extra renders near occlusions and close objects. Select the number of samples using a moving-edge test.
4. **Use row timing for rolling shutter.** For top-to-bottom readout, the exposure for sensor row `y` starts at `t0 + y × line_delay`. Reverse the row order for bottom-to-top readout. Apply the timing in sensor coordinates before output crop, resize, or flip. Each row integrates light for the measured exposure time. For global shutter, all rows share one exposure interval. Measure line delay for each active mode with a timed flashing target or moving checkerboard. The frame period and line delay describe different events. [Rolling Shutter Camera Calibration](https://openaccess.thecvf.com/content_cvpr_2013/html/Oth_Rolling_Shutter_Camera_2013_CVPR_paper.html)

Use one render for the rigid, instantaneous baseline. For a first timing implementation, render at a small set of shared times and take a group of rows from the appropriate render for each exposure sample. Select the group height using the pixel error on a moving target. Assign row timing to the **distorted sensor image**. A remap after slicing ideal image rows can give the wrong exposure times around the edges. Keep one fast profile and enable the extra rendering only where it affects an operator task.

## Grain, gain, and the image pipeline

Gazebo has an inexpensive test effect. Put this block inside `<camera>`. The values exercise the effect and are arbitrary. Harmonic's Ogre2 shader adds shared noise to the color channels and applies a nonlinear transform to the noise sample. Measure the output variance if you use it for a test. [SDFormat camera noise](https://sdformat.org/spec/1.10/sensor/) · [Ogre2 Gaussian noise shader](https://github.com/gazebosim/gz-rendering/blob/gz-rendering8/ogre2/src/media/materials/programs/GLSL/gaussian_noise_fs.glsl)

```xml
<noise>
  <type>gaussian</type>
  <mean>0</mean>
  <stddev>0.02</stddev>
</noise>
```

For a calibrated feed, leave the Gazebo noise off and choose a model that matches the data you can capture.

| Reference data | Simulate |
| --- | --- |
| Linear sensor data at locked exposure and gain | Scale the accumulated light to expected photoelectrons. Sample Poisson shot noise, add read noise, and apply the measured black level, saturation, and quantization. Use a stable per-pixel offset and gain map if the dark and flat frames show fixed pattern. Apply the camera's image processing after this stage. |
| Processed USB or Pi video | Fit noise in the decoded pixel values by brightness, channel, and gain. Use repeated dark and evenly lit frames to separate pixel patterns from frame-to-frame noise. Use frame-pair differences divided by √2 to estimate temporal noise when successive samples are independent. Check correlation and obvious codec artifacts before fitting. Treat the result as an output model. |

Record dark frames and flat fields at several light levels with exposure and gain locked. Save the exposure, gain, mode, and temperature when available. If the only reference is a compressed stream, note which artifacts are already present. Apply the fitted residual before a simulated encoder only if you have isolated the sensor and image processing noise from compression. [EMVA 1288 measurement standard](https://www.emva.org/standards-technology/emva-1288/)

## Match the competition feed

| Camera | What to check first |
| --- | --- |
| Arducam B0292 | Color and rolling shutter. Confirm the USB output mode, active crop, and row timing. Record the exposure and gain response in sun and shade. |
| AndyMark am-5749 | Monochrome and global shutter. Use one exposure interval for all rows. Match the grayscale response, exposure blur, and any scaling or encoding the USB path applies. |
| Pi Camera Module 3 | Color and rolling shutter. Confirm Standard or Wide, IR filter variant, active sensor mode, and HDR setting. Start with a locked focus for the geometry test. If the competition camera uses autofocus, record how long it takes to settle and how the projection changes with focus. A NoIR profile needs a reference capture under the intended lighting to match its color response. |

See the [camera optical specifications](camera-optical-specs.md) and [Raspberry Pi camera software guide](https://www.raspberrypi.com/documentation/accessories/camera-software.html) for reference.

- **Field conditions.** Recreate sun angle, terrain contrast, shadows, and the rover parts that block the view. Record a sun-to-shade transition to tune exposure and white balance. Compare flat fields for lens shading and an angled edge for sharpness. Add flare, HDR response, or dust on the lens when the reference video shows it affects the task.
- **Compression.** Feed simulated frames into the competition video path after the capture boundary. Terra's [USB publisher](../../src/usb_camera_publisher/usb_camera_publisher/publisher.py) requests 640 × 480 MJPEG from V4L2, decodes it, applies the configured crop, and encodes H.264. It can use the Jetson encoder when that option is active and the GStreamer elements are present. Match this path for cameras that use it. Check if MJPEG artifacts matter before adding a simulated MJPEG stage. Use the deployed pipeline for each Pi feed. [GStreamer x264 encoder](https://gstreamer.freedesktop.org/documentation/x264/index.html)
- **Delay and dropped frames.** Film a flashing light and the operator screen together with a high-speed camera. Compare frame rate, median and 95th-percentile capture-to-display delay, and gaps under normal and congested conditions. Use bounded queues and reproduce observed bursts and stalls. Keep each image header tied to its capture time. Release delayed frames later and keep the image, `CameraInfo`, and optical transform consistent at the capture stamp. [ROS CameraInfo](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/CameraInfo.msg) · [GStreamer queues](https://gstreamer.freedesktop.org/documentation/coreelements/queue.html)

## Bring up and verify

1. Bring up one camera at its target mode. Check its stationary target, crop, and image projection. Route it to the existing operator display.
2. Record a scripted route with a stationary hold, a turn, a bump, an arm move, a near object, and a strong light change. Use the same scenes and timing on the simulated rover. Save both the camera output and the operator view.
3. Compare held-out corner error, feature-motion amplitude and frequency, blur width, rolling-shutter skew, per-channel noise versus brightness, and display delay. Set tolerances from repeat runs and from errors that operators can see or that affect their task.
4. Run all competition feeds together. Record real-time factor, effective frame rates, dropped frames, and CPU and GPU load. Cache remap tables, keep queues bounded, and profile before moving image effects to the GPU. Test the same workload on Jetson when it is available.

Keep one profile per mounted camera and capture mode. Store the source and status of its geometry, timing, noise, and stream settings. Mark values as nominal or measured. Leave unknown effects off in the default profile until you have a trace or a reference clip to tune them. While waiting for hardware, use a repeatable bump and a moving checkerboard as test inputs. Use a known lens model and known shutter timing in a test profile to check the implementation. For example, test blur with a target that moves 300 pixels per second during a 10 ms exposure. Its projected path during exposure is 3 pixels.
