# Set up cameras in Gazebo Harmonic

Create one profile per camera position. Record the exact camera and lens, video mode, calibration source, mount pose, and ROS topics. Label values from the vendor or another unit as nominal. A model number alone cannot give you the calibration of your individual unit.

| What to collect | Where it goes |
| --- | --- |
| Resolution, frame rate, and pixel format for the competition stream | `<image>` and `<update_rate>` |
| Focal lengths, principal point, and skew from the calibration matrix `K` | `<camera><lens><intrinsics>` in pixels |
| Raw lens distortion | Apply the fitted model in the [image processing stage](camera-fidelity.md#lens-distortion) when using Ogre2. |
| Camera position and orientation from CAD | Sensor `<pose>` relative to the chassis or arm link. Use metres and radians. |
| The image, calibration, and frame names used by ROS | Bridge the image and `CameraInfo` topics. Publish the matching optical transform in TF. |

Get a vendor calibration, an earlier ROS `CameraInfo` recording, or a calibration for another unit with the same lens and video mode. Reuse the [Terra calibration files](../../calib_dir/) only after you confirm which camera and mode produced them. If the vendor supplies only field of view, use `fx = W / (2 tan(HFOV / 2))` and `fy = H / (2 tan(VFOV / 2))` for a rectilinear lens. Use radians and start with a centered principal point. A diagonal field of view or a fisheye lens needs the corresponding projection model.

## Example sensor

These are example values for a 640 × 480 rectilinear camera. Replace them with the profile for your camera. Put the block inside the link that carries the camera. The world needs the Gazebo Sensors system to render the feed.

```xml
<sensor name="front_camera" type="camera">
  <pose>0 0 0 0 0 0</pose>
  <always_on>true</always_on>
  <update_rate>30</update_rate>
  <topic>/sim/front/image_raw</topic>
  <camera>
    <camera_info_topic>/sim/front/camera_info</camera_info_topic>
    <optical_frame_id>front_camera_optical_frame</optical_frame_id>
    <horizontal_fov>1.3495</horizontal_fov>
    <image><width>640</width><height>480</height><format>R8G8B8</format></image>
    <clip><near>0.03</near><far>100</far></clip>
    <lens>
      <intrinsics><fx>400</fx><fy>400</fy><cx>320</cx><cy>240</cy><s>0</s></intrinsics>
    </lens>
  </camera>
</sensor>
```

If the feed is rectified, use the rectified projection and leave the rendered image free of raw lens distortion. For a raw feed on Ogre2, apply the calibrated image remap and publish its matching distortion model. Gazebo can report nonzero distortion coefficients even when Ogre2 skips the render pass. For stereo, set both camera poses and check the baseline and each eye’s `P` matrix. Keep the image and `CameraInfo` in the same crop and resolution. A crop shifts `cx` and `cy` by its left and top offsets. Resizing scales the focal lengths and principal point with the image. Match the optical frame convention with the ROS transform. [SDFormat camera reference](https://sdformat.org/spec/1.10/sensor/) · [Gazebo Harmonic camera features](https://github.com/gazebosim/gz-harmonic/blob/main/highlights.md)

## Check the operator feed

Run `gz sdf -k` on the assembled SDF. Bridge the image and `CameraInfo`, then inspect the reported `K`, `D`, `P`, image dimensions, rate, and frame ID. Render a checkerboard at known poses and compare the corner locations across the image with the calibration projection. Finally open the competition layout and verify the crop, orientation, encoder, and buffering on the operator display.

Use the [camera fidelity guide](camera-fidelity.md) to plan exposure, rolling shutter, compression, and end-to-end delay tests.
