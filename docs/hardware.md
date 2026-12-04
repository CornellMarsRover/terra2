# Hardware and developer tools

The standard Jazzy build installs every in-tree ROS package. Install the vendor tools and connect the devices before starting a hardware launch.

| Feature | Extra requirement |
| --- | --- |
| Rover drive and arm hardware | Install the Moteus Python library on the machine that drives the motors. |
| ZED camera | Install the matching Stereolabs SDK and Python bindings on the camera machine. Install the ROS wrapper if the launch uses its topics. |
| Control board serial bridge | Install the Jazzy micro-ROS agent to use the `ccb.toml` configuration in `cmr_cams`. |
| Planner visualization | Install a Rerun SDK and viewer with matching TCP support. Use `visualize:=true` for the simulation launch. |
| ArUco camera demo | Run `git submodule update --init -- src/cmr_aruco`, resolve its dependencies, and rebuild. |
| MoveIt MongoDB warehouse | Install `warehouse_ros_mongo` and MongoDB to use `warehouse_db.launch.py` or enable `db` on the arm demo. |

Install optional Python packages in an environment that can see system ROS packages. If the installed ROS executables use the system Python, put the environment's package directory on `PYTHONPATH` in the same shell. Avoid replacing the system OpenCV or NumPy used by `cv_bridge`.

## Jetson video

The USB camera node publishes the same Foxglove H.264 stream with the CPU or Jetson encoder. It keeps one frame in each appsink queue. The packaged camera calibration is the default. Use `calib_dir` to supply rover-specific calibration.

```bash
ros2 run usb_camera_publisher publisher --ros-args -p use_jetson_encoder:=true
```

The Jetson path uses `nvvidconv` and `nvv4l2h264enc`. The node uses x264 when the Jetson plugins are absent. Check the plugins with `gst-inspect-1.0` on the target and compare CPU load, frame drops, and latency at the same capture rate. [NVIDIA GStreamer guide](https://docs.nvidia.com/jetson/archives/r36.4/DeveloperGuide/SD/Multimedia/AcceleratedGstreamer.html)

Use Gazebo server-only mode for unattended checks. Use the GUI and rendered sensors only when the test needs them.
