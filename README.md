# Terra

Terra runs the Cornell Mars Rover. Start in [Full Rover Operator Sim](<Full Rover Operator Sim/README.md>) for work on the 0596 arm, 0415 arm, drives, and optics.

## ROS and Gazebo reference

The existing ROS workspace uses Jazzy on Ubuntu 24.04. It includes the Gazebo Harmonic smoke test and the MoveIt mock arm.

![Gazebo, the ROS bridge, and the Terra autonomy nodes](docs/media/simulation-flow.svg)

See the physical rover in the team’s [2026 walkthrough](https://www.youtube.com/watch?v=rAKKBc-94Zk).

## Build and test

Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) on Ubuntu 24.04. From the repository root:

```bash
sudo apt-get update
sudo apt-get install python3-colcon-common-extensions python3-rosdep
test -e /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update --rosdistro jazzy
bash scripts/resolve_deps.sh
bash scripts/build.sh
bash scripts/test_wd.sh
```

The build includes all in-tree ROS packages. For an iterative build, pass `--packages-up-to PACKAGE` to the build script. For deployment builds, pass `--cmake-args -DBUILD_TESTING=OFF`.

For C++ coverage, install `lcov` and run `bash scripts/test.sh --coverage` after the first build.

## Run without hardware

```bash
bash scripts/install_gazebo.sh
bash scripts/smoke_sim.sh
```

The smoke test starts an empty world and checks the clock and autonomy graph. For the planned rover interfaces, see [simulation setup](docs/simulation.md).

Use the existing Astrotech mock drivers to test the payload and Foxglove without connecting the rover.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
URC_AUGER_MOCK=1 URC_ANALYSIS_MOCK=1 URC_ENV_MOCK=1 \
  ros2 launch astrotech_rover astrotech.launch.py
```

Connect Foxglove Studio to `ws://localhost:8765`. See the [operator guide](operator/foxglove/operator_guide.md) for the layouts, panel extension, and camera setup. The normal Astrotech launch uses the real drivers when the mock flags are absent.

## Find files outside the simulator

| Folder | What it contains |
| --- | --- |
| [operator/](operator/README.md) | Foxglove layouts and base-station controllers |
| [hardware/](hardware/README.md) | Preserved Moteus firmware and configuration files |
| [tools/](tools/README.md) | Standalone typing and camera scripts, and test fixtures |
| [docs/archive/](docs/archive/README.md) | Historical code index and a saved MoveIt cache |

ROS packages stay in `src/`. Repository build scripts stay in `scripts/`. The existing `calib_dir/` and `drives.urdf` paths stay in place because the simulator documentation and camera packaging reference them.

## Find the code

| Area | Packages and entry points |
| --- | --- |
| Drive and gamepad | [RoverNet](src/cmr_rovernet), [controller input](src/cmr_controller_remote), [controls](src/cmr_controls) |
| Arm | [URDF](src/cmr_arm_sim), [MoveIt config and mock joints](src/cmr_arm_simulator), [Terra Servo and gamepad mapping](src/moveit_servo), [end effector](src/cmr_servo_control) |
| Navigation | [State machine, localization, costmap, planners, and controller](src/autonomous_navigation), [GPS](src/cmr_rtkgps), [IMU](src/cmr_imu) |
| Cameras and operator display | [Camera launches](src/cmr_cams), [perception](src/cmr_cv), [USB H.264 publisher](src/usb_camera_publisher), [ZED tools](src/cmr_zed), [Foxglove bridge](launch/gcs_bridge.launch.py) |
| Payload and typing | [Astrotech](src/astrotech_rover), [autonomous typing](src/autonomous_typing_package) |
| Common code | [ROS interfaces](src/cmr_msgs), [lifecycle and fault handling](src/cmr_fabric), [subprocess wrapper](src/cmr_fabric_wrappers), [C++ utilities](src/cmr_utils), [parameter GUI](src/cmr_param_gui) |

For vendor dependencies and hardware video encoding, see [hardware setup](docs/hardware.md). For code and documentation work with agents, start at [AGENTS.md](AGENTS.md).
