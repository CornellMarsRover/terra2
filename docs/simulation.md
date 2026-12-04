# Simulation base

![Data flow from Gazebo Harmonic through ROS autonomy and future rover models](media/simulation-flow.svg)

The headless smoke test starts an empty Gazebo Harmonic world. It bridges the clock to ROS 2 Jazzy and starts the autonomy nodes. The arm demo uses MoveIt and mock joint hardware.

```bash
bash scripts/install_gazebo.sh
bash scripts/smoke_sim.sh
```

The smoke test checks `/clock`, all seven autonomy nodes, the pose output, and the first local target. It also checks that a single planner publishes local targets. The empty world sends no rover sensor data.

## Run the mock arm

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 launch cmr_arm_simulator_moveit_config demo.launch.py use_rviz:=false
```

The arm trajectory controller owns all six joints. The wrist controller uses one of those joints. Set `end_effector_only:=true` to activate the wrist controller by itself. Omit `use_rviz:=false` to bring up RViz.

The Terra Servo launch also accepts `use_rviz:=false`. Use `with_demo_obstacles:=true` to add the two sample collision objects. The `change_control_dimensions` and `change_drift_dimensions` services use `cmr_msgs` on Jazzy. Update external clients that used the former `moveit_msgs` types.

## Interfaces for the full rover

| System | Existing ROS interface |
| --- | --- |
| Time | Gazebo publishes `/clock` through `ros_gz_bridge`. Set `use_sim_time` on the simulated nodes. |
| Localization | `/gps_exact` and `/navsatfix` use `sensor_msgs/msg/NavSatFix`. `/imu` uses `sensor_msgs/msg/Imu`. |
| Perception | Detection reads `/camera/camera_info` and `/camera/image_raw`. The costmap reads `/camera/points`. |
| Drive | The controller sends `/autonomy/move/ackerman` and `/autonomy/move/point_turn`. Keep these message types and add a drive adapter for Gazebo. |
| Arm | Start with the [arm description](../src/cmr_arm_sim) and [MoveIt config](../src/cmr_arm_simulator). The physical rover model will need `gz_ros2_control` interfaces. |
| Payload | The [Astrotech mock drivers](../src/astrotech_rover/astrotech_rover/drivers/mock/README.md) provide the payload ROS interface. |

Keep one publisher for each clock and transform. The localization pose uses north and west displacements. Check axes when connecting Gazebo odometry or GPS. The root `drives.urdf` is the legacy Gazebo Classic drive model. Use it as a geometry reference when assembling the Harmonic rover model.

Watch the team’s [2026 rover walkthrough](https://www.youtube.com/watch?v=rAKKBc-94Zk) to see the real drive, arm, and payload that the full model will represent.
