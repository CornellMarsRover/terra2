# Terra Operator Station

Run the station from this folder with Node 22.12+ (or Node 24).

```sh
npm ci
npm run dev
```

Open the printed local URL in Chrome or Edge. Connect a DualShock 4 by USB or Bluetooth, focus the page, and press a controller button once. The browser must report a standard gamepad mapping. Leave the sticks centered after connecting or switching modes. No local ROS nodes, network topics, or hardware commands are used.

| Input | Drive mode | Arm mode |
| --- | --- | --- |
| L1 | Switch to Arm | Switch to Drive |
| Left stick | Translate in the rover's base frame | Jog tool forward/back and left/right in the arm base frame |
| Right stick left/right | Turn in place or turn while translating | Roll J6, the wrist |
| Right stick up/down | Not used | Open/close the preview gripper |
| D-pad up/down | Not used | Raise/lower the tool |
| D-pad left/right | Not used | Roll J4, the forearm |

The **Drive** tab shows the rover, preview feeds, and the four wheel commands. **Arm** shows the twin with Cartesian nudge buttons and six individual joint sliders under FK. **Cameras** gives the feeds the full workspace. While that tab is open, L1 still switches the controller mode without leaving the wall. Without a gamepad, use WASD and Q/E in Drive. Pause, focus loss, and gamepad disconnect stop gamepad motion; motion does not carry over between modes.

The station loads the seven original 0596 STL files named by its URDF. The full-resolution files total about 71 MB. The drive is a no-slip kinematic preview with DRV-0706 visual geometry; it does not model traction, collisions, or steering dynamics. The 0596 Cartesian solver controls position, not tool attitude. J4 and J6 are independent roll inputs; J4 can shift the tool when the solver cannot compensate. The shoulder slider reads degrees from the lower arm’s vertical position and stops at ±90°. Both FK and IK enforce that cap. Other joints retain ±180° preview bounds. These are not hardware limits. The gripper and the six camera mounts/lenses are placeholders. The preview cameras render the same scene as the twin; they are not calibrated camera or LiDAR simulations. No 0415 arm model is wired in.

```sh
npm test      # Gamepad mapping, stops, swerve vectors, and 0596 Cartesian nudges
npm run build # Static station and the seven arm STLs and fifteen base OBJs
```

## DRV-0706 geometry

The browser and Python model both read [the base geometry](../drives/rover_base_description/rover_base.json).
The chassis, suspension and mast keep their exported poses. Each steering joint rotates around local Z. Each tire and plate rolls around its hub's local Y axis at the commanded wheel speed divided by its CAD radius.
The steering axes and wheel centers are registered to the four CAD suspension bearing seats. Gray couplers represent geometry omitted from the export and are not real parts. The 0596 mounting plate seats at chassis Z = 0.603808 m. Its yaw axis lies at (-0.191416, -0.058250) m in the round end of the 83.82 mm slot. The 45 mm local offset from the arm base origin to that axis is included. The 75 mm flange hole pair lines up with the two deck holes on the closed side of the slot. The chosen home direction points outboard along chassis -X (yaw 180.214 degrees), away from the mast. The square flange permits other clockings; the source files provide no assembly mate.
Cartesian jogs and the XYZ readout are expressed in arm-base coordinates. The rendered links, gripper and wrist camera inherit the same mount as the ROS base_link frame. The twin supports level side and overhead orbit views.
The front, rear and side cameras use approximate virtual poses around the deck perimeter, the mast camera sits just ahead of the exported mast head at (0.260, -0.145, 1.800) m, and the wrist camera follows the 0596 flange. Camera numbering and topics follow the table below.

## Run with ROS 2 Jazzy

Use Ubuntu 24.04 or WSL with ROS 2 Jazzy. The motion model uses the CAD steer-pivot grid and an unloaded 0596; this mode moves control authority into ROS, not into a physics engine. Build the UI, then run the isolated node:

```sh
npm ci
npm run build
source /opt/ros/jazzy/setup.bash
sudo apt install python3-numpy python3-gi gir1.2-gstreamer-1.0 \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly \
  ros-jazzy-foxglove-msgs ros-jazzy-foxglove-bridge ros-jazzy-tf2-ros
export ROS_DOMAIN_ID=59 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
python3 ros_sim/run.py
```

Open [127.0.0.1:8778/?ros=1](http://127.0.0.1:8778/?ros=1) in the browser on the same computer. Use one foreground operator tab. The browser sends setpoints to the local ROS process and draws its returned state. The process alone integrates swerve motion and solves arm IK, and caps shoulder travel at ±90° relative to vertical even for FK requests. The drive/arm modes are exclusive. The process stops consuming commands after 250 ms without a fresh packet. It does not start any competition drive, arm, or camera drivers. Do not run the physical rover graph on the same simulation domain.

The node publishes `/clock`, `/sim/odom`, `/sim/swerve_modules` (steering radians and wheel speed rad/s), and `/joint_states` using the 0596 names. Its TF links the simulated odometry frame, chassis, and arm mount. If an RViz view needs the arm link TFs, start the existing 0596 robot state publisher with those joint states and simulation time; don't start the upstream interactive IK command publisher as a second owner.

The six virtual cameras reuse the existing USB camera topic IDs, ROS message types, and H.264 byte-stream format:

| Camera ID | Preview view |
| --- | --- |
| 0 | Front |
| 2 | Rear |
| 4 | Wrist |
| 6 | Mast |
| 8 | Left |
| 10 | Right |

These assignments, mounts, and lenses are estimates. The node publishes `/camera_<id>/h264` and `/camera_<id>/camera_info`. The camera info describes the rendered 640×480 pinhole view, not the physical calibration files. Keep the operator tab open to generate images. From the repo root, use the existing Foxglove launch with the same simulation environment:

```sh
ros2 launch launch/gcs_bridge.launch.py address:=127.0.0.1 port:=8765
```

Point Foxglove at `ws://127.0.0.1:8765`. Existing panels wired to the six USB H.264 topics can use those names unchanged. Other feeds (such as ZED depth or LiDAR) are not emulated. For a controller-only run, pass `--no-cameras` to both commands below as applicable:

```sh
# From operator-station, the latter command in a second terminal on domain 59.
python3 ros_sim/run.py --no-cameras
python3 ros_sim/smoke_graph.py --no-cameras
# Or, with cameras enabled, open the UI and then:
python3 ros_sim/smoke_graph.py
python3 -m unittest discover -s ros_sim -v
```

### Arm contact controls in the operator station

Run the [Gazebo contact profile](../gazebo/README.md#arm-0617-camera-pair) and
open the operator station with `?ros=1`. Select **Arm → FK · Joints** for all
six arm joints, head tilt, and jaw opening. The Cartesian buttons and
controller mode remain available in **IK · Cartesian**.

**Contact feedback** shows the larger simulated pad load and estimated motor current.
With **Rumble** checked and a compatible gamepad connected, contact produces
vibration in the focused Arm view. Stale feedback, pausing, switching
views, hiding the page, or disconnecting the gamepad stops vibration.
The current estimate is not measured hardware current.
