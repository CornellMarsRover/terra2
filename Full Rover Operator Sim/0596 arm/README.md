# 0596 arm

The standalone simulator runs the six-joint 0596 CAD assembly on Windows or Linux with Python 3.10+ and desktop OpenGL. It opens one window for joint control, Cartesian jogs, and a tool pose readout in the arm base frame.

From the repository root:

```sh
cd "Full Rover Operator Sim/0596 arm"
python -m pip install -r arm-sim-requirements.txt
python arm_sim.py
```

- Drag a joint slider for FK. Home restores the exported CAD pose. The J2 readout is relative to vertical, so J2 reads about −13.4° at CAD home.
- Use the arrows for base-frame X/Y and Page Up or Page Down for Z. Hold Shift to jog by 1 mm instead of 5 mm. In position mode, J4 and J6 stay fixed during Cartesian jogs.
- Press Tab to cycle through position jog, translation with tool attitude held, and rotation about the base-frame X/Y/Z axes with the tool position held. Rotation jogs are 2° or 0.25° with Shift. If a jog fails to converge within tolerance, the displayed joints stay at the last accepted state.
- Right-drag to orbit and scroll to zoom. The red, green, and blue axes denote X, Y, and Z. The yellow cross shows the requested point.

The tool frame defaults to the URDF wrist flange. To supply a measured flange-to-tool transform, pass `--tcp X Y Z` in metres and `--tcp-rpy ROLL PITCH YAW` in degrees. The simulator applies the URDF rotation convention, with roll about X, pitch about Y, and yaw about Z.

The simulator reads the [0596 URDF](arm_0596_description/urdf/arm_0596.urdf) and draws the seven original STL meshes. It uploads the mesh buffers once and redraws on input and window events. Use `--skeleton` for a joint-axis view without loading CAD. The model is kinematic. The ±90° shoulder cap is a simulation setting, and the other limits follow the URDF. Hardware signs, flange datum, and any tool transform still need measurement. The simulator does not model contacts, inertia, motor dynamics, or backlash.

```sh
python -m unittest test_arm_sim
python arm_sim.py --render-benchmark 240
```

The render benchmark drives moving CAD views at the default 1100×660 resolution and reports elapsed time to the first frame, uncapped average FPS, and p95 frame time.

## ROS and RViz reference

The [0596 description](arm_0596_description/README.md) and [upstream IK demo](UPSTREAM-README.md) were imported from [Oaizer/arm0596-ik at `c265cc3`](https://github.com/Oaizer/arm0596-ik/tree/c265cc3bc47402f827bbbee152fe3c355f7c61a5). To run the ROS demo on Windows, install Pixi and run this from the arm folder in PowerShell:

```powershell
pixi install
$env:ROS_DOMAIN_ID = '59'
$env:ROS_AUTOMATIC_DISCOVERY_RANGE = 'LOCALHOST'
pixi run ros2 launch ./launch/arm_ik.launch.py
```

To build the ROS description package from the Terra root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths 'Full Rover Operator Sim/0596 arm/arm_0596_description' --packages-select arm_0596_description
```
