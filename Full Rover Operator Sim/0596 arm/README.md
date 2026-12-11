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

The arm-camera inset renders a 320×240 pinhole view with the CAD arm and two panel tags (IDs 12 and 27) and a red practice button with an ArUco target (ID 42). Press C to show or hide the feed. The lens pose is estimated from the CAD lens and mount beside the Raspberry Pi on `upper_arm_link`. It moves with J4, while J5 and J6 move downstream of the camera. The vertical field of view defaults to 66°. Use `--camera-link`, `--camera-xyz`, `--camera-rpy`, and `--camera-vfov` for alternate or calibrated settings. Camera XYZ is in metres relative to the selected link. Camera RPY rotates the forward and up vectors, which start at +X and +Z.

Add `--ps4` to enable a mapped PlayStation controller. Left stick changes azimuth (θ) and height (Z). Right stick changes radius (r) and rolls J4. Radius and azimuth are measured about the CAD J1 yaw axis. Pushing either stick up increases its corresponding height or radius. The D-pad also jogs height and J4. During normal jogging, J5 gradually aligns the wrist with the elbow-to-wrist link. This keeps the wrist pointed along the forearm while J4 remains under operator control.

Run `python arm_sim.py --ps4 --vision` to open the camera tracking window. It receives up to 15 rendered RGB frames per second. ArUco decodes the tag ID from pixels, and square-marker PnP uses the camera intrinsics and the known 75 mm black square width to estimate its pose in the camera optical frame. The viewer separately uses the arm's camera transform from the same frame capture to display each tag center in arm-base XYZ. Frame packets carry no target positions or IDs. C hides the main-window inset while leaving the tracker running. Keep the simulator focused while driving.

- **Clutch.** Press R1 or click **Clutch** to toggle one-tenth speed for controller jogs and keyboard pose nudges. FK sliders set poses directly.
- **Jog feel.** Small stick deflections have lower sensitivity. Starts ramp up, while releasing a stick or losing focus drops its motion command immediately. Forearm-aligned jogging caps the simulated joint speed at 100°/s before clutch scaling and reduces the step near reach limits. When a combined controller command cannot fit, it can continue along a feasible axis that the operator is still commanding.
- **Practice contact.** Forward jogs stop the simulated tool center at the panel. The red button allows 10 mm of travel before its stop. This is a task-specific contact rule for jogging. Full CAD collision geometry and contact dynamics are outside this model.
- **Stand upright.** Click **Stand upright** below the joint sliders to move to the straight-up joint preset with a smooth joint-space ramp. Click again or use a manual motion input to stop the move. Home still restores the CAD export pose.
- **Assist.** Click a detection in the tracker, then enable **Assist** in the arm window or press V. Motion while jogging toward or alongside the selection receives a correction up to 45% of the manual step, capped at 30 mm/s and scaled with the clutch. The correction drops out on stale frames, neutral input, and commands away from the selection. Right-click in the tracker to clear the target. Tag assistance uses a 40 mm standoff. The tagged practice button uses a 15 mm standoff and depresses when the simulated tool center reaches its face. YOLO boxes supply image bearing for lateral alignment.
- **YOLO.** Install the optional detector with `python -m pip install ultralytics`, then run `python arm_sim.py --ps4 --yolo-weights path/to/yolo11n.pt`. Inference runs on the CPU independently of the arm control loop. For rover pushbuttons, supply a checkpoint trained on that target class.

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
