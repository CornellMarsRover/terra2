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
- Press Tab to cycle through position jog, translation with tool attitude held, and rotation about the base-frame X/Y/Z axes with the tool position held. Rotation jogs are 2° or 0.25° with Shift. The position jog reduces infeasible steps at the limits. Attitude and rotation jogs keep the last accepted pose if IK fails.
- Right-drag to orbit and scroll to zoom. The red, green, and blue axes denote X, Y, and Z. The yellow cross shows the requested point.

The tool frame defaults to the URDF wrist flange. To supply a measured flange-to-tool transform, pass `--tcp X Y Z` in metres and `--tcp-rpy ROLL PITCH YAW` in degrees. The simulator applies the URDF rotation convention, with roll about X, pitch about Y, and yaw about Z.

The arm-camera inset reuses a 15 Hz offscreen 320×240 pinhole view with the CAD arm and two panel tags (IDs 12 and 27) and a red practice button with an ArUco target (ID 42). Press C to show or hide the feed. The lens pose is estimated from the CAD lens and mount beside the Raspberry Pi on `upper_arm_link`. It moves with J4, while J5 and J6 move downstream of the camera. The vertical field of view defaults to 66°. Use `--camera-link`, `--camera-xyz`, `--camera-rpy`, and `--camera-vfov` for alternate or calibrated settings. Camera XYZ is in metres relative to the selected link. Camera RPY rotates the forward and up vectors, which start at +X and +Z.

Add `--ps4` to enable a mapped PlayStation controller. Left stick changes azimuth (θ) and height (Z). Right stick changes radius (r) and rolls J4. Radius and azimuth are measured about the CAD J1 yaw axis. Pushing either stick up increases its corresponding height or radius. The D-pad also jogs height and J4. During jogging, J5 aligns the J6 roll axis with the J4 forearm roll axis. J4 stays under operator control.

Run `python arm_sim.py --ps4 --vision` to open the camera tracking window. It receives up to 15 rendered RGB frames per second. ArUco decodes the tag ID from pixels, and square-marker PnP uses the camera intrinsics and the known 75 mm black square width to estimate its pose in the camera optical frame. The detector receives pixels and calibration. The viewer uses the capture-time camera pose to report arm-base coordinates. With OpenGL sync support, camera readback is asynchronous. C hides the main-window inset while leaving the tracker running. Keep the simulator focused while driving.

- **Clutch.** Press R1 or click **Clutch** to toggle one-tenth speed for controller jogs and keyboard pose nudges. FK sliders set poses directly.
- **Jog feel.** Small stick deflections have lower sensitivity. Starts ramp up, while releasing a stick or losing focus drops its motion command immediately. Forearm-aligned jogging caps the simulated joint speed at 100°/s before clutch scaling and reduces the step near reach limits. A bounded differential IK step with one relinearization enforces the joint limit and speed box. The controller advances in fixed 60 Hz steps and limits catch-up after a long frame.
- **Practice contact.** Jogging, sliders, Home, and the upright move share a swept motion guard. It uses approximate moving-link floor clearances, link centerlines near the panel, and a TCP panel/button stop. The button counts a press at 8 mm and rearms at 3 mm. Full mesh and self-collision are outside this approximation.
- **Stand upright.** Click **Stand upright** below the joint sliders to move to the straight-up joint preset with a smooth joint-space ramp. Click again or use a manual motion input to stop the move. Home still restores the CAD export pose.
- **Assist.** Click a detection in the tracker, then enable **Assist** in the arm window or press V. Motion while jogging toward or alongside the selection receives a correction up to 45% of the manual step, capped at 30 mm/s and scaled with the clutch. The correction drops out on stale frames, neutral input, and commands away from the selection. Right-click in the tracker to clear the target. Tag assistance uses the measured tag plane to correct sideways while you control the approach. It yields inside the 40 mm tag or 15 mm button standoff. YOLO boxes supply image bearing for lateral alignment. The status line distinguishes an assisted jog from an armed manual jog.
- **YOLO.** Install the optional detector with `python -m pip install ultralytics`, then run `python arm_sim.py --ps4 --yolo-weights path/to/yolo11n.pt`. Inference runs on the CPU independently of the arm control loop. For rover pushbuttons, supply a checkpoint trained on that target class.

The simulator reads the [0596 URDF](arm_0596_description/urdf/arm_0596.urdf) and draws the seven original STL meshes plus the CAD-mounted ARM-0610 gripper. The gripper is visual-only; the default TCP, collision proxy, and jaw controls are unchanged. It uploads the mesh buffers once and redraws on input and window events. Use `--skeleton` for a joint-axis view without loading CAD. The model is kinematic. The ±90° shoulder cap is a simulation setting, and the other limits follow the URDF. Hardware signs, flange datum, and any tool transform still need measurement. The contact guard does not simulate forces. Inertia, motor dynamics, and compliance still require a physical model.

```sh
python -m unittest test_arm_sim
python arm_sim.py --render-benchmark 240
```

The render benchmark drives moving CAD views at the default 1100×660 resolution and reports elapsed time to the first frame, uncapped average FPS, and p95 frame time.

## Practice a two-lock key transfer

```sh
python arm_sim.py --key-task
python arm_sim.py --key-task --ps4 --vision --key-camera-width 640
```

The blue bar marks the source. Grasp its key, withdraw it straight out, carry
it to the amber destination, align the slot, seat the key, and turn. The
destination bar turns green when the fixture scores a turn. The panel tracks
grasp, extraction, seating, turning, and insertion attempts.

| Action | Keyboard | PS4 |
| --- | --- | --- |
| Lateral and vertical | Arrows | Left stick |
| In and out | Page Up / Page Down | Right stick up / down |
| Roll around the key shaft | Q / E | Right stick left / right |
| Grasp or release | G | Cross |
| Move to pre-insertion stand-off | P or Approach | Triangle |
| Retract straight along the lock axis | Hold B or Hold retract | Hold Circle |
| Toggle depth-only jog | I or Depth only | Square |
| Precision | Shift or the Clutch button | R1 |
| Reset trial and return arm toward home | R | Keyboard R |

Use `--key-panel-x-mm`, `--key-spacing-mm`, `--key-depth-mm`,
`--key-clearance-mm`, `--key-clock-deg`, and `--key-turn-deg` to vary the
fixture. Approach uses the configured fixture pose and stops short of the lock.
Set `--key-standoff-mm` to change that distance, or inject a lock-position
error in the arm-base frame with `--key-estimate-offset-mm 2 -4 3`. Depth-only
mode holds lateral motion and roll while you jog in and out. Exit that mode
before turning a seated key. Stick or keyboard jogging overrides a move.
Approach and retract stop on contact, an unreachable pose, or stale feedback.

All dimensions and contact thresholds except the 10 mm marker size
are practice assumptions. Turning is scored on the destination lock and
requires full seating. If a move is blocked, retreat first. Use
`--key-grasp-error-mm 8` to shift the key after extraction or `--key-blocked`
to obstruct full seating.

```sh
python arm_sim.py --key-benchmark
python arm_sim.py --key-control-benchmark controls.json --key-seed 596
python arm_sim.py --key-replay controls-worst-replay.json
python arm_sim.py --key-camera-benchmark
python arm_sim.py --key-camera-benchmark --key-closeup --key-camera-width 640
python arm_sim.py --key-task --key-record trial.json
python arm_sim.py --key-replay trial.json
```

The first benchmark drives the kinematics through three starts and three
rejected insertions with recovery. The camera benchmark uses rendered pixels
and compares decoded lock-tag positions and roll under blur and occlusion.
Check `target_lock_tags` for the lock the arm is approaching: an empty list
means no pose measurement for that lock, even if the other lock is visible.
`target_tag_lateral_p95_mm` measures tag localization, not key alignment.
For live practice, run `python arm_sim.py --key-task --vision --key-closeup --key-camera-width 640`.
The control panel shows the number of freshly detected tags for the source lock,
then for the destination after extraction. The count is visibility only.
It does not indicate alignment or steer the arm.

The destination approach includes centered, offset, and farther camera poses.
With the default fixture, the virtual close-up camera sees destination tags
at those three poses in clean, blurred, and masked images. It sees none at
the two high poses. Neither resolution makes those poses a reliable source
of alignment data. These are rendered checks, not physical camera results. It
compares capture-time and arrival-time transforms with 60 ms of simulated
delay and a moving base joint. Live MA600 vision waits for samples bracketing
the frame timestamp and drops frames without a timely transform.

The seeded controls benchmark compares scripted free jogging and guarded
controls under the same lock-position errors. It reports nominal, seeded, and
isolated-error cases separately. The isolated cases move one axis at a time:
inside and outside lateral clearance, then short and deep along the lock axis.
The JSON records why each first attempt ended, its final tip depth (zero at
the panel), and its radial error before retry. It also reports overall success,
peak lateral error near the mouth, minimum body-to-panel clearance, and
recovery time on a virtual 60 Hz clock. It writes a joint-goal
replay for the worst attempt. The scripted retry corrects the injected error
to represent an operator correction.
Use `--key-closeup` to test a provisional wrist-mounted camera. The CAD-mounted
camera remains the normal setting. Keep the camera errors separate from the
simulated lock clearance. The recorder
saves lock-relative moves and jaw actions for repeatable replay with default
motor feedback. The fixture uses a kinematic grasp and contact envelope.
Extraction and turn success in the scene are simulation results.

## Current sensing and controller vibration

```sh
python arm_sim.py --ps4
python arm_sim.py --ps4 --key-task --haptic-gain 1.5
```

The joint panel shows signed q-axis current (Iq, in amperes) and the residual
after subtracting expected free-motion current. J1* has a provisional torque coefficient for its EC-42 motor.
Press H to enable or disable haptics. `--no-haptics` starts with vibration off.
The large rumble motor responds to the strongest residual among J1-J3.
The small rumble motor responds to J4-J6. Holding against the panel or a
blocked key increases the vibration. Normal gravity load and free motion do
not trigger it in this model. A short SDL rumble command expires if input
stops. Focus loss, stale feedback and application exit stop vibration.

| Joint | Actuator | Nominal output Nm/A used |
| --- | --- | ---: |
| J1 Base | EC-42 with 100:1 reduction | 4.0 (provisional) |
| J2 Shoulder | AKH70-48 | 8.8123 |
| J3 Elbow | AK80-64 | 48 / 7 |
| J4 First rotate | AK60-39 V3 | 3.4616 |
| J5 Wrist | AK60-39 V3 | 3.4616 |
| J6 Second rotate | AK45-36 | 3.9790 |

The EC-42 winding and gearbox efficiency are not specified. The base uses
a provisional 0.05 Nm/A motor coefficient and 80% gearbox efficiency, so the
100:1 reduction yields 4.0 Nm/A at the output. Replace the first value in
`kt` with the calibrated output coefficient (motor coefficient times 100
times gearbox efficiency). The other values are provisional as well (the
elbow uses the rated torque/current ratio).
The original actuator electronics and moteus may use different current
conventions. The URDF has visual geometry only, so link mass, center of mass,
inertia, drag, motor sign and contact stiffness are estimates. Use
`--current-config parameters.json` to override the model. The JSON supports
six-element arrays in J1-J6 order for `kt`, `masses`, `com_fraction`,
`inertia`, `drag`, `sign`, `deadband_a` and `full_scale_a`. For example,

```json
{"deadband_a":[0.15,0.15,0.15,0.12,0.12,0.12],"full_scale_a":[1.6,1.6,1.6,1,1,1]}
```

With ROS 2, subscribe to the stamped DiagnosticArray at
`/arm0596_sim/motor_currents` (30 Hz). Each joint reports `iq_a`, `id_a`,
`expected_iq_a`, and `residual_iq_a`. D-axis current is zero in the model.
These are FOC motor currents; battery current is a different quantity.

`arm_sim_current.query_moteus_currents` is a read-only hardware adapter.
Pass the six existing moteus controllers in joint order, their shared
transport, and the moteus SDK. It batches queries for measured q/d current
and faults. The adapter returns no sample on a missing, faulted or timed-out
reply. Call it from the CAN owner's event loop. Actual hardware wiring into
the control loop and calibration against MA600 angles remain hardware
bring-up work. Use the measured current and a calibrated normal-current
estimate with `CurrentHaptics` for the physical arm. No motor current or
torque limits are set by this implementation.

References: [moteus register reference](https://mjbots.github.io/moteus/protocol/registers/),
[CubeMars AK manual](https://www.cubemars.com/data/cms/202610/ak-series-motor-module-v3-driver-software-user-manual-en.pdf),
[AK80-64 specifications](https://www.cubemars.com/goods.php?id=1143).

## Experimental state estimation and controller tuning

```bash
python arm_sim.py --advanced --ekf --vision --ma600-delay-ms 60
python arm_sim.py --tune-controllers tuning-report.json --key-seed 596 --tuning-trials 1024
python arm_sim.py --advanced --ekf --tuning-config config/pressure_tuning.json
```

The optional filter estimates joint position, velocity and transmission deflection
from simulated motor and MA600 encoders. It replays delayed output measurements
and can fuse visible ArUco landmarks with known positions. Establish camera and
landmark calibration before interpreting the pose estimate. The current observer
learns an offset only while the sim indicates the tool is unloaded. Confidence
and filtered residuals are available in ROS 2 motor-current diagnostics.

The tuning command uses a simplified pressure-approach model. The report keeps
candidate selection separate from holdout scoring and includes force overshoot,
not just tracking error and success rate. Loading the checked-in profile is
optional; it is not a measured or safe-to-deploy hardware profile.

For the live ROS 2 checks with delayed encoder feedback, add `--ekf` to the
`arm_sim_ros_smoke.py --rendered` command. That mode checks estimates and current
diagnostics alongside camera, jog and timeout behavior. Run the stock
`--rendered` mode for the separate virtual-button test.

Add `--feedback-rearm` to the `--rendered --ekf` command to pause the local
simulator process for 220 ms while sending fresh jog commands. The test
checks that jogging stays off when feedback returns and resumes only after
a neutral command. It uses no rover hardware.

## Advanced control and actuator simulation

```sh
python arm_sim.py --advanced --ps4 --key-task
python arm_sim.py --advanced --ps4 --vision --ma600-delay-ms 30 --ma600-noise-deg .03 --ma600-drop-prob .05 --input-delay-ms 40 --input-loss .05 --input-predict-ms 25
```

`--advanced` enables both `--advanced-control` and `--advanced-plant`.
Use the separate flags to compare them against normal teleoperation.
The plant selects simulated MA600 output feedback by default (override with
`--joint-feedback motor`). The controller uses the existing collision guard
in every mode. It also examines a short projected joint path with
centerline-based self-collision envelopes. This is a conservative geometry
approximation pending complete collision CAD.

Press F to cycle the virtual fixture through free, axis, surface, and rotation.
The key uses the fixture's insertion axis. In other scenes, the selected
camera target normal is used when it is fresh, with a practice-panel normal
as the default. The axis mode projects translation onto the normal; surface
projects it onto the plane. Rotation holds TCP position while the right
stick roll input rotates around the normal. In key mode, roll holds the
nominal key tip and creates a small axial reserve for seated turns in advanced mode. Press I again to leave the depth-only insertion mode.
Use `--fixture-mode` to select a starting mode. For example,

```sh
python arm_sim.py --advanced-control --ps4 --fixture-mode surface --target-force-n 5
```

The optional surface pressure correction acts during tangential operator
input near the surface. It yields when estimated force is above the target and
advances slowly when below it. It stops when input is released or current
and encoder samples cannot be paired. Applied forces are approximate.
Admittance and adaptive clutch reduce commanded travel toward obstacles;
retraction remains available. Jerk shaping governs continuous joystick
starts and changes. Neutral, reversal and watchdog stops take priority.

The virtual motor model computes coupled mass, gravity, Coriolis, friction,
and acceleration torque. It uses the feedforward torque estimate to drive an
averaged RL current loop. Each motor has a winding thermal node; each moteus
controller has a separate thermal node. The shared battery voltage sags with
load. Available current and thermal capacity scale incremental joint motion.
The gearbox model includes output-referred stiffness and hysteretic play.
The motion plant remains kinematic with quasistatic deflection and capacity
scaling; it does not integrate rigid-body acceleration or solve motor PWM.
Battery regeneration and heat flow between motor and controller are omitted.

`--actuator-config parameters.json` overrides mass-related link inertia,
electrical, thermal, and gearbox estimates. Supported six-element arrays
in J1-J6 order are `ratios`, `efficiency`, `resistance` (ohms),
`inductance` (H), `current_limit` (A), `link_inertia` (kg m²), `coulomb`
(Nm), `backlash_deg`, `stiffness` (Nm/rad), `thermal_capacity` (J/K),
`thermal_resistance` (K/W), `driver_resistance` (ohms),
`driver_thermal_capacity`, and `driver_thermal_resistance`.
Scalar values are `supply_v`, `bus_resistance`, `ambient_c`, `derate_c`, and
`shutdown_c`. The established `--current-config` sets masses, center-of-mass
fractions, reflected inertia, drag, and effective output torque constants.
These numerical defaults are simulation assumptions and must be calibrated
against installed motors, reducers, MA600 measurements and measured loads.
Existing shoulder backlash settings remain authoritative for J2 play.

ROS 2 publishes `/arm0596_sim/estimated_external_wrench` as WrenchStamped
with forces and moments about the TCP expressed in the arm base frame.
It publishes each motor's thermal state, capacity, bus estimates and
`feedforward_nm` in the existing motor_currents diagnostics when the advanced
plant is enabled. Wrench confidence measures residual observability and
a nominal current uncertainty floor. It does not certify force accuracy.

### Uncertainty benchmark

```sh
python arm_sim.py --uncertainty-benchmark uncertainty.json --uncertainty-trials 200 --key-seed 596
```

This repeatable headless study varies assumed mass, inertia, torque constants,
winding resistance, gearbox efficiency, stiffness and backlash, encoder
noise, transport delay and loss, source resistance, and applied contact
force. It records force estimation error, measured end-effector lag, input
prediction error against the same delayed input without prediction, stale
sample fractions, pressure-command reduction, bus sag, and temperatures.
A 30-second simultaneous-load pulse probes electrical and thermal sensitivity.
The JSON includes percentiles and Spearman rank correlations. The scripted
joint motion and contact wrench probe sensors and the approximate models;
they are not scored mission completions or hardware performance estimates.

## Test shoulder backlash

Enable a 0.55° full gearbox gap and the loaded-flank and camera compensation:

```sh
python arm_sim.py --ps4 --shoulder-backlash-deg 0.55 --backlash-compensation camera
```

Select the button or a tag in the tracker and jog from the main window. The
joint readout shows separate J2 encoder and simulated output angles. The camera
renders from the output pose. The assist uses encoder-based camera kinematics
and pixels to estimate the relative error. It ignores observations captured
before a predicted flank change and drops stale targets. ROS joint states and
the camera window's base-frame data describe the simulated output pose.

Use `off` to disable compensation or `loaded` for the static offset alone.
Use `--shoulder-bias-deg` to enter the signed measured output-minus-encoder
offset. The default loaded offset is the model's home-side half-gap. Without
`--shoulder-backlash-deg`, the regular sim starts with no gearbox play.

```sh
python arm_sim.py --backlash-benchmark
python arm_sim.py --backlash-benchmark --shoulder-bias-deg 0.10
```

The benchmark defaults to 0.55° full play and fits a loaded offset from fixed
board tags unless an offset is supplied. It also runs the MA600 output-feedback
case without a fitted offset. It compares lateral error at the
first press, press count, missed button observations, and the static motion
between gear flanks. A downward tool load seats the joint in this model.
Near zero modeled torque, the output can stay inside the play. The reversal
measurement is quasi-static, so it cannot predict overshoot. The scripted
trial can use a button observation from earlier in the approach. Live assist
requires a fresh observation and yields if the button leaves view.

## Use simulated MA600 output feedback

```sh
python arm_sim.py --ps4 --vision --shoulder-backlash-deg 0.55 --joint-feedback ma600
```

Each of the six virtual sensors samples its joint's mechanical output. The
readout compares the J2 motor setpoint with the MA600 measurement. The arm uses
the measured angles for FK, IK, and camera geometry. The motor still drives
through the gearbox play. With `--ros`, joint states and TF use the measured
angles. The camera pixels and contact checks use the simulated physical pose.

Use `--ma600-bits` to set idealized effective resolution from 12 to 15 bits.
The default is 13 bits, or about 0.044° per count. The model initializes the turn
references at CAD home and unwraps the single-turn samples as the joints
move. The numbers represent quantization only. Real mounting zeros, magnetic
angle error, filtering, and SPI transport need hardware measurements.
[MA600 datasheet](https://www.monolithicpower.com/en/documentview/productdocument/index/version/2/document_type/Datasheet/lang/en/sku/MA600GQ/document_id/10535/)

## Replay a shoulder load reversal

```sh
python arm_sim.py --reversal-benchmark reversal.csv
```

This runs without a window and records the motor, measured output, physical
output, and tool pose while reversing the load partway through a panel task.
It tests nominal feedback, a 50 ms transport delay, a missed-sample burst, an
invalid sample, and a 0.20° shoulder mounting zero error. It reports peak tip
error before correction, settling time below 0.7 mm, motion while stale, and
completed presses. These are simulation results for a prescribed load change.

In interactive MA600 mode, `--ma600-delay-ms` and `--ma600-drop-every` inject
transport faults. A sample older than 100 ms or an invalid sample pauses
motion. Center the PS4 sticks or release the ROS jog command after feedback
recovers. The outer loop reduces gain for delayed measurements and limits
shoulder motor take-up during a jog reversal.

Use `--ma600-zero-error-deg` to inject six mounting zero errors in J1–J6 order.
Use `--ma600-zero-correction-deg` to subtract measured zero offsets. For bench
calibration, record each joint at an independently measured datum, verify its
sign with a small unloaded move, then record motor and output angle on both
load flanks to estimate the shoulder gap. Repeat at multiple poses and loads
before transferring the offsets to a controller.

After selecting the practice button, the tracker can use fresh poses from either
fixed panel tag to infer the button's lateral position when tag 42 leaves view.
It rejects disagreeing panel poses and uses a wider deadband and lower gain
for the inferred target. The tracker status identifies a panel reference. Use `--no-panel-fallback` for a direct-visibility comparison.

## Run the standalone sim on ROS 2 Jazzy

From the Terra root on Ubuntu 24.04 with Jazzy installed:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/terra_arm_sim "Full Rover Operator Sim/0596 arm/arm_0596_description" --ignore-src -r -y
colcon build --packages-up-to terra_arm_sim --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/local_setup.bash
export ROS_DOMAIN_ID=179 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run terra_arm_sim arm_sim --ros --vision
```

Add `--ps4` to use the local DualShock while publishing ROS state and camera
data. With `--ps4` off, the ROS jog topic supplies the continuous jog input.
The simulator publishes namespaced joint states, TF, and the raw arm camera.
It has its own arm-base and optical frames. It does not publish a simulation
clock or command any physical arm drivers.

| Interface under `/arm0596_sim` | Type and use |
| --- | --- |
| `jog` | `geometry_msgs/msg/TwistStamped`. Use a fresh stamp. `linear.x` is radial speed, `linear.z` is height speed, `angular.z` is azimuth rate, and `angular.x` is J4 roll rate. Units are m/s and rad/s. Commands expire after 250 ms. |
| `joint_states` | `sensor_msgs/msg/JointState` with `joint_1` through `joint_6`. The link TF tree is prefixed with `arm0596_sim/`. |
| `camera/image_raw` and `camera/camera_info` | Matched RGB8 and pinhole calibration at the capture timestamp. Frame `arm0596_sim/camera_optical`. |
| `camera/tags` | `visualization_msgs/msg/MarkerArray` with ArUco IDs and poses in arm base. Enable `--vision` to run the pixel tracker. |
| `practice_button/press_count` | `std_msgs/msg/UInt32`. Number of completed practice presses in this session. |
| `stand_upright` and `set_clutch` | `std_srvs/srv/Trigger` and `std_srvs/srv/SetBool`. |

Check the camera and try a slow radial jog from a second terminal with the same
ROS environment. Stopping the publisher lets the watchdog stop jogging.

```bash
ros2 topic hz /arm0596_sim/camera/image_raw
ros2 topic pub -r 20 /arm0596_sim/jog geometry_msgs/msg/TwistStamped   '{header: auto, twist: {linear: {x: 0.02}}}'
```

To exercise DDS jog input and measured joint, camera, and TF output from the
same bridge without a window, source the Jazzy overlay and run this from the
arm folder:

```bash
python3 arm_sim_ros_smoke.py
```

To check the full render loop on Linux, install the standalone desktop
dependencies and use an unused local DDS domain. Use an X display or Xvfb:

```bash
ROS_DOMAIN_ID=187 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  xvfb-run -a python3 arm_sim_ros_smoke.py --rendered
```

This uses the skeleton renderer and simulated MA600 feedback. It checks
rendered RGB, synchronized CameraInfo and TF, ArUco detections, a fresh jog,
the watchdog, and clean shutdown. It sends jog commands to press, hold,
release, and repress the virtual practice button. The default smoke
still runs without a display.

The Jazzy package builds the C++ jog kernel and the desktop uses it when found
in the sourced ament overlay. The NumPy fallback keeps the standalone command
usable without ROS or a C++ compiler. For a standalone native build, compile
`src/terra_arm_sim/arm_jog.cpp` as a C++17 shared library and set
`TERRA_ARM_JOG_LIBRARY` to its path. The render loop and Ultralytics integration
remain in Python.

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

### ARM-0617 gripper cameras

```bash
python arm_sim.py --gripper-camera 1
python arm_sim.py --gripper-camera 2 --key-task
```

Each command selects one installed Camera Module 3 from the CAD, in occurrence
order. The cameras move with the wrist flange and include occlusion from the
gripper and arm. The standard lens uses a nominal 41° vertical field of view
and 66° horizontal field of view with a 16:9 feed. Add `--gripper-camera-width 320` to reduce rendering load.
In ROS mode the selected camera uses the existing camera topics, intrinsics
for the selected image size, and the optical TF at capture. Use separate ROS
namespaces if running more than one simulator instance.

These are the CAD lens positions with the
[Raspberry Pi nominal optics](https://www.raspberrypi.com/documentation/accessories/camera.html),
not calibrated cameras. The physical sensor's lens distortion, entrance
pupil, stream crop, software rotation, autofocus, exposure, and timing still
need recorded calibration. The original forearm and virtual close-up modes
remain for practice and regression tests.
