# Gazebo Harmonic rover simulator

For camera-only driving on surveyed terrain, start with the [MDRS pilot](#mdrs-survey-based-terrain-pilot). For a second view, attach the [third-person spectator](#optional-third-person-spectator) to that same run.

This runs the CAD-derived DRV-0706 chassis and 0596 arm with ROS 2 Jazzy and
Gazebo Harmonic. The browser station uses actual Gazebo odometry and joint
feedback. Its normal DualShock and keyboard mappings, FK sliders, IK jogs
and 250 ms browser command timeout are unchanged.

From the repository root, build the frontend, then start the simulation from
Ubuntu 24.04 (WSL works on the Dell):

```bash
(cd "Full Rover Operator Sim/operator-station" && npm ci && npm run build)
bash "Full Rover Operator Sim/gazebo/run_controls.sh" --gui
```

Open http://127.0.0.1:4174/?ros=1 on the same machine. Without `--gui` the
simulation server runs headlessly. Turn off the launch with Ctrl+C to stop
the simulation, its controllers, and the loopback HTTP server. Control is
simulation-only: ROS domain 179, localhost discovery, unique Gazebo partition.

The robot uses four independently steered and driven modules. The wheels are
throttled until the steering aligns. The wheels are centered beneath the CAD bearing seats, and gray visual couplers bridge the source export gap without adding contact geometry. The estimated link masses, box inertias,
wheel cylinders, ground and friction are for simulation preview, not
calibration. Arm IK/FK use the seated mount and the ±90° shoulder limit.
Arm collision geometry and a physical gripper are not modeled. The six
browser-rendered camera previews are not native Gazebo camera streams;
connecting the actual simulated camera topics is a separate step.

Checks:

```bash
bash "Full Rover Operator Sim/gazebo/smoke_spawn.sh"
bash "Full Rover Operator Sim/gazebo/run_controls.sh" --test
```

The static test verifies the 23 visual meshes, 14 movable joints and the
Gazebo clock. The second test drives forward and sideways, verifies measured
arm FK and an IK nudge, and checks that driving stops after input times out.
It also checks that all four wheels reverse without turning, and that opposing
yaw commands produce opposing yaw rates in Gazebo odometry.
Optionally set `TERRA_GZ_CAPTURE` to an empty writable output directory
during the second test to save Terra-Gazebo.png from the Gazebo overview camera.

## Laptop performance profile

Run the same Gazebo physics, ROS 2 bridge and controls without opening a second
3D viewer. Both viewers use the original CAD arm visuals; the old simplified arm meshes produced rendering artifacts.

```bash
bash "Full Rover Operator Sim/gazebo/run_controls.sh"
```

Open http://127.0.0.1:4174/?ros=1&lite=1 in a browser on the same machine.
The lighter browser mode reduces preview resolution, disables antialiasing and renders cameras only in the Cameras tab.
For a native viewer, add `--gui`. Omit `lite=1` from the URL for the full browser rendering profile.

Gazebo joint feedback is capped at 100 Hz by default; the control loop remains
40 Hz. Physics still defaults to a 1 ms step. To measure simulator pacing without
taking the live operator port, run:

```bash
TERRA_GZ_PORT=4184 TERRA_GZ_DOMAIN=180 bash "Full Rover Operator Sim/gazebo/run_controls.sh" --benchmark
```

Report overall simulated-time / wall-time as well as the fifth percentile of
Gazebo's short-window real-time factor. Compare with
`TERRA_GZ_JOINT_HZ=0` (one message per physics step). Run comparisons serially
with the same background load. Keep native camera cost separate from operator
preview cost when benchmarking cameras.


## One-camera latency benchmark on the Dell

In Ubuntu-24.04 WSL, start from this checkout's root. Run the conditions one at a time.

```bash
export TERRA_GZ_DOMAIN=180 TERRA_GZ_PORT=4184
unset TERRA_GZ_CAPTURE
for condition in off 640x480 320x240; do
  bash "Full Rover Operator Sim/gazebo/run_controls.sh" --front-camera-benchmark "$condition" || break
done
```

The benchmark runs the normal controller, joints, physics and operator HTTP gateway in a fresh Gazebo partition for each condition. All conditions include the same static green landmark. Camera conditions attach a 30 Hz OGRE2 RGB sensor to the simulated chassis at the estimated browser front-camera pose. The bridge delivers raw RGB and pinhole CameraInfo on the two camera_0 topics. The launcher prints OGRE's selected renderer from the test server's private log. Leave the GUI, browser view, observer, and other camera feeds closed for the benchmark instance.

The probe requests the normal operator page and drives through its HTTP input endpoint. It aligns the wheels, then alternates twenty lateral starts separated by stops. It records ROS clock progress against monotonic wall time and image-callback arrival intervals in the same process. A separate set of twenty latency trials waits for three stable landmark frames during the preceding stop. Each drive pulse commands the landmark toward the image center and uses the same HTTP command and drive safeguards. The probe compares its horizontal pixel position with the stationary median. It requires two consecutive frames past the idle jitter and a one-pixel threshold at 640 width (a half pixel at 320). Latency ends at the first qualifying raw image callback. The reported metric includes HTTP input, the controller and its steering safeguards, physics, camera scheduling and rendering, readback, bridge and local ROS delivery. It excludes gamepad polling, video encoding and decoding, compositor and monitor scanout. A missed motion detection has no latency value and must be reported separately.

### WSL rendering comparisons

The benchmark defaults to OGRE2 headless EGL. On the Dell this path reported
`llvmpipe`, Mesa's CPU renderer. For the display-backed WSLg test, select
`TERRA_GZ_CAMERA_RENDER=wsl-d3d12`. This uses the Intel GPU only for the test
server and does not open a 3D viewer. Check the renderer line in the output;
GPU selection alone is not a performance pass.

```bash
export TERRA_GZ_DOMAIN=180 TERRA_GZ_PORT=4184
TERRA_GZ_CAMERA_RENDER=wsl-d3d12 TERRA_GZ_CAMERA_SHADOWS=off \
  bash "Full Rover Operator Sim/gazebo/run_controls.sh" --front-camera-benchmark 640x480
```

For a short screen, add `TERRA_GZ_CAMERA_QUICK=1` (eight driving starts, skips
the twenty-trial latency measure). `TERRA_GZ_CAMERA_HIDE_ROVER=1` masks the
rover's own visuals from the camera only, for profiling; do not use it for
realism claims. `TERRA_GZ_CAMERA_ENGINE=ogre` selects the installed legacy
render engine for a comparison with the display-backed path. The settings
apply only under `--front-camera-benchmark`; they do not modify the live sim.

Set `TERRA_GZ_CAMERA_AA=off` to request zero multisample antialiasing rather
than the SDF camera default of four samples. A useful comparison keeps the
same camera pose and field of view, changes only one setting at a time, and
reports matched CameraInfo, pacing, and signed drive displacement.

### Dell results: one camera, December 4, 2026

Short comparisons used the same arena, commands and physics. The separate
live rover and viewer were not restarted.

| Configuration | Delivered FPS | Real-time factor |
| --- | ---: | ---: |
| Camera off | n/a | 0.96 |
| 640×480, Ogre2 / WSL D3D12, shadows on | 1.74 | 0.16 |
| 640×480, Ogre2 / WSL D3D12, shadows off | 6.31 | 0.65 |
| 640×480, legacy Ogre / WSL D3D12, shadows off | 9.98 | 0.93 |
| 640×480, Ogre2 / EGL CPU, shadows off | 10.51 | 0.84 |
| 640×480, Ogre2 / EGL CPU, shadows and AA off | 11.55 | 0.88 |
| 320×240, Ogre2 / EGL CPU, shadows and AA off | 27.87 | 0.93 |

The 320×240 row uses the original visible rover geometry, including the seven
CAD arm meshes. Matching CameraInfo arrived for every one of its 454 frames.
All eight short drive trials produced a measured response; the preliminary
p95 command-to-received-image estimate was 124 ms. In a separate full run, the same profile held 27.73 fps (27.72 fps while driving), 0.924 real-time factor, and a 42.62 ms p95 inter-frame gap. All 20 driving starts moved the rover; all 20 optically timed pulses registered, at 94.86 ms median and 121.91 ms p95. Matching CameraInfo arrived for all 1,123 frames in the pacing window. This is measured to the raw subscriber, before display presentation, and is not a full mission or physical controller test. The tested D3D12
runs logged a Gazebo crash during shutdown and are not the recommended profile.

To reproduce the 320×240 profile, keeping the live operator session separate:

```bash
export TERRA_GZ_DOMAIN=180 TERRA_GZ_PORT=4184
TERRA_GZ_CAMERA_RENDER=egl TERRA_GZ_CAMERA_SHADOWS=off TERRA_GZ_CAMERA_AA=off \
  bash "Full Rover Operator Sim/gazebo/run_controls.sh" --front-camera-benchmark 320x240
```

### Moving-rover route with front-only and observer feeds

Run the same route serially with the fixed observer camera disabled, then enabled,
then disabled again to bracket background-load drift. The front feed requests
30 Hz at 320×240; the optional static third-person sensor requests 8 Hz at
320×240. Both render inside the same simulation, with no native 3D viewport.

```bash
export TERRA_GZ_DOMAIN=180 TERRA_GZ_PORT=4184 TERRA_GZ_DRIVE_ROUTE=1
export TERRA_GZ_CAMERA_RENDER=egl TERRA_GZ_CAMERA_SHADOWS=off TERRA_GZ_CAMERA_AA=off
for observer in 0 1 0; do
  TERRA_GZ_ROUTE_OBSERVER="$observer" \
    bash "Full Rover Operator Sim/gazebo/run_controls.sh" --front-camera-benchmark 320x240
done
```

The automation sends forward, reverse, both strafes, a pivot, and a moving turn
through the existing command gateway and checks body-frame displacement and yaw
from Gazebo odometry. It then uses odometry to park automatically on a virtual
target and verifies position and near-zero speed. The probe reports driving-only
front FPS, route FPS and p95 frame gaps, matched CameraInfo, observer FPS, and
progress of simulation time versus wall time. The six maneuver starts are also
checked for a sustained image change at the ROS subscriber; these are small-sample
latency estimates, not screen measurements or a human camera-only course.

In the first comparison, front-only delivery averaged **27.37 FPS while
driving** at 0.919 real time. With the observer camera enabled, front delivery
fell to **11.40 FPS while driving**, the observer delivered 3.06 FPS, and
simulation speed fell to 0.383. The left strafe fell short of its distance
threshold with the observer on, so the run stopped before the repeat
front-only trial. The rover parked within 0.11 m and was stationary in both
completed runs. The observer should stay disabled during practice for now.

### Native front-camera pilot

On Ubuntu 24.04 with the ROS 2 Jazzy apt repository configured, install
`ros-jazzy-ros-gz` and `python3-pyqt5`. The MDRS mode also needs
`python3-numpy` and `python3-scipy`. WSL needs WSLg for the native windows.

Launch the isolated pilot only once on the Dell. It uses PyQt5 in Ubuntu,
native ROS 2 velocity input, Gazebo's actual 320×240 front feed, and the
existing swerve controller. No browser or build of the web UI is required.
Keep the Gazebo viewport and observer off for this configuration.

```bash
TERRA_GZ_DOMAIN=181 QT_QPA_PLATFORM=xcb \
  bash "Full Rover Operator Sim/gazebo/run_controls.sh" --front-camera-pilot
```

Click the Terra Rover window. Use W/S to move, A/D to strafe, Q/E to
rotate, and Space to stop. Losing focus or losing fresh frames clears held
input. The existing 250 ms watchdog still stops stale commands. Aim for the
orange square. Closing the window stops this isolated simulation, not another
Gazebo session. The pilot is for camera-only keyboard driving; controller,
arm and observer controls are not wired into this window.

### Optional third-person spectator

Start either native pilot first. Once the rover has spawned, copy the launcher's
`GZ_PARTITION` line into a second Ubuntu terminal. In that terminal run:

```bash
source /opt/ros/jazzy/setup.bash
# Paste the printed export GZ_PARTITION=... line here.
gz sim -g
```

This opens a viewport on the **same** rover and terrain, not another physics
server or the benchmark's extra camera sensor. In the Gazebo entity tree,
select `terra_rover` and use **Move To** to center it, or run this in another
terminal with the same ROS setup and partition:

```bash
gz service -s /gui/move_to --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 5000 --req 'data: "terra_rover"'
```

Focus the Terra Rover window to drive; the Gazebo viewport is for the observer.
Close just the viewport if it slows the pilot. The native viewer's performance
is separate from the fixed observer sensor numbers above.

## MDRS survey-based terrain pilot

The terrain is a 1.024 km square around the public Mars Desert Research Station
area in Utah, in metres in UTM zone 12N. It uses a USGS 3DEP bare-earth elevation
export and a matching USDA NAIP aerial image served by USGS. The exact source extents and URLs
are recorded in `terrain/mdrs/sources.json`. The elevation export preserves the
approximately 2 m samples in the bundled data. The default Gazebo mesh uses
approximately 4 m collision/render spacing near the training spawn, and 8 m
farther away, with one continuous triangulation to avoid seams. There
is no vertical exaggeration. Horizontal offsets and heights refer to the
selected open-ground training spawn, not an organizer-provided start location.
Data credit: [USGS 3DEP elevation](https://www.usgs.gov/3d-elevation-program)
and [USDA NAIP imagery](https://www.fsa.usda.gov/Internet/FSA_Notice/ap_26.pdf),
delivered through The National Map.

From the repository root in Ubuntu 24.04 WSL:

```bash
TERRA_GZ_DOMAIN=181 QT_QPA_PLATFORM=xcb \
  bash "Full Rover Operator Sim/gazebo/run_controls.sh" --mdrs-pilot
```

Close any already-running native pilot before starting this one. The flat
`--front-camera-pilot` remains available. Both use the original rover geometry,
the first-person feed, and the same simulated steering controller. The modeled
landforms and colors are based on public surveys; rock-scale obstacles,
traction, buildings, seasonal changes, and the 2027 course are not surveyed or
provided by this world. Use it for navigation practice, not for inferring the
competition route or exact slopes below the sampling resolution.

Run the independent 320×240 terrain smoke test without replacing the live pilot:

```bash
TERRA_GZ_DOMAIN=180 TERRA_GZ_PORT=4184 TERRA_GZ_TERRAIN=mdrs \
  TERRA_GZ_CAMERA_RENDER=egl TERRA_GZ_CAMERA_AA=off \
  bash "Full Rover Operator Sim/gazebo/run_controls.sh" --front-camera-benchmark 320x240
```

The Dell smoke test on the adaptive mesh measured 0.924 m forward, 35 degrees
of pivot, and a stationary finish, with 25.52 FPS and 0.847 real-time factor.
The view is the native simulated front camera, not a browser-rendered proxy.

## Experimental CAD gripper contact

The default simulated rover does not change. This standalone trial adds two
prismatic jaw links with collision pads fitted to the ARM-0610 STEP export.
Use a fresh directory and a separate Gazebo partition:

```sh
export GZ_PARTITION=terra-gripper-trial
work=$(mktemp -d)
python3 compose_model.py "$work" --dynamic --gripper-profile gripper_contact_trial.example.json
gz sdf --check "$work/terra_rover.sdf"
gz sim -s -r empty.sdf
```

In another terminal, set `GZ_PARTITION` to the same private value, source ROS
2 Jazzy, and spawn `"$work/terra_rover.sdf"` with `ros_gz_sim create`. Then
publish a local Gazebo target, in metres **per jaw**:

```sh
gz topic -t /terra_gz/gripper/travel_m -m gz.msgs.Double -p 'data: 0.02'
```

The ARM-0617 export shows an 87.88 mm gap between the rubbing faces. Inventor
lists a 45.72 mm range for the active slider. The other slider is suppressed
in that CAD pose; the trial sends matching inward travel targets on opposite
axes. That is not proof of rigid mechanical coupling under load. End stops
are further bounded by pad contact, not an assumed servo-angle conversion.
The head rotates over its CAD range from -90 to 0 degrees. The drill stays at the exported position. The trial profile
does not represent measured grip force, friction, approach speed, mass,
backlash, or compliance. Never use it to command hardware.

For an automated friction-sensitive grasp/lift/release test with a 40 mm
simulated specimen, install optional `mujoco==3.3.7` in a separate Python
environment and run:

```sh
python3 '../0596 arm/arm_0610_contact_trial.py' --pad-friction .5 --actuator-force 12
```

Neither trial predicts the real payload rating. Measure the per-jaw travel,
the loaded force, and the slip threshold before using it that way.

### ARM-0617 camera pair

```bash
TERRA_GZ_GRIPPER_CAMERAS=both bash run_controls.sh --gui
```

Use `1` or `2` to render a single feed. Each stream publishes
`/terra_gz/gripper/camera_N/image_raw` and `camera_info` through ROS 2.
Gazebo uses the same zero-angle CAD mounts and nominal 66° × 41° optics as the
standalone simulator. The mounted geometry can block those views. By default
these cameras are off, so the native driving path does not pay to render them.
Use `TERRA_GZ_GRIPPER_WIDTH=640` for 640 × 360 instead of 320 × 180.
The surfaces and occlusion are simulated; lens, exposure, crop and image
rotation still require reference footage from the installed cameras.

To also start the experimental contact model, set
`TERRA_GZ_GRIPPER_PROFILE="$PWD/gripper_contact_trial.example.json"` before
launch. The cameras then follow the articulated head. Command per-jaw inward
travel in metres on `/terra_gz/gripper/travel_m` or head tilt in radians on
`/terra_gz/gripper/head_rad` in the isolated simulation ROS domain.

With the contact profile enabled, the operator station's gripper input
(the right stick vertical axis or gripper nudge buttons) moves the jaws.
The displayed open percentage is measured from both simulated jaw joints.
The ROS head command is separate from the six arm joints. Camera images
are also available in a ROS image viewer, for example `rqt_image_view`.

### Contact practice and controller feedback

Build the web operator station once with `npm ci && npm run build` in
`../operator-station`. From this directory start the isolated scene:

```bash
TERRA_GZ_GRIPPER_PROFILE="$PWD/gripper_contact_trial.example.json" \
TERRA_GZ_CONTACT_TARGET=1 bash run_controls.sh --gui
```

Open the printed operator URL. Select **Arm** to use the six joint sliders,
head tilt, and jaw opening separately. To feel contact, connect a controller,
press a button in the focused browser window, then close the jaws on the
yellow 40 mm practice block. Keep **Contact rumble** enabled. Fading or stale
pad data, inactive windows, and unsupported browser actuators stop rumble.

The feedback uses the simulated normal force on the gripper pads. The
reported current is an estimate from that force, not a measured motor
current. The contact fixture is fixed for repeatability. None of these
commands reach the physical rover.

### Chrome driving on the MDRS training area

Build the operator station with `npm ci && npm run build` in
`../operator-station`. Then start the physics server from this directory:

```bash
bash run_controls.sh --mdrs-web
```

Open the printed Chrome operator URL with `?ros=1`. The command runs
Gazebo headless by default; the native observer window and Gazebo camera
rendering are not needed for Chrome. Use `?ros=1&quality=full` only if the
laptop can handle the additional browser render load. For arm contact
practice, use the existing gripper profile or add it to this launch.

The arm end is forward for drive commands and cameras. The browser and
Gazebo use the same terrain triangles, aerial texture, and rock meshes;
Gazebo uses those rock meshes as collision shapes. The browser-only
preview blocks the chassis using a conservative geometric envelope. It
does not model tire forces or produce contact rumble.

Terrain is from the bundled [USGS 3DEP](https://www.usgs.gov/3d-elevation-program)
bare-earth survey and its matching USDA NAIP image. The near patch retains
the measured 2 m samples rather than the older 4 m near mesh. It starts on
relatively level ground east of a measured rise and preserves metre scale.
Practice rocks are authored, not surveyed objects or official obstacle
positions. The rigid ground does not model sand sinkage. The
[2027 URC Q&A](https://urc.marssociety.org/home/requirements-guidelines/qa)
describes variable natural terrain, loose slopes and steep faces but does
not specify the exact course or provide its surveyed surface.

### Drive with the suspension workbench setup

Build the operator station, then start this mode from the `gazebo` directory:

```bash
bash run_controls.sh --mdrs-suspension
```

Open the printed `?ros=1` URL. **Drive** uses a simplified arm and shows
measured wheel travel when the suspension profile is active. **Arm** loads
the detailed CAD and keeps the existing joint, IK, gripper and haptic controls.
Add `TERRA_GZ_GRIPPER_PROFILE="$PWD/gripper_contact_trial.example.json"`
if you also want the optional physical gripper profile.

The spring and separate compression/rebound damping come from the earlier
[standalone workbench](https://terra-suspension-3d.vercel.app/). The native model
uses the CAD workbench's shock length and motion ratio against wheel travel,
but approximates the wheel path as vertical. Each wheel responds to the
Gazebo contact forces; no controller chooses a spring setting based on the
terrain. This is a passive, uncalibrated model, not a verified hardware tune.
Use a copy of `suspension_workbench.example.json` with
`TERRA_GZ_SUSPENSION_PROFILE=/absolute/path/to/setup.json` for a comparison.
Use the same terrain, speed and payload for each run. The default
`--mdrs-web` still runs without the physical suspension profile. The optional physics profile
uses a 2 ms step by default. For solver comparisons, keep the step fixed;
`TERRA_GZ_SUSPENSION_STEP_S=.001` uses the more expensive 1 ms step.
