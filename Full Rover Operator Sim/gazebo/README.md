# Gazebo Harmonic operator preview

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

The static test verifies the 22 visual meshes, 14 movable joints and the
Gazebo clock. The second test drives forward and sideways, verifies measured
arm FK and an IK nudge, and checks that driving stops after input times out.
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
