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
3D viewer. Use the lighter arm display meshes in the browser; the original CAD,
link and joint transforms, inertials, collisions, and shoulder limits are unchanged.

```bash
TERRA_GZ_VISUALS=lite bash "Full Rover Operator Sim/gazebo/run_controls.sh"
```

Open http://127.0.0.1:4174/?ros=1&lite=1 in a browser on the same machine.
The lighter browser mode reduces preview resolution, disables antialiasing and renders cameras only in the Cameras tab.
For a native viewer, add `--gui`; omit `TERRA_GZ_VISUALS=lite` for original
arm visual geometry, and omit `lite=1` from the URL for the full browser view.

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
