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
