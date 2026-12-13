# Full Rover Operator Sim

Start here for full-rover simulation work. Each subsystem has its own folder for models, meshes, and notes. The combined rover runs in Gazebo Harmonic with ROS 2 Jazzy.

| Work area | What belongs here |
| --- | --- |
| [Gazebo simulator](gazebo/README.md) | Native camera pilot, optional spectator, controls, and live tests |
| [Browser operator station](operator-station/README.md) | DualShock, IK/FK, and browser preview |
| [0596 arm](<0596 arm/README.md>) | 0596 arm description, meshes, joints, and actuators |
| [0415 arm](<0415 arm/README.md>) | 0415 arm description, meshes, joints, and actuators |
| [Drives](drives/README.md) | Chassis, wheels, steering, and drive actuators |
| [Optics](optics/README.md) | Camera mounts, sensor frames, and camera settings |
| [Terrain](terrain/README.md) | Practice terrain and the lander model |

Use the imported 0596 arm for the first rover configuration. The 0415 arm has a reserved folder for later work. The [Gazebo and ROS checks](../docs/simulation.md) cover the existing simulation base.

### Arm rock practice

In Chrome, select **Arm / Rock practice**. Pick a numbered approach pose,
lower with **Z Up −**, close the jaws, then lift. Opening the jaws drops the
rock. The upper-arm camera follows J4, the two wrist cameras follow the CAD head,
and Rover front is a fixed
practice view. **Reset rocks** restores the three starting positions.
The **Gripper TOF** light below the Arm controls is green for a hit closer
than 75% of the CAD jaw-tip distance, yellow from that cutoff through 75 mm
beyond the tips, and red otherwise.
It raycasts the practice rocks, rover, and ground from between the jaws.
The mount and beam angle are estimates; the practice light is not hardware telemetry.

The practice wrist starts half-turned. In practice, the CAD gripper body and
jaws stop at the floor during jogging, wrist/head movement, and jaw motion.
Loose rocks can be nudged by either jaw pad, the gripper base, or the tilting
head. A rock is held when both pads reach it during closure. Each jaw stops at
the rendered rock surface; the rock follows the wrist and falls after release.
This uses convex CAD housing shapes and pad contact, not a friction solver.
With **Rumble** on, a loaded grip gives a steady buzz and floor contact
gives a short thump whose strength follows the approach speed. The pad load and
current readouts are synthetic grip estimates; the ground thump is separate.
Use **Test rumble** to check the browser output. If standard rumble is silent
on a wired DualSense in Chrome, select **Enable DualSense USB** and choose
the controller. This gives the local page permission to write vibration
commands directly; stick and button input still use the Gamepad API.
The practice base is stationary and never sends arm motion to Gazebo.
Select **Gazebo arm** for the live arm controls and Gazebo pad-force feedback.
