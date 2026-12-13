# ARM-0596 robot description

This ROS 2 package uses visual meshes exported from the Inventor Free model state. It includes the base through the wrist flange and the installed ARM-0610 gripper visual from ARM-0617. The CAD snapshot defines zero for all six joints.

Place this directory in the `src` folder of a ROS 2 workspace. Run `colcon build --packages-select arm_0596_description` and source `install/setup.bash`. The installed URDF is under `share/arm_0596_description/urdf/arm_0596.urdf`. Load it with a robot description publisher and display it in RViz using `base_link` as the fixed frame. Publish six joint positions with `joint_state_publisher_gui` to inspect motion.

Inventor rejected the STL export for `ARM-0598-027:1`, so that occurrence is absent. Wrist components were grouped by the CAD relationships and need articulated verification. Collision geometry, mass properties, calibrated joint limits, and motor mappings are pending.

## Installed ARM-0610 visual

The shared URDF mounts the gripper as a second visual on `wrist_flange`, in
the position exported from the open ARM-0617 assembly. Four matching CAD
flange parts register the mount to the existing simulator mesh. The named
mount-plate face and model state distinguish the three equivalent bolt
orientations. The paired surface checks were within 0.30 mm at p95 across
all four matches. The mesh is in metres with 100,461 triangles; the source
assembly and its native design files are not included.

This is a fixed visual of the exported jaw pose. It does not add a joint,
collision shape, mass, or a new default TCP. The existing six joint states,
IK/FK, flange TF, camera calibration, and simulated task contact stay on
their existing interfaces. The standalone camera defaults to the original
practice view so existing vision tasks still work. Enable
`--gripper-camera-occlusion` to see how the installed gripper blocks the
current simulated camera; the real camera placement is not validated.
A jaw actuator or validated gripping contact
model needs separate geometry, motion limits, and control validation.
