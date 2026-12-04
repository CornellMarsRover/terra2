# ARM-0596 robot description

This ROS 2 package uses visual meshes exported from the Inventor Free model state. It includes the base through the wrist flange and omits the end-effector assembly. The CAD snapshot defines zero for all six joints.

Place this directory in the `src` folder of a ROS 2 workspace. Run `colcon build --packages-select arm_0596_description` and source `install/setup.bash`. The installed URDF is under `share/arm_0596_description/urdf/arm_0596.urdf`. Load it with a robot description publisher and display it in RViz using `base_link` as the fixed frame. Publish six joint positions with `joint_state_publisher_gui` to inspect motion.

Inventor rejected the STL export for `ARM-0598-027:1`, so that occurrence is absent. Wrist components were grouped by the CAD relationships and need articulated verification. Collision geometry, mass properties, calibrated joint limits, and motor mappings are pending.
