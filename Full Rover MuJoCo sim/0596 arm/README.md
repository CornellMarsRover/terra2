# 0596 arm

Start with the [0596 URDF](arm_0596_description/urdf/arm_0596.urdf), its [STL meshes](arm_0596_description/meshes/), and the [upstream IK instructions](UPSTREAM-README.md).

Imported from [Oaizer/arm0596-ik at `c265cc3`](https://github.com/Oaizer/arm0596-ik/tree/c265cc3bc47402f827bbbee152fe3c355f7c61a5). The URDF describes six joints and the visual geometry through the wrist flange. It still needs collision geometry, inertias, and actuator definitions for a physics simulation. See the [description package notes](arm_0596_description/README.md) for the CAD export details.

To build the ROS description package from the Terra root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths 'Full Rover MuJoCo sim/0596 arm/arm_0596_description' --packages-select arm_0596_description
```
