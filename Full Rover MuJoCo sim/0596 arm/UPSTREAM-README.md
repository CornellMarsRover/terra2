# ARM-0596 Cartesian IK

Move the ARM-0596 wrist in RViz with XYZ targets, optional orientation, and jog buttons. Coordinates are expressed in metres from the URDF's `base_link` origin. Orientation inputs use ROS roll, pitch, and yaw in degrees.

## Run on Windows

Install Pixi. The repository includes the URDF and seven Inventor-derived STL meshes under `arm_0596_description/`.

```powershell
pixi install
$env:ROS_DOMAIN_ID = '59'
$env:ROS_AUTOMATIC_DISCOVERY_RANGE = 'LOCALHOST'
pixi run ros2 launch ./launch/arm_ik.launch.py
```

Start with **Reach forward**, then jog the wrist one axis at a time. **Inventor pose** returns the model to the exported Free pose. For repeatable moves, enter a target in metres and use **Move to target**.

## Check the solver

```powershell
pixi run python ./arm_0596_ik.py ./arm_0596_description/urdf/arm_0596.urdf --test
```

The GUI reads the joint chain from the URDF and uses a damped least-squares solver. It publishes joint states for visualization. Hardware limits, collision checking, and physical control are outside this demo.
