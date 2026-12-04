# Gazebo Harmonic migration

This first checkpoint only spawns the assembled DRV-0706 chassis and 0596 arm
in a held, static pose. The mesh sources and seated arm transform are shared
with the operator station. No physical inertias, contacts, actuation, camera
feeds, or operator commands are validated in Gazebo yet. The browser sim
remains unchanged.

On Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic and ros_gz installed:

```bash
bash "Full Rover Operator Sim/gazebo/smoke_spawn.sh"
```

The script generates a temporary URDF and SDF, checks the 22 visuals and
14 movable joints, spawns the rover into an isolated Gazebo world and
verifies the ROS 2 simulation clock. It starts no hardware drivers.
