---
name: ros-workspace
description: Write or review Terra ROS 2 Jazzy package code, launch files, dependencies, simulation adapters, and hardware interfaces.
---

# Change and review the workspace

Find the installed entry point and follow its launch file, configuration, and subscribers or publishers. Preserve topic names, types, frame conventions, and hardware defaults unless the task calls for a migration. Keep dependencies in `package.xml`. Use released Jazzy packages where they cover the existing behavior.

For Gazebo, read [simulation context](../../../docs/simulation.md). Make hardware and simulation use the same ROS interface where possible. Start one publisher for each authoritative clock, transform, or sensor stream. Check that simulation-only launches can run with no serial, CAN, or vendor SDK attached.

Keep a CPU path. Profile sensor and image paths before changing them. Prefer native libraries, fewer image copies, and bounded queues. Treat CUDA and vendor SDKs as opt-in and check fallback behavior before proposing a Jetson deployment.

Build changed packages and their dependents. Run the complete build when changing shared CMake, dependencies, or workspace setup. Exercise the installed launch or command that users run. Report the hardware, simulation, and timing checks you actually ran.

For C++ review, build with `--cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON` and pass the changed source files to `scripts/check_wd.sh`.
