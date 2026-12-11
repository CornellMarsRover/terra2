#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash

export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-3}"
export CMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
arm_description="Full Rover Operator Sim/0596 arm/arm_0596_description"
exec colcon build --base-paths src "$arm_description" --parallel-workers 2 --symlink-install "$@"
