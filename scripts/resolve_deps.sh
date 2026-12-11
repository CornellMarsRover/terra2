#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash

apt=(apt-get)
if (( EUID != 0 )); then
    apt=(sudo apt-get)
fi

# Noble packages with no rosdep mapping.
"${apt[@]}" install -y --no-install-recommends \
    gir1.2-gstreamer-1.0 libpstreams-dev python3-serial-asyncio
arm_description="Full Rover Operator Sim/0596 arm/arm_0596_description"
rosdep install --from-paths src "$arm_description" --ignore-src --rosdistro jazzy -y \
    --skip-keys 'gir1.2-gstreamer-1.0 libpstreams-dev python3-serial-asyncio'
