#!/usr/bin/env bash
set -e

if [[ ! -e /opt/ros/jazzy/setup.bash ]]; then
    echo 'Install ROS 2 Jazzy on Ubuntu 24.04 first.' >&2
    exit 1
fi

apt=(apt-get)
if (( EUID != 0 )); then
    apt=(sudo apt-get)
fi

"${apt[@]}" update
"${apt[@]}" install -y --no-install-recommends ros-jazzy-ros-gz ros-jazzy-gz-ros2-control
