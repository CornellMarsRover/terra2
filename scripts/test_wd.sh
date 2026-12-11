#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash

export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
colcon test --base-paths src --packages-select cmr_utils cmr_fabric \
    --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base build/cmr_utils --verbose
colcon test-result --test-result-base build/cmr_fabric --verbose

# The other files in this directory are hardware probes.
python3 -m pytest -q src/cmr_servo_control/test/test_ee_control_packet.py \
    src/cmr_servo_control/test/test_end_effector_servo_mapper.py

# Keep the 0596 command watchdog covered without a desktop or ROS graph.
python3 "Full Rover Operator Sim/0596 arm/test_arm_sim_jog_input.py"
