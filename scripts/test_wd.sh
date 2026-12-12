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

# Check the simulated arm control and ROS message paths without a desktop.
arm_sim="Full Rover Operator Sim/0596 arm"
python3 -m unittest discover -s "$arm_sim"
python3 "$arm_sim/arm_sim_ros_smoke.py"

# Check the CAD-based swerve vectors and operator gateway without Gazebo.
python3 -m unittest discover -s "Full Rover Operator Sim/operator-station/ros_sim"
