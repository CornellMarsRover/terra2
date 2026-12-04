#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-118}"
export GZ_PARTITION="terra-smoke-$$"

log_dir=$(mktemp -d)
export ROS_LOG_DIR="$log_dir/ros"
pids=()
cleanup() {
    local result=$?
    kill -TERM "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
    if (( result != 0 )); then
        tail -n 50 "$log_dir"/*.log >&2
        printf 'Smoke logs: %s\n' "$log_dir" >&2
    fi
}
trap cleanup EXIT

timeout -k 3s 90s ros2 launch ros_gz_sim gz_sim.launch.py gz_args:='-r -s empty.sdf' \
    >"$log_dir/gazebo.log" 2>&1 &
pids+=("$!")
timeout -k 3s 90s ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
    >"$log_dir/bridge.log" 2>&1 &
pids+=("$!")
timeout 25 ros2 topic echo /clock rosgraph_msgs/msg/Clock --once --qos-reliability best_effort >/dev/null
echo 'Gazebo Harmonic clock arrived in ROS.'

timeout -k 3s 90s ros2 launch autonomous_navigation sim_autonomy.launch.py >"$log_dir/autonomy.log" 2>&1 &
pids+=("$!")
python3 - <<'PY'
import time

from geometry_msgs.msg import TwistStamped
import rclpy
from std_msgs.msg import Float32MultiArray

expected = {'state_machine', 'object_detection', 'localization_sim', 'costmap',
            'local_planner', 'global_planner', 'controller'}
target_topic = '/autonomy/target/local'
poses, targets = [], []

rclpy.init()
node = rclpy.create_node('terra_sim_smoke')
node.create_subscription(TwistStamped, '/autonomy/pose/robot/global', poses.append, 10)
node.create_subscription(Float32MultiArray, target_topic, targets.append, 10)
deadline = time.monotonic() + 30
try:
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        missing = expected.difference(node.get_node_names())
        publishers = node.get_publishers_info_by_topic(target_topic)
        if (not missing and poses and targets and len(publishers) == 1
                and publishers[0].node_name == 'global_planner'):
            assert list(targets[-1].data) == [5.0, 0.0], 'Unexpected first local target'
            break
    else:
        raise SystemExit(f'Missing nodes: {sorted(missing)}. Pose count: {len(poses)}. '
                         f'Target count: {len(targets)}. Local publishers: '
                         f'{[publisher.node_name for publisher in publishers]}')
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
if grep -qE 'process has died|Traceback' "$log_dir/autonomy.log"; then
    exit 1
fi
echo 'All seven autonomy nodes are running. Verified the pose and first local target.'
