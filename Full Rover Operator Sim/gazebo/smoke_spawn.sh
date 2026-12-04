#!/usr/bin/env bash
# Start, test and stop a Gazebo geometry fixture. This never drives hardware.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION="terra-smoke-$BASHPID"
export ROS_DOMAIN_ID=59 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOCALHOST_ONLY=1
work=$(mktemp -d)
pid=
bridge=
cleanup() {
  if [[ -n $bridge ]]; then kill "$bridge" 2>/dev/null || true; wait "$bridge" 2>/dev/null || true; fi
  if [[ -n $pid ]]; then kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; fi
  rm -f -- "$work"/*.sdf "$work"/*.urdf "$work"/*.obj "$work"/*.mtl "$work"/*.stl "$work"/*.log
  rmdir -- "$work"
}
trap cleanup EXIT

python3 "$here/compose_model.py" "$work"
gz sdf --check "$work/terra_rover.sdf"
gz sim -s -r -v 3 empty.sdf >"$work/gazebo.log" 2>&1 &
pid=$!
ready=
for _ in $(seq 1 40); do
  if gz service -l | grep -q '^/world/empty/create$'; then ready=true; break; fi
  if ! kill -0 "$pid" 2>/dev/null; then break; fi
  sleep .25
done
if [[ -z $ready ]]; then cat "$work/gazebo.log"; exit 1; fi
ros2 run ros_gz_sim create -world empty -name terra_rover -file "$work/terra_rover.sdf"
gz model --list | grep -q 'terra_rover'
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' >"$work/bridge.log" 2>&1 &
bridge=$!
timeout 15 ros2 topic echo --once /clock rosgraph_msgs/msg/Clock
echo 'PASS: combined CAD rover spawned; Gazebo clock observed in ROS 2.'
