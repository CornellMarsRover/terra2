#!/usr/bin/env bash
# Render top and side inspection views at neutral steering, without commanding motion.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
out=$(realpath -m -- "${1:?Specify an output directory for the inspection PNGs}")
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=178
export GZ_PARTITION="terra-wheel-views-$BASHPID"
work=$(mktemp -d)
export ROS_HOME="$work/ros"
jobs=()
trap 'for pid in "${jobs[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done; wait || true; rm -rf -- "$work"' EXIT
python3 "$here/compose_model.py" "$work"
python3 "$here/make_world.py" "$work/terra_world.sdf" --capture "$out" --alignment
setsid gz sim -s -r -v 3 --headless-rendering "$work/terra_world.sdf" >"$work/gazebo.log" 2>&1 &
jobs+=($!)
ready=
for _ in $(seq 1 60); do
    if gz service -l | grep -q '^/world/empty/create$'; then ready=true; break; fi
    sleep .25
done
if [[ -z $ready ]]; then cat "$work/gazebo.log"; exit 1; fi
ros2 run ros_gz_sim create -world empty -name terra_rover -file "$work/terra_rover.sdf"
setsid ros2 run ros_gz_bridge parameter_bridge \
    '/terra_gz/top@sensor_msgs/msg/Image[gz.msgs.Image' \
    '/terra_gz/side@sensor_msgs/msg/Image[gz.msgs.Image' >"$work/bridge.log" 2>&1 &
jobs+=($!)
python3 "$here/capture_frame.py" "$out/Terra-wheel-alignment-top.png" /terra_gz/top
python3 "$here/capture_frame.py" "$out/Terra-wheel-alignment-side.png" /terra_gz/side
