#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
export GZ_PARTITION="terra-drive-$BASHPID" ROS_DOMAIN_ID=${TERRA_GZ_DOMAIN:-179}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_HOME=$(mktemp -d)
work=$(mktemp -d)
jobs=()
trap 'for pid in "${jobs[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done; wait || true; rm -rf -- "$work" "$ROS_HOME"' EXIT
model_opts=(--dynamic)
if [[ "${TERRA_GZ_VISUALS:-}" == "lite" ]]; then model_opts+=(--lite-visuals); fi
python3 "$here/compose_model.py" "$work" "${model_opts[@]}"
gz sdf --check "$work/terra_rover.sdf"
world=empty.sdf
render_opts=()
if [[ -n "${TERRA_GZ_CAPTURE:-}" ]]; then
    world="$work/terra_world.sdf"
    python3 "$here/make_world.py" "$world" --capture "$TERRA_GZ_CAPTURE"
    render_opts=(--headless-rendering)
fi
setsid gz sim -s -r -v 3 "${render_opts[@]}" "$world" >"$work/gazebo.log" 2>&1 &
jobs+=($!)
ready=
for _ in $(seq 1 40); do
    if gz service -l | grep -q '^/world/empty/create$'; then ready=true; break; fi
    sleep .25
done
if [[ -z $ready ]]; then cat "$work/gazebo.log"; exit 1; fi
ros2 run ros_gz_sim create -world empty -name terra_rover -z .025 -file "$work/terra_rover.sdf"
names=(joint_{1..6} {front_left,front_right,rear_left,rear_right}_{steer,wheel}_joint)
bridges=('/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
         '/terra_gz/joints@sensor_msgs/msg/JointState[gz.msgs.Model'
         '/terra_gz/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry')
for joint in "${names[@]}"; do
    bridges+=("/terra_gz/cmd/$joint@std_msgs/msg/Float64]gz.msgs.Double")
done
if [[ -n "${TERRA_GZ_CAPTURE:-}" ]]; then
    bridges+=('/terra_gz/preview@sensor_msgs/msg/Image[gz.msgs.Image')
fi
setsid ros2 run ros_gz_bridge parameter_bridge "${bridges[@]}" >"$work/bridge.log" 2>&1 &
jobs+=($!)
if [[ "${1:-}" == "--gui" ]]; then
    setsid gz sim -g >"$work/gui.log" 2>&1 &
    jobs+=($!)
fi
setsid python3 "$here/operator_controls.py" --port "${TERRA_GZ_PORT:-4174}" &
jobs+=($!)
echo "Gazebo operator station at http://127.0.0.1:${TERRA_GZ_PORT:-4174}/?ros=1"
if [[ "${1:-}" == "--steering-test" ]]; then
    python3 "$here/test_steering_live.py" "${@:2}"
elif [[ "${1:-}" == "--benchmark" ]]; then
    python3 "$here/benchmark_timing.py"
elif [[ "${1:-}" == "--test" ]]; then
    result=0
    python3 "$here/test_controls_live.py" || result=$?
    if [[ -n "${TERRA_GZ_CAPTURE:-}" ]]; then
        python3 "$here/capture_frame.py" "$TERRA_GZ_CAPTURE/Terra-Gazebo.png" || result=$?
        cp "$work/gazebo.log" "$TERRA_GZ_CAPTURE/gazebo-render.log"
    fi
    if [[ $result -ne 0 ]]; then tail -n 60 "$work"/{gazebo,bridge}.log; exit "$result"; fi
else
    wait "${jobs[-1]}"
fi
