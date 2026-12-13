#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
# Independent sessions reuse the same world and topic names without crossing streams.
export GZ_PARTITION="terra-drive-$BASHPID" ROS_DOMAIN_ID=${TERRA_GZ_DOMAIN:-179}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_HOME=$(mktemp -d)
work=$(mktemp -d)
jobs=()
trap 'for pid in "${jobs[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done; wait || true; rm -rf -- "$work" "$ROS_HOME"' EXIT
pilot=false
if [[ "${1:-}" == "--mdrs-suspension" ]]; then
    export TERRA_GZ_TERRAIN=mdrs-practice
    export TERRA_GZ_SUSPENSION_PROFILE=${TERRA_GZ_SUSPENSION_PROFILE:-"$here/suspension_workbench.example.json"}
    shift
fi
if [[ "${1:-}" == "--mdrs-web" ]]; then
    export TERRA_GZ_TERRAIN=mdrs-practice
    shift
fi
if [[ "${1:-}" == "--mdrs-pilot" ]]; then
    export TERRA_GZ_TERRAIN=mdrs
    set -- --front-camera-pilot
fi
if [[ "${1:-}" == "--front-camera-pilot" ]]; then
    [[ "$ROS_DOMAIN_ID" == 181 ]] || { echo "Native pilot requires domain 181"; exit 2; }
    # The ROS pilot domain is fixed, so only one keyboard pilot may own it.
    exec 9>"${XDG_RUNTIME_DIR:-$HOME}/terra-gazebo-pilot-181.lock"
    flock -n 9 || { echo "Native camera pilot is already running"; exit 2; }
    unset ROS_DISCOVERY_SERVER TERRA_GZ_CAPTURE TERRA_GZ_CAMERA_HIDE_ROVER
    export TERRA_GZ_DRIVE_ROUTE=1 TERRA_GZ_ROUTE_OBSERVER=0
    export TERRA_GZ_CAMERA_RENDER=egl TERRA_GZ_CAMERA_ENGINE=ogre2 TERRA_GZ_CAMERA_SHADOWS=off TERRA_GZ_CAMERA_AA=off
    pilot=true
    set -- --front-camera-pilot 320x240
fi
camera_bench=false
if [[ "${1:-}" == "--front-camera-benchmark" ]]; then
    camera_bench=true
    ulimit -c 0 # Driver experiments must not generate large core dump files.
    case "${2:-}" in off|640x480|320x240) ;; *) echo "Expected off, 640x480 or 320x240"; exit 2;; esac
    if [[ "${TERRA_GZ_PORT:-}" != 4184 || "$ROS_DOMAIN_ID" != 180 || -n "${TERRA_GZ_CAPTURE:-}" ]]; then
        echo "Use domain 180 and port 4184, with observer capture unset"; exit 2
    fi
    python3 -c 'import socket; s=socket.socket(); s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1); s.bind(("127.0.0.1",4184)); s.close()'
    unset ROS_DISCOVERY_SERVER
fi
gripper_profile=()
if [[ -n "${TERRA_GZ_GRIPPER_PROFILE:-}" ]]; then
    gripper_profile=(--gripper-profile "$TERRA_GZ_GRIPPER_PROFILE")
fi
suspension_profile=()
if [[ -n "${TERRA_GZ_SUSPENSION_PROFILE:-}" ]]; then
    if [[ ! -r "$TERRA_GZ_SUSPENSION_PROFILE" ]]; then
        echo "Suspension profile not readable: $TERRA_GZ_SUSPENSION_PROFILE" >&2
        exit 2
    fi
    suspension_profile=(--suspension-profile "$TERRA_GZ_SUSPENSION_PROFILE")
    export GZ_SIM_SYSTEM_PLUGIN_PATH="$work:$here${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
fi
python3 "$here/compose_model.py" "$work" --dynamic "${gripper_profile[@]}" "${suspension_profile[@]}"

world=empty.sdf
render_opts=()
if [[ "${TERRA_GZ_TERRAIN:-}" == mdrs-practice ]]; then
    world="$work/terra_mdrs_practice.sdf"
    python3 "$here/mdrs_practice.py" "$world" --rover "$work/terra_rover.sdf"
    gz sdf --check "$world"
fi
if [[ -n "${TERRA_GZ_CAPTURE:-}" ]]; then
    world="$work/terra_world.sdf"
    python3 "$here/make_world.py" "$world" --capture "$TERRA_GZ_CAPTURE"
    render_opts=(--headless-rendering)
fi
server_env=()
if $camera_bench || $pilot; then
    world="$work/benchmark.sdf"
    python3 "$here/front_camera_world.py" "$work/terra_rover.sdf" "$world" "$2"
    mkdir -p "$work/server-home"
    server_env=(env HOME="$work/server-home" GZ_HOMEDIR="$work/server-home")
    if [[ "$2" != off ]]; then
        case "${TERRA_GZ_CAMERA_RENDER:-egl}" in
            egl) render_opts=(--headless-rendering) ;;
            wsl-d3d12)
                [[ -n "${DISPLAY:-}" && -c /dev/dxg && -r /usr/lib/wsl/lib/libd3d12.so ]] ||
                    { echo "WSL GPU or X display unavailable"; exit 2; }
                server_env+=(GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=Intel
                             LD_LIBRARY_PATH="/usr/lib/wsl/lib:${LD_LIBRARY_PATH:-}")
                ;;
            *) echo "Expected TERRA_GZ_CAMERA_RENDER=egl or wsl-d3d12"; exit 2 ;;
        esac
    fi
fi
gripper_cameras=()
case "${TERRA_GZ_GRIPPER_CAMERAS:-}" in
    '') ;;
    1|2) gripper_cameras=("$TERRA_GZ_GRIPPER_CAMERAS") ;;
    both) gripper_cameras=(1 2) ;;
    *) echo 'TERRA_GZ_GRIPPER_CAMERAS must be 1, 2 or both'; exit 2 ;;
esac
if (( ${#gripper_cameras[@]} )); then
    if [[ "$world" == empty.sdf ]]; then world="$work/terra_gripper_world.sdf"; fi
    python3 "$here/gripper_cameras.py" "$work/terra_rover.sdf" "$world"         "$TERRA_GZ_GRIPPER_CAMERAS" --width "${TERRA_GZ_GRIPPER_WIDTH:-320}"
    render_opts=(--headless-rendering)
fi
if (( ${#suspension_profile[@]} )); then
    if [[ "$world" == empty.sdf ]]; then
        world="$work/suspension_flat.sdf"
        python3 "$here/make_world.py" "$world"
    fi
    # A 500 Hz native step is close to the workbench's 480 Hz integration
    # and reduces per-step rigid-contact CPU cost on operator laptops.
    python3 - "$world" "${TERRA_GZ_SUSPENSION_STEP_S:-.002}" <<'PY_STEP'
import sys
from xml.etree import ElementTree as ET
path, raw = sys.argv[1:]
step = float(raw)
if not .001 <= step <= .0025:
    raise SystemExit("Use a suspension physics step in the 1 to 2.5 ms range.")
tree = ET.parse(path)
physics = tree.find("./world/physics")
if physics is None:
    raise SystemExit("Suspension world lacks a physics profile.")
size = physics.find("max_step_size")
if size is None:
    size = ET.SubElement(physics, "max_step_size")
size.text = str(step)
tree.write(path, encoding="utf-8", xml_declaration=True)
PY_STEP
fi
gz sdf --check "$work/terra_rover.sdf"
setsid "${server_env[@]}" gz sim -s -r -v 3 "${render_opts[@]}" "$world" >"$work/gazebo.log" 2>&1 &
jobs+=($!)
ready=
for _ in $(seq 1 40); do
    if gz service -l | grep -q '^/world/empty/create$'; then ready=true; break; fi
    sleep .25
done
if [[ -z $ready ]]; then cat "$work/gazebo.log"; exit 1; fi
spawn_z=.025
spawn_yaw=0
if [[ "${TERRA_GZ_TERRAIN:-}" == mdrs && -f "$work/mdrs-runtime.json" ]]; then
    spawn_yaw=2.3
fi
ros2 run ros_gz_sim create -world empty -name terra_rover -z "$spawn_z" -Y "$spawn_yaw" -file "$work/terra_rover.sdf"
names=(joint_{1..6} {front_left,front_right,rear_left,rear_right}_{steer,wheel}_joint)
# Gazebo supplies feedback; ROS publishes joint setpoints in the opposite direction.
bridges=('/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
         '/terra_gz/joints@sensor_msgs/msg/JointState[gz.msgs.Model'
         '/terra_gz/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry')
for joint in "${names[@]}"; do
    bridges+=("/terra_gz/cmd/$joint@std_msgs/msg/Float64]gz.msgs.Double")
done
for index in "${gripper_cameras[@]}"; do
    prefix="/terra_gz/gripper/camera_$index"
    bridges+=("$prefix/image_raw@sensor_msgs/msg/Image[gz.msgs.Image"
              "$prefix/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo")
done
if (( ${#gripper_profile[@]} )); then
    bridges+=('/terra_gz/gripper/travel_m@std_msgs/msg/Float64]gz.msgs.Double'
              '/terra_gz/gripper/head_rad@std_msgs/msg/Float64]gz.msgs.Double'
              '/terra_gz/gripper/contact/left@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'
              '/terra_gz/gripper/contact/right@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts')
fi
if [[ -n "${TERRA_GZ_CAPTURE:-}" ]]; then
    bridges+=('/terra_gz/preview@sensor_msgs/msg/Image[gz.msgs.Image')
fi
if { $camera_bench || $pilot; } && [[ "$2" != off ]]; then
    bridges+=('/camera_0/image_raw@sensor_msgs/msg/Image[gz.msgs.Image'
              '/camera_0/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo')
    if [[ "${TERRA_GZ_DRIVE_ROUTE:-}" == 1 && "${TERRA_GZ_ROUTE_OBSERVER:-}" == 1 ]]; then
        bridges+=('/terra_gz/observer/image@sensor_msgs/msg/Image[gz.msgs.Image')
    fi
fi
setsid ros2 run ros_gz_bridge parameter_bridge "${bridges[@]}" >"$work/bridge.log" 2>&1 &
jobs+=($!)
if [[ "${1:-}" == "--gui" ]]; then
    setsid gz sim -g >"$work/gui.log" 2>&1 &
    jobs+=($!)
fi
if $pilot; then
    # A manually opened spectator needs the same partition, not a new simulation.
    printf 'Optional spectator: export GZ_PARTITION=%s\n' "$GZ_PARTITION"
    setsid python3 "$here/operator_controls.py" --pilot "${gripper_profile[@]}" &
    jobs+=($!)
    setsid python3 "$here/native_camera_pilot.py" &
    jobs+=($!)
    wait -n "${jobs[@]}"
    exit $?
fi
setsid python3 "$here/operator_controls.py" --port "${TERRA_GZ_PORT:-4174}" --spawn 0 0 "$spawn_z" "$spawn_yaw" "${gripper_profile[@]}" "${suspension_profile[@]}" &
jobs+=($!)
echo "Gazebo operator station at http://127.0.0.1:${TERRA_GZ_PORT:-4174}/?ros=1"
if [[ "${TERRA_GZ_CONTACT_TARGET:-0}" == 1 ]]; then
    (( ${#gripper_profile[@]} )) || { echo "Contact practice requires TERRA_GZ_GRIPPER_PROFILE"; exit 2; }
    ready=
    for _ in $(seq 1 60); do
        if curl -fsS --max-time 1 "http://127.0.0.1:${TERRA_GZ_PORT:-4174}/api/sim/state" 2>/dev/null |
            grep -q '"backend": "gazebo"'; then ready=true; break; fi
        sleep .25
    done
    if [[ -z $ready ]]; then echo "Timed out waiting for live operator feedback"; exit 2; fi
    sleep 1
    python3 "$here/contact_practice.py" "$work/arm0610_contact_specimen.sdf"
fi
if $camera_bench; then
    result=0
    if [[ "${TERRA_GZ_TERRAIN:-}" == mdrs ]]; then
        python3 "$here/test_mdrs_live.py" || result=$?
    elif [[ "${TERRA_GZ_DRIVE_ROUTE:-}" == 1 ]]; then
        python3 "$here/benchmark_drive_route.py" || result=$?
    else
        python3 "$here/benchmark_front_camera.py" "$2" || result=$?
    fi
    if [[ "$2" != off ]]; then
        find "$work/server-home" -iname '*ogre*.log' -exec grep -Ei 'GL_RENDERER|GL_VENDOR|GL_VERSION|EGL.*(device|version)|RenderSystem Name' {} + || true
    fi
    if [[ $result != 0 ]]; then tail -n 45 "$work"/{gazebo,bridge}.log; fi
    exit "$result"
elif [[ "${1:-}" == "--suspension-smoke" ]]; then
    (( ${#suspension_profile[@]} )) || { echo "Suspension smoke requires a profile"; exit 2; }
    python3 "$here/test_suspension_live.py" || { tail -n 35 "$work/gazebo.log"; exit 1; }
elif [[ "${1:-}" == "--steering-test" ]]; then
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
