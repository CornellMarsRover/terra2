#!/usr/bin/env bash
set -euo pipefail

duration_s="${1:-60}"
output_dir="${2:-artifacts/jetson_benchmark}"

if ! [[ "$duration_s" =~ ^[0-9]+$ ]] || [[ "$duration_s" -lt 1 ]]; then
  echo "Duration must be a positive integer number of seconds." >&2
  exit 2
fi
if ! command -v ros2 >/dev/null 2>&1; then
  echo "ROS 2 is not sourced. Source ROS Humble and the workspace first." >&2
  exit 1
fi

mkdir -p "$output_dir"
timestamp="$(date -u +%Y%m%dT%H%M%SZ)"
prefix="$output_dir/$timestamp"
pids=""

cleanup() {
  for pid in $pids; do
    kill "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

echo "Collecting $duration_s seconds of raw Jetson/ROS metrics in $output_dir"

if command -v tegrastats >/dev/null 2>&1; then
  timeout "$duration_s" tegrastats --interval 1000 > "${prefix}_tegrastats.log" &
  pids="$pids $!"
else
  echo "tegrastats is unavailable; GPU/thermal collection skipped." \
    > "${prefix}_tegrastats.log"
fi

for topic_name in \
  /zed/image \
  /camera/points \
  /autonomy/astronaut/gesture_perception \
  /autonomy/astronaut/voice_command; do
  safe_name="$(printf '%s' "$topic_name" | tr '/' '_')"
  timeout "$duration_s" ros2 topic hz --window 50 "$topic_name" \
    > "${prefix}${safe_name}_hz.log" 2>&1 &
  pids="$pids $!"
done

(
  end_s=$((SECONDS + duration_s))
  while [[ "$SECONDS" -lt "$end_s" ]]; do
    date -u +%Y-%m-%dT%H:%M:%SZ
    ps -eo pid,pcpu,rss,comm,args | grep -E \
      'human_gesture_detection|astronaut_voice_command|astronaut_command_fusion|astronaut_mission' \
      | grep -v grep || true
    sleep 1
  done
) > "${prefix}_process.log" &
pids="$pids $!"

wait || true
trap - EXIT INT TERM
echo "Benchmark capture complete: ${prefix}_*.log"
echo "These are raw measurements; review them on the tested Jetson before tuning."
