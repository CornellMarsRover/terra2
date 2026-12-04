#!/usr/bin/env bash
# Smoke test for the Astrotech rover node (mock mode — no hardware).
#
# Build the payload and exercise its ROS interfaces with mock drivers.
#
# Requires ROS 2 Jazzy, colcon, FFmpeg, and the Foxglove bridge.
# Run from the repository root:
#
#     bash src/astrotech_rover/scripts/smoke_test.sh
#
set -eo pipefail

# This script lives at src/astrotech_rover/scripts/; repo root is three up.
REPO_ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "${REPO_ROOT}"

log() { printf '\033[1;34m[smoke]\033[0m %s\n' "$*"; }
fail() { printf '\033[1;31m[smoke FAIL]\033[0m %s\n' "$*" >&2; exit 1; }

# --- Step 1: source ROS and build our packages ---
log "sourcing /opt/ros/jazzy/setup.bash"
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-119}"

log "colcon build --packages-select cmr_msgs astrotech_rover"
colcon build \
    --packages-select cmr_msgs astrotech_rover \
    --symlink-install \
    --event-handlers console_cohesion+

log "sourcing install/setup.bash"
# shellcheck source=/dev/null
source install/setup.bash

# --- Step 2: launch the rover node (all features mocked) in the background ---
LOG_DIR="$(mktemp -d)"
LAUNCH_LOG="${LOG_DIR}/mock_launch.log"
export ROS_LOG_DIR="${LOG_DIR}/ros"
# Enable the retired feature paths only for this test configuration.
export ASTROTECH_CONFIG="${LOG_DIR}/astrotech_interfaces.yaml"
python3 - "$ASTROTECH_CONFIG" <<'PY'
from pathlib import Path
import sys

import yaml

source = Path('src/astrotech_rover/config/astrotech_interfaces.yaml')
config = yaml.safe_load(source.read_text())
for feature in ('mixing_servo', 'raman'):
    config[feature]['enabled'] = True
Path(sys.argv[1]).write_text(yaml.safe_dump(config))
PY
log "launching astrotech.launch.py with all features in MOCK mode (logs in ${LAUNCH_LOG})"
URC_AUGER_MOCK=1 URC_MIXING_SERVO_MOCK=1 URC_ANALYSIS_MOCK=1 URC_RAMAN_MOCK=1 URC_ENV_MOCK=1 \
    ros2 launch astrotech_rover astrotech.launch.py >"${LAUNCH_LOG}" 2>&1 &
MOCK_PID=$!
cleanup() {
    if kill -0 "${MOCK_PID}" 2>/dev/null; then
        log "terminating mock rover (pid ${MOCK_PID})"
        kill "${MOCK_PID}" 2>/dev/null || true
        wait "${MOCK_PID}" 2>/dev/null || true
    fi
}
trap cleanup EXIT

log "waiting 5 s for nodes to come up"
sleep 5

# --- Step 3: every expected topic must be advertised ---
EXPECTED_TOPICS=(
    "/astrotech/auger/state"
    "/astrotech/analysis/status"
    "/astrotech/mixing_servo/state"
    "/astrotech/raman/spectrum"
    "/astrotech/env/sample"
)
log "listing topics..."
ALL_TOPICS="$(ros2 topic list)"
for t in "${EXPECTED_TOPICS[@]}"; do
    if ! grep -qxF "${t}" <<<"${ALL_TOPICS}"; then
        echo "${ALL_TOPICS}"
        fail "expected topic ${t} not found"
    fi
    log "  ok: ${t}"
done

# --- Step 4: rate check — Raman must be > 0.5 Hz ---
log "measuring /astrotech/raman/spectrum rate"
RAMAN_HZ_OUT="$(timeout 10 env PYTHONUNBUFFERED=1 ros2 topic hz /astrotech/raman/spectrum 2>&1 || true)"
echo "${RAMAN_HZ_OUT}"
RAMAN_RATE="$(grep -Eo 'average rate: [0-9.]+' <<<"${RAMAN_HZ_OUT}" | tail -n 1 | awk '{print $3}')"
if [[ -z "${RAMAN_RATE}" ]]; then
    fail "could not parse rate for /astrotech/raman/spectrum"
fi
if awk "BEGIN{exit !(${RAMAN_RATE} > 0.5)}"; then
    log "  ok: /astrotech/raman/spectrum = ${RAMAN_RATE} Hz (> 0.5)"
else
    fail "/astrotech/raman/spectrum rate ${RAMAN_RATE} Hz <= 0.5"
fi

# --- Step 5: service call returns success on a valid angle ---
log "calling /astrotech/mixing_servo/set_angle with angle_deg=110"
SVC_OUT="$(timeout 15 ros2 service call /astrotech/mixing_servo/set_angle \
    cmr_msgs/srv/SetMixingServoAngle \
    '{angle_deg: 110}' 2>&1)"
echo "${SVC_OUT}"
if ! grep -q 'success=True' <<<"${SVC_OUT}"; then
    fail "set_angle did not return success=True"
fi
log "  ok: set_angle returned success"

log "calling /astrotech/mixing_servo/set_home"
SVC_OUT="$(timeout 15 ros2 service call /astrotech/mixing_servo/set_home \
    std_srvs/srv/Trigger \
    '{}' 2>&1)"
echo "${SVC_OUT}"
if ! grep -q 'success=True' <<<"${SVC_OUT}"; then
    fail "set_home did not return success=True"
fi
log "  ok: set_home returned success"

# --- All checks passed ---
log "all checks passed; exiting 0"
exit 0
