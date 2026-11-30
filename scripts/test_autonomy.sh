#!/bin/bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/src/autonomous_navigation:$ROOT/src/astronaut_autonomy${PYTHONPATH:+:$PYTHONPATH}"

python3 -m coverage erase
PURE_MODULES="autonomous_navigation.drive_command,autonomous_navigation.planner_core,autonomous_navigation.costmap_core,autonomous_navigation.state_machine_core,autonomous_navigation.target_contract"
python3 -m coverage run --branch --source="$PURE_MODULES" \
  -m pytest -q -p no:cacheprovider \
  --ignore=src/astronaut_autonomy/test/test_human_gesture_purple_filter.py \
  src/autonomous_navigation/test src/astronaut_autonomy/test
python3 -m coverage report --show-missing --fail-under=100
mkdir -p build
python3 -m coverage xml -o build/autonomy-coverage.xml
