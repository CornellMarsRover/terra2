#!/usr/bin/env bash
set -e

cd "$(dirname "${BASH_SOURCE[0]}")/.."
lcov --directory build --base-directory . --capture "$@" \
    --include '*/src/cmr_*/*' --exclude '*/cmr_msgs/*' --exclude '*/test/*' \
    --exclude '*/external/*' --ignore-errors unused -o build/cov.info
genhtml build/cov.info -o build/cov-output
