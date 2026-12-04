#!/usr/bin/env bash
set -e

cd "$(dirname "${BASH_SOURCE[0]}")/.."
lcov --directory build --base-directory . --capture "$@" -o build/cov.info
lcov --remove build/cov.info '/opt/*' '/usr/*' '*/cmr_msgs/*' '*/test/*' \
    '*/external/*' --ignore-errors unused -o build/cov.info
genhtml build/cov.info -o build/cov-output
