#!/usr/bin/env bash
set -e

cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [[ "${1:-}" == --coverage ]]; then
    bash scripts/build.sh --packages-up-to cmr_fabric --cmake-args \
        -DCMAKE_BUILD_TYPE=Debug -DCMR_ENABLE_COVERAGE=ON
fi
bash scripts/test_wd.sh
if [[ "${1:-}" == --coverage ]]; then
    bash scripts/code_coverage.sh
fi
