#!/usr/bin/env bash
set -e

cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash

if (( $# == 0 )); then
    mapfile -t files < <(git diff --name-only --diff-filter=ACMR HEAD~1 -- src)
else
    files=("$@")
fi

for file in "${files[@]}"; do
    case "$file" in
        src/*/external/*) continue ;;
        src/*/*.cpp|src/*/*.hpp|src/*/*.inl) ;;
        *) continue ;;
    esac
    [[ -f "$file" ]] || continue
    package=${file#src/}
    package=${package%%/*}
    clang-format --dry-run --Werror "$file"
    clang-tidy -p "build/$package" --config-file=.clang-tidy "$file"
done
