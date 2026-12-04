#!/usr/bin/env bash
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.."
exec bash scripts/code_coverage.sh "$@"
