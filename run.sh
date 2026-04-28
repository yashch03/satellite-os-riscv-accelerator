#!/bin/bash
# run.sh — Interface: ./run.sh scenario_X.json > output_X.log
# (exact interface required by problem spec section 6.1)
set -e

if [ -z "$1" ]; then
    echo "Usage: ./run.sh <scenario.json> [> output.log]"
    echo "Example: ./run.sh Part1_Software/scenarios/conic_scenario_dataset.json"
    exit 1
fi

SCENARIO="$1"
BIN="Part1_Software/bin/sat_os"

# Auto-build if binary missing
if [ ! -f "$BIN" ]; then
    echo "[RUN] Binary not found — building first..." >&2
    sh build.sh >&2
fi

exec "$BIN" "$SCENARIO"
