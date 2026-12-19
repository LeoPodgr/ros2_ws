#!/usr/bin/env bash

set -e

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

mkdir -p "$ROOT_DIR/sitl"
cd "$ROOT_DIR/sitl"

exec "$ROOT_DIR/3rdparty/ardupilot/Tools/autotest/sim_vehicle.py" \
    -v Rover \
    --model JSON \
    --aircraft wildthumper \
    --add-param-file="$ROOT_DIR/wildthumper.parm" \
    --out=127.0.0.1:14550 \
    --out=127.0.0.1:14551 \
    --map \
    --console \
    --no-rebuild