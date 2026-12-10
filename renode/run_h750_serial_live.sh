#!/usr/bin/env bash
set -eu

PROJECT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)"
cd "$PROJECT_DIR"

JOBS="${JOBS:-4}"
make -j"$JOBS" BUILD_DIR=build-renode \
    C_DEFS='-DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H750xx -DRENODE_SIMULATION'

exec "$PROJECT_DIR/renode/run.sh" "$PROJECT_DIR/renode/simulate_h750_serial_live.resc"
