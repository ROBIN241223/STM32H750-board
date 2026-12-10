#!/bin/bash
# Run STM32H750 simulation in Renode
# Usage: ./renode/run.sh [script.resc]
set -eu

PROJECT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)"
SCRIPT="${1:-$PROJECT_DIR/renode/simulate.resc}"
RENODE_BIN="${RENODE_BIN:-}"
if [ -z "$RENODE_BIN" ]; then
    RENODE_BIN="$(command -v renode || true)"
fi
if [ -z "$RENODE_BIN" ] && [ -x /tmp/simtools/runtime/renode ]; then
    RENODE_BIN=/tmp/simtools/runtime/renode
fi

if [ -z "$RENODE_BIN" ] || [ ! -x "$RENODE_BIN" ]; then
    echo "Renode executable not found. Install Renode or set RENODE_BIN." >&2
    exit 127
fi

# Give Renode a writable user directory in restricted/container environments.
RENODE_HOME="${RENODE_HOME:-${TMPDIR:-/tmp}/stm32h750-renode-home}"
mkdir -p "$RENODE_HOME"
export HOME="$RENODE_HOME"
export XDG_CONFIG_HOME="$RENODE_HOME/.config"

exec "$RENODE_BIN" --disable-gui --console --plain \
    -e "include @$SCRIPT"
