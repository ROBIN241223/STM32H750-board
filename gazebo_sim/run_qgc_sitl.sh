#!/usr/bin/env bash
# Run the firmware C mission controller as a local MAVLink vehicle for QGC.
# Start Gazebo first with run_gazebo_gui.sh.
set -eu

PROJECT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
export GZ_IP="${GZ_IP:-127.0.0.1}"
export GZ_PARTITION="${GZ_PARTITION:-stm32_h750_sim}"
export GZ_QGC=1
export GZ_QGC_UDP_PORT="${GZ_QGC_UDP_PORT:-14550}"

# Development-container fallback. On another host, install pymavlink normally.
if [ -d /tmp/pymavlink-runtime ]; then
  export PYTHONPATH="/tmp/pymavlink-runtime${PYTHONPATH:+:$PYTHONPATH}"
fi

# system Python: gz-transport bindings live in /usr/lib/python3, not in .venv
exec /usr/bin/python3 -u "${PROJECT_DIR}/controller/px4_x500.py" 3 180 0.3 0.3 qgc
