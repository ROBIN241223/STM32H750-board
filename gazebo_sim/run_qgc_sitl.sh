#!/usr/bin/env bash
# Run the firmware C mission controller as a local MAVLink vehicle for QGC.
# Start Gazebo first with run_gazebo_gui.sh.
#
#   bash gazebo_sim/run_qgc_sitl.sh           # position from Gazebo (like GPS)
#   bash gazebo_sim/run_qgc_sitl.sh --slam    # position from lidar SLAM (no GPS)
#   bash gazebo_sim/run_qgc_sitl.sh --stop    # stop a controller still running
set -eu

SLAM=0
for arg in "$@"; do
  case "$arg" in
    --slam) SLAM=1 ;;
    --stop)
      pids="$(pgrep -f 'gazebo_sim/controller/px4_x500.py' || true)"
      if [ -z "$pids" ]; then echo "no controller running"; exit 0; fi
      echo "stopping controller(s): $pids"
      kill $pids
      exit 0 ;;
    *) echo "unknown option: $arg (use --slam or --stop)" >&2; exit 2 ;;
  esac
done

PROJECT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
export GZ_IP="${GZ_IP:-127.0.0.1}"
export GZ_PARTITION="${GZ_PARTITION:-stm32_h750_sim}"
export GZ_QGC=1
export GZ_QGC_UDP_PORT="${GZ_QGC_UDP_PORT:-14550}"

# Development-container fallback. On another host, install pymavlink normally.
if [ -d /tmp/pymavlink-runtime ]; then
  export PYTHONPATH="/tmp/pymavlink-runtime${PYTHONPATH:+:$PYTHONPATH}"
fi

export GZ_SLAM="${GZ_SLAM:-$SLAM}"

# only one controller per Gazebo: say which one is in the way
old="$(pgrep -f 'gazebo_sim/controller/px4_x500.py' || true)"
for pid in $old; do
  if tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | grep -qx "GZ_PARTITION=${GZ_PARTITION}"; then
    echo "a controller is already running on this Gazebo: PID $pid (terminal $(ps -o tty= -p "$pid"))" >&2
    echo "stop it with Ctrl+C in that terminal, or: bash $0 --stop" >&2
    exit 1
  fi
done

if [ "$GZ_SLAM" = "1" ]; then
  echo "SLAM: north/east from lidar scan matching (Gazebo pose only for comparison)"
fi

# system Python: gz-transport bindings live in /usr/lib/python3, not in .venv
exec /usr/bin/python3 -u "${PROJECT_DIR}/controller/px4_x500.py" 3 180 0.3 0.3 qgc
