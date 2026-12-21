#!/usr/bin/env bash
set -eu

PROJECT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
MODEL_PATH="${PROJECT_DIR}/models"
# GZ_WORLD=obstacle_course -> worlds/obstacle_course.world.sdf (camera + lidar drone)
WORLD_PATH="${PROJECT_DIR}/worlds/${GZ_WORLD:-test}.world.sdf"

if [ -n "${GZ_SIM_RESOURCE_PATH:-}" ]; then
  export GZ_SIM_RESOURCE_PATH="${MODEL_PATH}:${GZ_SIM_RESOURCE_PATH}"
else
  export GZ_SIM_RESOURCE_PATH="${MODEL_PATH}"
fi

# Custom system plugins (e.g. IMU gyro publisher) built from ./imu_plugin.
if [ -n "${GZ_SIM_SYSTEM_PLUGIN_PATH:-}" ]; then
  export GZ_SIM_SYSTEM_PLUGIN_PATH="${PROJECT_DIR}/imu_plugin:${GZ_SIM_SYSTEM_PLUGIN_PATH}"
else
  export GZ_SIM_SYSTEM_PLUGIN_PATH="${PROJECT_DIR}/imu_plugin"
fi

# Keep local server and GUI discovery on the loopback interface.
export GZ_IP="${GZ_IP:-127.0.0.1}"
export GZ_PARTITION="${GZ_PARTITION:-stm32_h750_sim}"

# `gz sim -s` is headless and the CLI states it "overrides -g, if it is also
# present", so passing both never opens a window. Only ask for the headless
# server when the caller did not request a GUI; otherwise the server and the
# GUI client run in one process (verified: gz-sim-gui-client renders).
GUI=0
for arg in "$@"; do
  case "${arg}" in
    -g|--gui) GUI=1 ;;
  esac
done

if [ "${GUI}" -eq 1 ]; then
  # GZ_QGC_AUTO=0: GUI only, e.g. when driving px4_x500.py by hand (one controller per Gazebo)
  if [ "${GZ_QGC_AUTO:-1}" != "1" ]; then
    exec gz sim --force-version 10 -r "${WORLD_PATH}"
  fi
  gz sim --force-version 10 -r "${WORLD_PATH}" &
  GZ_PID=$!
  QGC_PID=
  trap 'kill ${QGC_PID} ${GZ_PID} 2>/dev/null || true' EXIT
  # the controller subscribes to the world's pose topic, so start it once the server publishes it
  until gz topic -l 2>/dev/null | grep -qx '/world/quadcopter_world/pose/info'; do
    kill -0 "${GZ_PID}" 2>/dev/null || exit 1
    sleep 1
  done
  bash "${PROJECT_DIR}/run_qgc_sitl.sh" &
  QGC_PID=$!
  wait "${GZ_PID}"
  exit $?
fi

exec gz sim --force-version 10 -s -r "${WORLD_PATH}" "$@"
