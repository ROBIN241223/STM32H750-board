# Session continuation: Gazebo SITL + QGroundControl

Updated: 2026-12-09 (Asia/Ho_Chi_Minh)

## User objective and constraints

- Run the project's C flight controller against Gazebo and use MAVLink/QGroundControl to upload and start an autonomous circular drone mission.
- User wants the mission/control path to use MAVLink; do not solve the task by changing PX4 firmware. PX4 source at `/home/duc/Documents/PX4-Autopilot` is a reference for protocol behavior.
- This is currently workstation SITL; Raspberry Pi 4 is not available yet. Gazebo sensor values are simulated and must not be described as physical sensors.

## Project changes already present (uncommitted)

- C mission API/integration: `Core/Inc/flight_controller.h`, `Core/Inc/ros2_comm.h`, `Core/Src/flight_controller.c`, `Core/Src/ros2_comm.c`.
- Pi/ROS bridge updates: `ros2_bridge/stm32_bridge/bridge_node.py`, launch, setup, package metadata, README.
- Gazebo controller/analysis updates: `gazebo_sim/controller/px4_x500.py`, `tools/analyze_flight.py`, and `gazebo_sim/README.md`.
- Added QGC UDP/MAVLink adapter `gazebo_sim/controller/qgc_mavlink.py` and launcher `gazebo_sim/run_qgc_sitl.sh`.
- The adapter receives QGC mission upload, converts mission items to the project's C navigator, publishes simulated telemetry/health, and exposes ten simulated parameters. It handles QGC's `DO_SET_MODE` mission metadata by skipping that item. It now accepts `MAV_FRAME_GLOBAL` and converts its synthetic 500 m AMSL altitude to local relative altitude.
- A PX4-compatible heartbeat/mode patch was just added to `qgc_mavlink.py` (details below). It has **not yet been activated or verified in the running process**.
- Earlier in the task, `make -j4` built the STM32 firmware successfully after the C mission changes. `py_compile` and `git diff --check` passed before the latest MAVLink mode patch; do not treat that as validation of the latest patch.
- At log creation, `PROJECT_LOG.md` is modified and `PROJECT_ACCOMPLISHMENTS.xlsx` plus `.~lock.PROJECT_ACCOMPLISHMENTS.xlsx#` are untracked. These were not changed as part of this QGC work; preserve them.

## Verified state at handoff

- Gazebo GUI had been running in exec session `89147`, but the latest session snapshot showed it exited. Check/restart Gazebo before flight.
- Controller is running in exec session `34300`, launched with `bash gazebo_sim/run_qgc_sitl.sh`. It was started **before** the latest PX4-compatible heartbeat patch, so it still advertises `MAV_AUTOPILOT_GENERIC`.
- QGC window is open (`QGroundControl`, X11 window id `18874408`, client position approximately x=2900,y=94, size 960x1043). The current user-visible popup says **“Guided mode not supported by Vehicle.”**
- QGC successfully uploaded a mission twice; controller logs showed `QGC uploaded mission (3 items)` and `QGC mission loaded in C navigator: 3/3 items`.
- Clicking QGC **Start Mission** is currently rejected locally by QGC's generic firmware plugin; controller logs did not show a mode/arm/start packet after that click. Vehicle stayed disarmed and did not fly.
- Earlier QGC plan screenshot showed an empty/basic plan with camera settings, Takeoff, RTL. A circular mission file was then prepared at `/tmp/gz_circle.plan` with Takeoff to 3 m, `MAV_CMD_NAV_LOITER_TURNS` (2 laps, 3 m radius) and RTL. The later 3-item upload is believed to be this circle plan, but confirm by inspecting the Plan view or re-uploading it.
- The QGC popup is a local firmware-plugin capability issue, not the sensor readiness or parameter-download issue. Earlier parameter blocker was resolved by proactively sending ten parameters on GCS heartbeat; QGC showed `Ready · PreFlight` afterward.

## Latest unverified code patch

`gazebo_sim/controller/qgc_mavlink.py` now:

- Defines PX4 custom modes: manual `0x00010000`, AUTO.MISSION `0x04040000`.
- Advertises `MAV_AUTOPILOT_PX4`, custom-mode-enabled heartbeat, and current custom mode.
- Handles MAVLink `SET_MODE`; selecting AUTO.MISSION sets `start_requested`.
- Handles `MAV_CMD_DO_SET_MODE` for AUTO main mode + mission submode similarly.
- Existing controller logic only consumes `start_requested` once armed, loads the mission to C navigator, then begins its mission loop.

Rationale: QGC's generic `FirmwarePlugin` does not implement `startMission`/Guided support and shows the exact popup. PX4 plugin supports mission start by setting AUTO.MISSION and arming. Reference inspected: QGC `PX4FirmwarePlugin::startMission` and PX4 custom mode constants; PX4 source local file `src/modules/commander/px4_custom_mode.h` gives AUTO=4 and AUTO_MISSION=4.

## Next steps

1. Inspect latest `qgc_mavlink.py` diff and verify syntax (the latest PX4 mode patch was not tested).
2. Stop controller session `34300` with Ctrl-C and restart using `bash gazebo_sim/run_qgc_sitl.sh` with required escalation for UDP/Gazebo access.
3. QGC created its vehicle object while the heartbeat was `MAV_AUTOPILOT_GENERIC`; it may need to disconnect/reconnect or restart QGC so it instantiates the PX4 firmware plugin. Preserve user QGC state if possible. Do not silently claim QGC will reclassify an existing vehicle.
4. Confirm QGC says Ready and its active vehicle is newly identified as PX4. Re-open `/tmp/gz_circle.plan` if mission is not retained; verify it contains Takeoff, Loiter Turns (2 turns, 3 m), RTL. Upload and require controller log `loaded in C navigator: 3/3 items`.
5. Press Start Mission in QGC. Confirm controller logs PX4 AUTO.MISSION selection, armed state, and `QGC MAVLink mission started in C navigator`; verify Gazebo pose/altitude changes before claiming flight. If QGC still shows Guided unsupported, inspect its autopilot type and heartbeat plugin selection before further changes.
6. Keep monitoring and be ready to disarm/stop motors if trajectory or attitude is unstable. No physical hardware is connected.

## Useful commands and files

- Start local adapter: `bash gazebo_sim/run_qgc_sitl.sh`
- Main adapter: `gazebo_sim/controller/qgc_mavlink.py`
- Gazebo controller: `gazebo_sim/controller/px4_x500.py`
- Circle plan (temporary; recreate if `/tmp` is cleared): `/tmp/gz_circle.plan`
- Check working tree: `git status --short`

## Known non-blocking runtime warnings

Gazebo emits SDF `gz_frame_id` warnings and a missing `MotorFailurePlugin` library warning; EGL/NVIDIA initialization warnings appeared in the GUI session. Gazebo still launched. Reassess only if they prevent pose/sensor updates.
