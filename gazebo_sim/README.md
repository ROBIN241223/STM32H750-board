# STM32H750 quadcopter simulation

This package provides a ROS 2 Jazzy and Gazebo Sim 10 simulation for the STM32H750 project.
It reuses the existing motor command topic without requiring an STM32 board or a serial port.

## Intended environment

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Sim 10 (the scripts call `gz sim --force-version 10`; Harmonic is version 8)
- `ros-jazzy-ros-gz-sim`
- `ros-jazzy-ros-gz-bridge`
- `ros-jazzy-actuator-msgs`
- `ros-jazzy-nav-msgs`

Install the ROS dependencies if they are not already present:

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
  ros-jazzy-actuator-msgs ros-jazzy-nav-msgs ros-jazzy-rosgraph-msgs
```

## Build

Source ROS 2 and build this package from a colcon workspace:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/stm32_h750_ws/src
ln -sfn /home/duc/Documents/STM32H750-board/gazebo_sim \
  ~/stm32_h750_ws/src/stm32_h750_gazebo_sim
cd ~/stm32_h750_ws
colcon build --packages-select stm32_h750_gazebo_sim
source install/setup.bash
```

## Run

With ROS 2 Jazzy installed, run the complete ROS 2 simulation:

```bash
ros2 launch stm32_h750_gazebo_sim quadcopter_sim.launch.py
```

To validate only the Gazebo world without ROS 2, use the project wrapper. It sets the
local model path automatically, and the server runs headless:

```bash
bash /home/duc/Documents/STM32H750-board/gazebo_sim/run_gazebo.sh
```

To watch it, use the GUI wrapper instead. It also checks that the loaded NVIDIA kernel
module matches the userspace version before opening a window:

```bash
bash /home/duc/Documents/STM32H750-board/gazebo_sim/run_gazebo_gui.sh
```

### QGroundControl without the Raspberry Pi

The GUI wrappers (`run_gazebo.sh -g`, `run_gazebo_gui.sh`) start the QGC controller
below automatically once the world is up, and stop it when Gazebo closes; set
`GZ_QGC_AUTO=0` to open only the GUI (e.g. to run `px4_x500.py` by hand). To start it
separately, run the helper after Gazebo is open:

```bash
bash /home/duc/Documents/STM32H750-board/gazebo_sim/run_qgc_sitl.sh          # position from Gazebo (GPS)
bash /home/duc/Documents/STM32H750-board/gazebo_sim/run_qgc_sitl.sh --slam   # position from lidar SLAM
bash /home/duc/Documents/STM32H750-board/gazebo_sim/run_qgc_sitl.sh --stop   # stop a controller left running
```

Only one controller may drive a Gazebo; the script names the PID and terminal of one
that is still running. With `--slam` the estimator gets north/east and the horizontal
velocity from `fc_slam.c` (lidar scan matching + accelerometer, see below) instead of
the Gazebo pose; the Gazebo GUI shows the SLAM map (blue dots), the SLAM track
(magenta) and the true track (white), and the flight log has a `slam` event every
second with the error against the Gazebo pose.

It sends a simulated MAVLink vehicle to QGC's local UDP port 14550. QGC's **Pause** button (DO_REPOSITION
with no position) and the **Hold** flight mode stop the drone where it is (the C navigator
is paused, the avoidance waits); selecting **Mission** carries on with the leg it was on.
Land, RTL and Go here also work from the pause. Upload a mission
using `GLOBAL_RELATIVE_ALT`; supported NAV items are takeoff, waypoint, loiter
turns/time, RTL and land (up to 32 items). Arm and start the mission from QGC. The
same C mission navigator and controller run against Gazebo; no Pi or STM32 is used.

The wrappers set `GZ_IP=127.0.0.1` and a shared `GZ_PARTITION` (`stm32_h750_sim`) so
the local GUI can discover the local server even when multicast discovery is restricted
by the network. The controller and any `gz topic` command must use the same partition:

```bash
export GZ_IP=127.0.0.1 GZ_PARTITION=stm32_h750_sim
```

The equivalent direct command is:

```bash
GZ_SIM_RESOURCE_PATH=/home/duc/Documents/STM32H750-board/gazebo_sim/models \
  gz sim --force-version 10 -r \
  /home/duc/Documents/STM32H750-board/gazebo_sim/worlds/test.world.sdf
```

Do not use `-s` when a window is wanted. `-s` is server-only mode and it **overrides
`-g`**, so `gz sim -s -g` opens no GUI at all; the GUI wrappers omit `-s` and let the
server and GUI client share one process. `--iterations 200` intentionally exits after
200 simulation iterations. The `model://x500` URI is resolved from the local model
directory and does not require Fuel.

The launch starts Gazebo, the ROS-Gazebo bridge, and the motor adapter. It does not start
`stm32_bridge`, because that node requires a real serial device. Note that the launch path
still targets the old `quadcopter` topic names — see "Known issue" at the end of this file.

## drone-rf-tuner link

`controller/px4_x500.py` also plays the FC's RF link (`Core/Inc/fc_rftlm.h`) on a pseudo-terminal,
linked at `$XDG_RUNTIME_DIR/$GZ_PARTITION.pty`; `rf_tuner --watch` on that path shows the drone
live and its rate PID **Send** changes the C rate loop's gains in flight. `GZ_RFTLM=0` turns it off.
`GZ_SYSID=0.1 GZ_LOG_HZ=1000` adds torque doublets for `drone-rf-tuner/tools/gazebo_sysid.py`.

## Obstacle avoidance

Enabled by default (`GZ_AVOID=0` turns it off). The pipeline runs in the C firmware sources
(`fc_planner.c`, `fc_avoid.c`, `fc_mission.c`), called each control step:

1. **Map**: lidar returns (15 m range) mark cells of a 160 x 160 grid at 0.5 m (80 x 80 m). The
   grid rolls with the drone: 10 m from its centre it is re-centred on the drone, keeping
   what was seen (a fixed grid around home hid walls beyond 40 m, and a Go here 47 m north
   flew into one). A cell needs
   two hits to count as occupied, so single noisy returns are ignored. Occupied cells are
   inflated by a 1.5 m safety margin (`GZ_AVOID_INFLATE`).
2. **Route search**: Hybrid A* over position and 16 headings with a 2.5 m turn radius, so
   routes are flyable. It starts from the current direction of motion. If the normal
   margin has no route, or only a much longer one, a 1.0 m margin is tried for narrow gaps.
3. **Elastic band**: the route is pulled tight while keeping its clearance, removing
   detour zig-zags. A route that starts inside the margin may only move away from obstacles.
4. **Repulsion field**: setpoints closer than 2.5 m to an obstacle get a push
   `K (1/d - 1/R) / d^2` (at most 1.2 m), like two like poles of a magnet repelling. The push
   is scaled by the slope of the distance field, so it fades out on the centre line of a
   passage instead of flipping side to side. It goes through a critically damped
   second-order filter whose rate is added to the velocity setpoint.
5. **MPC fallback** (`fc_mpc.c`): when Hybrid A* has no route at either margin, a sampling
   MPC (cross-entropy method, 96 samples x 5 iterations) optimises the horizontal
   acceleration over a 6 s horizon on a double-integrator model (|a| <= 1.5 m/s^2,
   |v| <= 1.0 m/s). It uses the continuous distance field instead of inflated cells, with a
   hard clearance of 0.85 m to mapped cell centres (frame 0.35 + half cell 0.25 + 0.25 m),
   and a grid cost-to-go to the goal. It is re-solved every second (receding horizon). The
   grid search is tried again on every re-solve. Within 2 m of the goal the vehicle flies
   straight in. If the MPC has no safe trajectory that gets closer, RRT* is tried next.
   The console `avoid` command shows which planner is active.
6. **RRT* fallback** (`fc_rrt.c`): whole routes on the continuous distance field, four
   seeds per call that keep out of corridors already found, so different ways round are
   returned; the shortest is flown (margin 1.5 m, then 1.0 m). Within 2 m of the goal the
   vehicle flies straight in, as with the MPC.
   Fallback order: **Hybrid A\* > MPC (dynamics) > RRT\* > explore > another flight level >
   ask QGC**.
7. **When nothing reaches the goal**, in order:
   - **Longer way round**: if Hybrid A* runs out of its search budget on a long detour, the
     grid distance-to-goal over the whole map is walked downhill instead, then pulled tight
     by the elastic band. For example, a 116 m route round a 60 m U-shaped wall.
   - **Explore**: if no route exists on the map at all, the drone flies to the reachable
     point closest to the goal and stops there for 0.5 s. On the way the lidar sees more,
     and clears stale cells it can see through. Then it re-plans.
   - **Another flight level** (dead end): when no reachable point is at least 1 m closer,
     the drone climbs or descends in place to the next level relative to the first dead
     end: +3, -3, +6, -6, +9, +12 ... m, within 2-30 m. The lidar scans one horizontal
     plane, so the firmware rebuilds the map for each level: it is cleared on entering a
     1.5 m band round the level, and cells seen on the way in are held. Reaching the level,
     if lidar rays pass through 4 or more held cells, an obstacle seen in the band ends
     between it and the level (a wall top just below, a beam just above): too little
     height, the next level is tried at once. Otherwise the route is planned at the new
     level to a point above the mission point, then the drone goes straight down/up onto
     it. So it flies over a dead end, or under hanging obstacles when there is more than
     1.5 m of height under them.
   - Only when no level has a way does it hold and ask QGC.
   - Nothing above or below the drone is sensed: the climb/descent in place assumes open
     sky above and ground below, and obstacles never seen in the band (beyond lidar range
     during the climb) get no vertical margin.
8. **Lidar SLAM** (`--slam` / `GZ_SLAM=1`, `fc_slam.c`): localisation without GPS,
   Hector-style. Each 360-beam scan is matched to the log-odds map (0.4 m then 0.2 m
   grid, 80 x 80 m, 200 KB) by Gauss-Newton for north, east and heading, with priors on
   the prediction and on the magnetometer heading. Between scans the accelerometer,
   rotated to north/east, predicts the motion; along a street whose walls are all
   parallel to the motion that prediction carries the estimate. The map takes a scan
   only after 0.3 m / 0.1 rad of motion and with 80+ points, so a wrong pose does not
   overwrite it. Scanning starts on the pad. Gazebo (cylinder3): error ~0.3 m, up to
   1.1 m over open ground with few returns. Without a match for 2 s the position is
   not valid and the velocity decays to zero.
   The SLAM map does not roll: beyond 40 m from the takeoff point there is no position.
9. **Collision prevention** (last layer, every flight mode, `FC_Avoid_Constrain`): the
   horizontal velocity the position controller is about to command is limited along its
   direction so the drone can always stop 0.85 m from the mapped obstacles
   (`v*0.4 s + v^2/(2*1.2 m/s^2)` <= free length, found by sphere tracing the distance
   field). It does not rely on the planners being right: a far setpoint behind a wall (as
   after a disturbance) no longer makes the drone rush into it. Below 0.8 m, where the
   lidar does not scan, it only creeps (0.5 m/s). The horizontal speed limit of the
   position controller is the mission speed + 1 m/s (was 12 m/s), and a TAKEOFF item
   climbs straight up to its altitude before moving sideways (it used to move sideways
   from the ground).
10. **Tight-passage speed limit**: below 1.5 m clearance, here or 1.5 s ahead along the
   velocity, the route speed is capped at 1.0 m/s until clearance is back above 1.75 m.
11. **Smooth motion**: detour corners are rounded with a Bezier curve and taken at speed,
   and a jerk-limited tracker (|a| <= acc + 1 m/s^2, jerk <= 8 m/s^3) follows the reference,
   so a re-plan no longer makes the velocity setpoint jump.

The route being flown (green line), the repulsion push (red arrow) and the mapped obstacle
cells (orange) are drawn in the Gazebo GUI (`GZ_VIZ=0` hides them). Every re-plan is
uploaded to QGC as the new mission. When no route exists the drone holds position and
QGC is asked to choose: 1 retry, 2 land here, 3 back to the start of the leg, 4 return
home and land.

### MAVLink Console commands

Typed in QGC > Analyze Tools > MAVLink Console; several commands can be joined with `;`.

| Command | Action |
|---------|--------|
| `help`, `version`, `status` | Info |
| `arm`, `disarm`, `takeoff [ALT]`, `land`, `rtl` | Vehicle |
| `mode mission` / `mode hold` | Flight mode |
| `mission load NAME` | Load `gazebo_sim/missions/NAME.plan` and send it to QGC |
| `goto N E [ALT]` | Fly to a local point (m from home) with avoidance |
| `show attitude\|position\|sensors\|motors\|mission\|obstacles` | Read-outs |
| `param show [NAME]`, `param set NAME VALUE` | Parameters |
| `avoid` | Avoidance status: re-plans, occupied cells, nearest obstacle, push |

Bundled plans: `straight`, `square_circle`, `cylinder`, `cylinder2` (the last two fly to
the cylinders placed in the world).

### Measured results (Gazebo, 11/12/2026)

| Flights | Result |
|---------|--------|
| 4 headless, jerk-limited smoother | all reached the goal and landed, 0 blocked, 0 guard events; closest building 1.40 to 2.10 m |
| jerk peak, old vs smoothed | 69 to 104 m/s^3 down to 17 m/s^3 (p99 rose from about 7.5 to about 12.5) |
| `cylinder2` | reached the target (0.01 m), 186 m path, 14 re-plans: the map starts empty, so the first route goes east until the lidar sees the buildings |
| `straight` (GUI) | reached the goal and landed, 7 re-plans, closest building 1.51 m, jerk peak 16.3 m/s^3 |
| `cylinder` (GUI, MPC fallback) | 3 runs reached the target (0.01 m) through the 3 m gap and landed, 0 blocked; 9 to 12 MPC solves; closest wall 1.03 / 0.85 m (true geometry); peak speed in the gap 1.94 m/s, 1.52 m/s with look-ahead braking (setpoint stays at 1.0 m/s, the excess is controller overshoot at the entrance) |
| all three (GUI, final: second-order repulsion, braking fix) | all landed, 0 blocked; `cylinder` 0.07 m from the target, walls 1.25 / 1.21 m, gap speed 1.17 m/s; `straight` 1.51 m, `square_circle` 1.77 m; jerk peaks 15.6-17.4 m/s^3, RMS 3.1-3.3 (about the same as before the smoother: the rest is controller feedback, not the route) |
| `straight`, `square_circle` (GUI, with the speed limit) | both landed, MPC not used, closest building 1.41 / 1.67 m |
| `cylinder` (GUI, before the MPC) | blocked in the gap: the lidar sees the gap between the buildings as about 2 m of free space, less than twice the 1.0 m minimum margin, so the drone held and asked QGC; RTL landed it safely |

These are simulation results only. Nothing here has been flown on the real board.

## 3D world and drone model

The default world is `worlds/test.world.sdf`. It contains:

- A ground plane and a green landing pad at the origin.
- A tower obstacle at `(3, 0)`.
- Two wall obstacles at `(-3, 0)` and `(0, 4)`.
- An x500 quadrotor spawned at `(0, 0, 1)` from `models/x500/model.sdf` + `models/x500_base/model.sdf`.

The world is a 3D Gazebo environment. It is not a 2D occupancy map for navigation or SLAM.

## Direct Gazebo motor test

When running the standalone world with `run_gazebo.sh`, publish directly to the Gazebo actuator topic.
The CLI option order below is intentional, and `-d 10` keeps the publisher alive long enough for
transport discovery and delivery:

```bash
GZ_IP=127.0.0.1 GZ_PARTITION=stm32_h750_sim \
  gz topic -p 'velocity: [600, 600, 600, 600]' \
  -t /x500/command/motor_speed \
  -m gz.msgs.Actuators -d 10
```

Use `[800, 800, 800, 800]` for a short lift test and `[0, 0, 0, 0]` to stop. The model has no
attitude controller, so unequal forces and uncontrolled drift are expected.

Confirm the live topic list with `gz topic -l` before publishing; the topic name is derived
from the spawned model name, not from the world name (`quadcopter_world`).

## Motor command interface

The adapter subscribes to the existing project topic:

```text
/stm32/cmd/motor  std_msgs/msg/Float32MultiArray
[m1, m2, m3, m4, armed]
```

Each motor value is clamped to `0..255` and mapped to `0..800 rad/s`. The adapter publishes
zero rotor speed when `armed` is false or when no command is received for 250 ms.

Example command:

```bash
ros2 topic pub --once /stm32/cmd/motor std_msgs/msg/Float32MultiArray \
  "{data: [190.0, 190.0, 190.0, 190.0, 1.0]}"
```

Stop the rotors explicitly:

```bash
ros2 topic pub --once /stm32/cmd/motor std_msgs/msg/Float32MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0, 0.0]}"
```

## Simulated topics

- `/x500/imu` as `sensor_msgs/msg/Imu` (from `imu_plugin/`, ~1 kHz, body frame)
- `/x500/mag` as `sensor_msgs/msg/MagneticField`
- `/x500/command/motor_speed` as `actuator_msgs/msg/Actuators`
- `/world/quadcopter_world/pose/info` as ground-truth pose

The ground-truth pose is fed to the C estimator through `FC_Estimator_FeedPosition`, but
**only** to answer one question: *is the vehicle moving right now?* That is what the
quiescence test uses the horizontal speed for, and it is the same job PX4's land detector
does. Attitude itself is never taken from the pose — roll and pitch are gyro-propagated and
heading comes from the magnetometer. A real vehicle would answer that question from GPS
instead, which is why the position loop still needs `GPS_FUSE` and a real EKF before it
can fly off the bench.

Inspect them with:

```bash
ros2 topic echo /sim/imu
ros2 topic echo /x500/command/motor_speed
```

## Known issue: the ROS 2 launch path still targets the old model

`ros2 launch stm32_h750_gazebo_sim quadcopter_sim.launch.py` starts the motor adapter and the
ROS-Gazebo bridge, but both still use the pre-x500 names:

- `gazebo_sim/motor_adapter.py` publishes `/quadcopter/command/motor_speed`
- `config/ros_gz_bridge.yaml` bridges `/quadcopter/command/motor_speed`, `/quadcopter/imu`,
  `/quadcopter/odometry`

The world spawns `model://x500`, so those topics have no subscriber and the adapter cannot
drive the model. The verified path today is `run_gazebo.sh` / `run_gazebo_gui.sh` plus
`controller/px4_x500.py`, which uses the `/x500/*` topics. Fixing the launch path means
renaming those four topic strings; see PROJECT_LOG.md.

## Scope and limitations

This is a plant simulation, not an instruction-level STM32 simulation. It uses generic mass,
geometry and motor constants because the project does not yet provide verified quadcopter
mechanical parameters.

It is, however, firmware-in-the-loop for the control law: `controller/px4_x500.py` builds the
same `Core/Src/fc_*.c` sources into a shared library and calls them through `ctypes`, so the
estimator, attitude/rate controllers, mixer, land detector, guard, mission navigator, planner
and avoidance under
test are the firmware sources, not a Python re-implementation. The Python side only supplies
sensors, ground-truth pose for logging, and the failsafe actions the firmware cannot perform
itself (teleport back to the pad).

Instruction-level simulation of the MCU (Renode) is a separate, later phase.
