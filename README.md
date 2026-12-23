# STM32H750 Flight Controller

Firmware điều khiển bay cho quadcopter trên STM32H750 (FreeRTOS), kiến trúc theo kiểu PX4. Có cầu ROS 2 cho
Raspberry Pi 5, telemetry và chỉnh PID qua nRF24, và mô phỏng Gazebo chạy chính mã C của firmware.

- Làm từ đầu, cả phần cứng lẫn firmware: [docs/GUIDE.md](docs/GUIDE.md)
- Lịch sử quyết định, lỗi và kết quả đo: [PROJECT_LOG.md](PROJECT_LOG.md)

## Trạng thái

> **Chưa bay trên board thật.** Tháo cánh quạt khi thử trên bàn.

| Phần | Trạng thái |
|---|---|
| Điều khiển, mission, né vật cản | 300 chuyến tự động trong Gazebo, 295 chuyến hạ cánh được (đợt bay xong ngày 22/12/2026) |
| Test trên PC | pass |
| 2 × ICM-42688 | đã nối vào `FC_Task` qua SPI, chưa kiểm chứng với IMU thật |
| Bay theo GPS, mission trên board | đã có mã, `GPS_FUSE` mặc định là 0 nên chưa bật |
| Né vật cản, SLAM | chỉ chạy trong mô phỏng, `FC_Task` chưa gọi |
| La bàn BMM150, barometer | mới nhận diện được chip, chưa có driver đọc dữ liệu |
| Bootloader | build được, đã chạy thử trong Renode |
| OTA, FDCAN, thẻ SD | có mã nhưng chưa dùng được, xem [Giới hạn đã biết](#giới-hạn-đã-biết) |

## Kiến trúc

```
 ICM-42688 ×2 ──SPI1/SPI2──►┌───────────────────┐──TIM2 PWM 200 Hz──► 4 ESC
 GPS ───────────UART7──────►│ STM32H750 480 MHz │◄──USART2 (JSON)───► Raspberry Pi 5, ROS 2 Jazzy ◄─► QGC
 Điện áp pin ───ADC3───────►│ FreeRTOS          │◄──SPI4──► nRF24 ~~~ nRF24 + ESP32 ──USB──► PC (rf_tuner)
                            └───────────────────┘──USART1──► log debug
```

Một vòng của `FC_Task` (500 Hz):

```
IMU ─► GPS, la bàn ─► estimator ─► mission ─► guard ─► vị trí ─► land detector
    ─► góc ─► tốc độ góc (PID) ─► bù tải ─► mixer ─► motor
```

| Task | Chu kỳ | Việc |
|---|---|---|
| `flight` | 2 ms | toàn bộ vòng điều khiển; tự ghi PWM khi đang giữ quyền motor |
| `motor` | 10 ms | arm/disarm, chạy motor bằng tay, giám sát mất lệnh |
| `ros2Comm` | 5 ms | nhận lệnh JSON từ Pi |
| `sensor` | 20 ms | đọc điện áp pin, gửi về Pi |
| `rflink` | 20 ms | telemetry và chỉnh PID qua nRF24 |
| `heartbeat` | 1 s | báo trạng thái; gõ phím bất kỳ trên USART1 để in báo cáo `HEALTH` |
| `fdcan`, `sdlog` | – | CAN, ghi thẻ SD |

### Bộ nhớ

| Vùng | Địa chỉ | Dùng cho |
|---|---|---|
| Flash trong | `0x08000000` | bootloader (tối đa 16 KB) |
| W25Q64 qua QSPI | `0x90000000` | app, chạy thẳng từ QSPI (tối đa 1008 KB) |
| ITCM 64 KB | `0x00000000` | mã của vòng 500 Hz, `Reset_Handler` chép vào lúc khởi động (đang dùng 55/64 KB) |
| AXI RAM 512 KB | `0x24000000` | dữ liệu, heap FreeRTOS 128 KB |

Bố cục W25Q64 (8 MB): app A `0x000000`, cấu hình OTA `0x0FC000`, app B `0x100000`, metadata `0x1FC000`.

### An toàn

- **Mất liên kết:** ở dưới đất, motor dừng sau 100 ms. Đang bay thì giữ lệnh cuối 1 s, rồi giữ vị trí, hoặc
  cân bằng nếu không có vị trí.
- **Mất vị trí khi đang bay theo vị trí:** GPS quá 1 s không có fix mới thì vị trí hết hạn, drone cân bằng và hạ chậm.
- **Chip treo:** watchdog reset nếu `FC_Task` dừng 250 ms. Fault, `Error_Handler` và `configASSERT` đều tắt PWM.
- **Nghiêng quá ngưỡng:** `fc_guard` chuyển sang STAB hoặc RECOVER.

## Phần cứng

Board đang dùng để thử là WeAct MiniSTM32H750 (STM32H750VBT6, thạch anh 25 MHz, W25Q64).

| Thiết bị | Kết nối | Chân |
|---|---|---|
| Motor M1–M4 | TIM2 CH1–CH4, 200 Hz, 1000–2000 µs | PA0, PA1, PA2, PB11 |
| IMU 0 | SPI1, 16 MHz | SCK PA5, MISO PB4, MOSI PD7, CS PA15 |
| IMU 1 | SPI2, 16 MHz | SCK PB10, MISO PB14, MOSI PB15, CS PB12 |
| nRF24L01 | SPI4, 7,5 MHz | SCK PE12, MISO PE13, MOSI PE14, CSN PE11, CE PD4 (IRQ PD14 không dùng) |
| GPS | UART7, 115200 | RX PE7, TX PE8 |
| BMM150 | I2C1 | SCL PB8, SDA PB9 |
| Điện áp pin | ADC3, cầu chia 11:1 | PC2_C |
| Log debug | USART1, 115200, không RTS/CTS | TX PA9, RX PA10 |
| Raspberry Pi | USART2, 115200 | TX PD5 → GPIO15, RX PA3 ← GPIO14, nối chung GND |
| Thẻ SD | SDMMC1 4 bit | D0–D3 PC8–PC11, CK PC12, CMD PD2 |
| CAN | FDCAN2, 1,333 Mbit/s | TX PB13, RX PB5 |
| Nạp, debug | SWD | PA13, PA14 |

UART4 (PD0/PD1) và USART3 (PD8/PD9) đã khởi tạo nhưng chưa dùng. Lắp IMU phẳng, trục X hướng mũi.

Vị trí và chiều quay motor, nhìn từ trên xuống:

```
        mũi
   M3 (CW)   M1 (CCW)
        \   /
        /   \
   M2 (CCW)  M4 (CW)
```

## Build

Cần `gcc-arm-none-eabi` và `make`.

```bash
make -j$(nproc)                 # app        -> build/STM32H750.{elf,bin,hex}
make -f Bootloader/Makefile     # bootloader -> build_boot/STM32H750_BOOT.{elf,bin,hex}
```

Sau khi Generate lại từ CubeMX, luôn chạy `git diff`: vài chỗ sửa tay nằm ngoài `USER CODE`
([danh sách](docs/GUIDE.md#6-cấu-hình-cubemx)).

## Test trên PC

Các file `fc_*.c` không gọi HAL hay FreeRTOS nên biên dịch được bằng `gcc` thường:

```bash
W="-std=c11 -Wall -Wextra -g -fsanitize=address,undefined -ICore/Inc"

# điều khiển, mission, né vật cản, driver IMU
gcc $W tests/test_fc_math.c Core/Src/fc_*.c Core/Src/imu_icm42688.c Core/Src/imu_port_spi.c -lm -o /tmp/t1 && /tmp/t1
# bù tải (fc_adapt) và MPC vận tốc (fc_vmpc)
gcc $W tests/test_fc_adapt.c Core/Src/fc_*.c -lm -o /tmp/t2 && /tmp/t2
# GPS, la bàn
gcc $W -Itests/stubs tests/test_fc_nav.c Core/Src/fc_gps.c Core/Src/fc_compass.c Core/Src/gps_parser.c \
  Core/Src/gps_port_null.c Core/Src/gps_port_uart.c -lm -o /tmp/t3 && /tmp/t3
# giao thức RF, quét thiết bị, driver nRF24, cầu ESP32
gcc $W tests/test_fc_rftlm.c Core/Src/fc_rftlm.c Core/Src/fc_devscan.c -lm -o /tmp/t4 && /tmp/t4
gcc $W tests/test_fc_devscan.c Core/Src/fc_devscan.c -o /tmp/t5 && /tmp/t5
gcc $W tests/test_nrf24.c Core/Src/nrf24.c -o /tmp/t6 && /tmp/t6
gcc $W -Itools/esp32_nrf_bridge/src tools/esp32_nrf_bridge/test/test_bridge_core.c \
  tools/esp32_nrf_bridge/src/bridge_core.c Core/Src/nrf24.c Core/Src/fc_devscan.c Core/Src/fc_rftlm.c \
  -lm -o /tmp/t7 && /tmp/t7
# giao thức cầu ROS 2
python3 ros2_bridge/test_protocol.py
```

Chạy firmware trong Renode, kiểm tra USART1 và USART2: `python3 renode/test_sim.py`
([chi tiết](renode/README.md)).

## Mô phỏng Gazebo

Cần Gazebo Sim 10 (script gọi `gz sim --force-version 10`), Python hệ thống có gói `gz-transport`, và
`pymavlink` nếu dùng QGC. Không bật `.venv` khi chạy.

```bash
# Build thư viện điều khiển; chạy lại mỗi khi sửa Core/Src/fc_*.c
mkdir -p gazebo_sim/controller/build
gcc -std=c11 -O2 -shared -fPIC -ICore/Inc Core/Src/fc_*.c -lm -o gazebo_sim/controller/build/px4_ctl.so
```

Clone mới còn phải build `gazebo_sim/imu_plugin/libimu_plugin.so`, xem
[GUIDE mục 9](docs/GUIDE.md#9-bay-mô-phỏng-trong-gazebo).

**Bay một mission từ dòng lệnh**

```bash
bash gazebo_sim/run_gazebo.sh          # terminal 1, không có cửa sổ

# terminal 2: cất cánh lên 3 m rồi hạ cánh
export GZ_IP=127.0.0.1 GZ_PARTITION=stm32_h750_sim
GZ_MISSION='22 0 0 0 n 0 0 3.0 ; 21 0 0 0 n 0 0 0' \
  python3 -u gazebo_sim/controller/px4_x500.py 3.0 10.0 0.8 0.5
```

Mã lệnh theo MAVLink: 16 WAYPOINT, 18 LOITER_TURNS, 19 LOITER_TIME, 20 RTL, 21 LAND, 22 TAKEOFF.

Mô phỏng bật sẵn các thuật toán bù tải và MPC vận tốc, trừ INDI; trên board chúng mặc định tắt. Đặt `GZ_CTRL=none` để
bay giống cấu hình mặc định của board, hoặc chọn từng cái, ví dụ `GZ_CTRL=dob,drag`. Thêm `GZ_BATT=1` để mô phỏng pin sụt áp.

Bay lại đúng một nhiệm vụ thì drone dùng những gì đã học (chỉ trong mô phỏng, `controller/map_memory.py`): bản đồ vật cản của
chuyến trước, và mức tăng tốc / tốc độ leo được thử dần, mỗi mức 2 chuyến, nhanh hơn mà vẫn an toàn thì giữ. Dữ liệu nằm ở
`gazebo_sim/logs/maps/`: xoá thư mục này để học lại từ đầu, đặt `GZ_MAP_DIR=` (rỗng) để tắt. `batch_fly.py` mặc định tắt.

**Bay bằng QGroundControl, có vật cản**

```bash
GZ_WORLD=obstacle_course bash gazebo_sim/run_gazebo_gui.sh   # tự mở bộ điều khiển, QGC nối UDP 14550
```

Trong QGC, mở Analyze Tools > MAVLink Console và gõ `mission load straight; arm; mode mission`.

Khi bị chặn, drone lần lượt thử Hybrid A\*, MPC, RRT\*, bay thăm dò, đổi độ cao, rồi mới hỏi QGC. Cách hoạt động,
lệnh console và số đo nằm trong [gazebo_sim/README.md](gazebo_sim/README.md#obstacle-avoidance).

**Chạy hàng loạt và chấm điểm**

```bash
python3 gazebo_sim/missions/batch_fly.py gazebo_sim/logs/batch --count 20 --parallel 3
python3 tools/analyze_flight.py gazebo_sim/logs/flight-*.csv      # phân tích từng chuyến
python3 tools/gauntlet_score.py gazebo_sim/logs/batch             # chấm mission gauntlet
```

## Nạp lên board

**Tháo cánh quạt trước.** Nên đi theo [GUIDE mục 10](docs/GUIDE.md#10-đưa-lên-board) để kiểm tra từng bước.

```bash
STM32_Programmer_CLI -c port=SWD -w build_boot/STM32H750_BOOT.bin 0x08000000 -v
# app nằm ở QSPI nên cần external loader (.stldr) dành cho W25Q64 trên board
STM32_Programmer_CLI -c port=SWD -el <W25Q64>.stldr -w build/STM32H750.bin 0x90000000 -v -rst
```

OpenOCD với `target/stm32h7x.cfg` mặc định không ghi được app vào QSPI. Cấu hình thử nghiệm
`tools/openocd/weact_h750_qspi.cfg` chưa chạy được: đọc JEDEC trên board ra `00`.

## Raspberry Pi và ROS 2

```bash
sudo apt install ros-jazzy-ros-base python3-colcon-common-extensions python3-serial python3-pymavlink
mkdir -p ~/stm32_ws/src && ln -s /path/to/STM32H750-board/ros2_bridge ~/stm32_ws/src/stm32_bridge
cd ~/stm32_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select stm32_bridge && source install/setup.bash

ros2 launch stm32_bridge bridge.launch.py serial_port:=/dev/ttyAMA0   # USB-UART: /dev/ttyUSB0
```

| Topic | Hướng | Kiểu | Nội dung |
|---|---|---|---|
| `/stm32/sensor` | STM32 → Pi | `Float32MultiArray` | `[timestamp, vbat, temp, adc0..adc3]` (`temp` cố định 25 °C) |
| `/stm32/status` | STM32 → Pi | `String` (JSON) | uptime, heap, bank, firmware |
| `/stm32/fdcan_rx` | STM32 → Pi | `Int32MultiArray` | `[id, dlc, data...]` |
| `/stm32/ota_resp` | STM32 → Pi | `String` (JSON) | trả lời OTA |
| `/stm32/cmd/flight` | Pi → STM32 | `Float32MultiArray` | `[thrust 0–1, roll_rad, pitch_rad, yaw_rate_rad_s, armed]` |
| `/stm32/cmd/motor` | Pi → STM32 | `Float32MultiArray` | `[m1, m2, m3, m4, armed]`, mỗi motor **0–255** |
| `/stm32/cmd/gpio` | Pi → STM32 | `Int32MultiArray` | `[pin, value]`, firmware chưa xử lý |
| `/stm32/cmd/fdcan_tx` | Pi → STM32 | `Int32MultiArray` | `[id, dlc, data...]` |
| `/stm32/cmd/sdlog` | Pi → STM32 | `String` (JSON) | `{"start": true}` hoặc `{"start": false}` |
| `/stm32/ota` | Pi → STM32 | `String` (JSON) | lệnh OTA |

```bash
ros2 topic echo /stm32/sensor

# Quay thử motor, ĐÃ THÁO CÁNH. Giá trị ngoài 0–255 (ví dụ 1500) bị từ chối; ngừng gửi quá 500 ms thì motor dừng.
ros2 topic pub -r 10 /stm32/cmd/motor std_msgs/msg/Float32MultiArray "{data: [30, 30, 30, 30, 1]}"
```

Cầu cũng nhận mission từ QGC qua UDP 14550. Khi QGC đã arm, lệnh arm từ `/stm32/cmd/flight` bị bỏ qua, còn lệnh
disarm luôn có hiệu lực. Tắt MAVLink bằng `enable_mavlink:=false`.
Chi tiết: [ros2_bridge/README.md](ros2_bridge/README.md).

## Telemetry và chỉnh PID qua nRF24

FC gửi 50 lần/giây xung thực tế của từng motor và góc roll/pitch/yaw, mỗi giây gửi thêm PID vòng tốc độ góc. PC đặt lại
được Kp/Ki/Kd từng trục khi guard ở chế độ NORMAL. PID chỉnh qua radio **mất khi tắt nguồn**.

- App PC: [drone-rf-tuner](https://github.com/ROBIN241223/drone-rf-tuner) (Qt 6), tự tìm cổng USB. App chép vài file từ
  repo này bằng `sync_fw.sh`.
- Cầu ESP32: `cd tools/esp32_nrf_bridge && pio run -t upload`. Nối nRF24: SCK 18, MISO 19, MOSI 23, CSN 5, CE 4, nguồn 3,3 V.
- Radio: kênh 76 (2476 MHz), 1 Mbps, địa chỉ `D7:0E:24:C3:5A`. ESP32 tự dò kênh khi không thấy FC.
- Rút rồi cắm lại radio thì FC tự nhận. Cảm biến trên SPI1, SPI2 và I2C1 được quét lại mỗi 2 giây, chỉ khi disarm.
- Giao thức: `Core/Inc/fc_rftlm.h`, mỗi khung vừa một gói 32 byte.

## Các module điều khiển

Tham số dùng tên PX4, giá trị mặc định nằm trong `Core/Src/fc_param.c`. Hệ trục NED/FRD: X trước, Y phải, Z xuống.

| Module | Việc |
|---|---|
| `flight_controller` | `FC_Task`: nối toàn bộ vòng điều khiển, failsafe |
| `fc_estimator` | ước lượng góc và trạng thái từ IMU, la bàn, vị trí |
| `fc_position`, `fc_attitude`, `fc_rate` | vòng vị trí/vận tốc, góc, tốc độ góc |
| `fc_mixer` | chia lực ra motor; khi bão hòa ưu tiên roll/pitch, rồi lực nâng, rồi yaw |
| `fc_hover` | ước lượng ga treo theo khối lượng |
| `fc_adapt`, `fc_vmpc` | bù tải và nhiễu (DOB, RLS, INDI), MPC vận tốc. **Mặc định tắt**, phải đo khung máy trước, xem [cách bật](docs/GUIDE.md#các-thuật-toán-điều-khiển-thêm) |
| `fc_land`, `fc_guard` | phát hiện chạm đất, bảo vệ khi nghiêng quá |
| `fc_mission` | cất cánh, waypoint, loiter, RTL, hạ cánh; giảm tốc trước cua theo độ cong, nhìn trước 3 cua/điểm dừng, chở nặng thì phanh nhẹ và sớm hơn |
| `fc_gps`, `fc_compass`, `gps_parser` | lọc fix GPS, hiệu chuẩn la bàn, đọc NMEA/UBX |
| `fc_planner`, `fc_avoid`, `fc_mpc`, `fc_rrt`, `fc_slam` | bản đồ, tìm đường, né vật cản, SLAM lidar (chỉ mô phỏng) |
| `fc_sched`, `fc_orb`, `fc_param` | lập lịch, bus topic, tham số |
| `imu_icm42688`, `imu_port_spi` | driver IMU, đọc kiểu polling |
| `ros2_motor` | nơi duy nhất ghi TIM2, giữ quyền motor (tay hoặc bay) |
| `rf_link`, `nrf24`, `fc_rftlm`, `fc_devscan` | radio, giao thức telemetry, nhận diện cảm biến |

## Giới hạn đã biết

- **OTA:** ghi được vào bank B về mặt giao thức, nhưng firmware từ chối khởi động sang bank B vì app chỉ link cho bank A.
  Ngoài ra app chạy từ chính chip QSPI mà OTA phải ghi. Hiện chỉ cập nhật được bằng ST-Link.
- **FDCAN:** chưa bật ngắt FDCAN2 nên không nhận được khung nào. Cần thêm chip thu phát CAN bên ngoài.
- **Thẻ SD:** chưa kiểm chứng ghi log trên board.
- **ADC:** cả 4 rank cùng đọc một kênh, nên chỉ điện áp pin có nghĩa.
- **Tham số:** chưa lưu được vào flash.
- **Chưa có** failsafe pin yếu và barometer. Camera (DCMI) mới có phần khởi tạo.
- `ros2 launch stm32_h750_gazebo_sim quadcopter_sim.launch.py` còn dùng tên topic của model cũ nên không điều khiển
  được x500. Dùng các script `run_*.sh` ở trên.

## Cấu trúc thư mục

```
Core/                 firmware: fc_* là phần điều khiển, còn lại là driver và task
Bootloader/           bootloader trong flash trong
Drivers/ Middlewares/ HAL, CMSIS, FreeRTOS
tests/                test chạy trên PC
gazebo_sim/           world, model, bộ điều khiển SIL, mission
renode/               mô phỏng chip: UART, PWM
ros2_bridge/          package ROS 2 cho Raspberry Pi
tools/                phân tích log, cầu ESP32, cấu hình OpenOCD
docs/GUIDE.md         hướng dẫn từ A đến Z
STM32H750.ioc         cấu hình CubeMX
```
