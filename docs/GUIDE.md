# Làm bộ điều khiển bay STM32H750 từ A đến Z

Guide này đi theo thứ tự nên làm: hiểu hệ thống, làm phần cứng, dựng firmware, bay mô phỏng,
rồi mới lên board và bay thật. Bảng chân lấy từ `STM32H750.ioc`, các con số lấy từ mã nguồn.

> **Trạng thái ngày 24/12/2026:** phần điều khiển đã bay 300 chuyến trong Gazebo.
> **Firmware hiện chưa bay được trên board thật**: IMU chưa nối vào vòng điều khiển và còn các lỗi
> ở [mục 11](#11-lỗi-phải-sửa-trước-khi-lắp-cánh-quạt). Không lắp cánh quạt trước khi xong mục đó.

Quy ước: **[đã thử]** là đã chạy trên máy này ngày 24/12/2026; **[chưa thử]** là chưa có bằng chứng chạy được.

## Mục lục

1. [Hệ thống gồm những gì](#1-hệ-thống-gồm-những-gì)
2. [Linh kiện](#2-linh-kiện)
3. [Nguồn điện](#3-nguồn-điện)
4. [Nối dây](#4-nối-dây)
5. [Cài công cụ và build](#5-cài-công-cụ-và-build)
6. [Cấu hình CubeMX](#6-cấu-hình-cubemx)
7. [Firmware chạy thế nào](#7-firmware-chạy-thế-nào)
8. [Viết phần điều khiển theo thứ tự nào](#8-viết-phần-điều-khiển-theo-thứ-tự-nào)
9. [Bay mô phỏng trong Gazebo](#9-bay-mô-phỏng-trong-gazebo)
10. [Đưa lên board](#10-đưa-lên-board)
11. [Lỗi phải sửa trước khi lắp cánh quạt](#11-lỗi-phải-sửa-trước-khi-lắp-cánh-quạt)
12. [Bay thật lần đầu](#12-bay-thật-lần-đầu)
13. [Tra lỗi nhanh](#13-tra-lỗi-nhanh)

## 1. Hệ thống gồm những gì

```
 Pin ─► nguồn 5 V ─► 3,3 V ──────────────┐
  │                                       ▼
  │   ICM-42688 ×2 ─SPI1/SPI2─►  ┌──────────────────┐  ─TIM2 PWM─► 4 ESC ─► 4 motor
  │   BMM150      ─I2C1──────►   │  STM32H750       │
  │   GPS         ─UART7─────►   │  FreeRTOS        │  ◄─USART2─► Raspberry Pi 5 (ROS 2)
  └─► cầu chia áp ─ADC3──────►   │  bay từ QSPI     │  ◄─SPI4─► nRF24 ~~ nRF24+ESP32 ─USB─ PC
                                 └──────────────────┘  ─USART1─► log debug
```

STM32H750 chỉ có 128 KB flash trong. Vì vậy có hai chương trình:

| Chương trình | Nằm ở | Việc |
|---|---|---|
| Bootloader (`Bootloader/`) | flash trong, `0x08000000` | bật chip nhớ W25Q64, rồi nhảy sang app |
| App (`Core/`) | W25Q64 qua QSPI, `0x90000000` | toàn bộ bộ điều khiển, chạy thẳng từ QSPI |

Bố cục W25Q64 (8 MB): app A `0x000000`, cấu hình OTA `0x0FC000`, app B `0x100000`, meta `0x1FC000`.

## 2. Linh kiện

Phần dự án đã chốt:

| Linh kiện | Ghi chú |
|---|---|
| WeAct MiniSTM32H750 (STM32H750VBT6, thạch anh 25 MHz, W25Q64) | board đang dùng để thử trên bàn |
| 2 × ICM-42688 | IMU, SPI |
| BMM150 | la bàn, I2C. **Chưa có driver đọc dữ liệu**, mới chỉ nhận diện được chip |
| GPS xuất NMEA hoặc UBX | 115200 baud, UART7 |
| 2 × nRF24L01 | một cho FC, một cho ESP32 cắm PC |
| ESP32 DevKit | cầu radio sang USB |
| Raspberry Pi 5 | ROS 2 Jazzy, không bắt buộc |
| ST-Link V2 và USB-UART 3,3 V (CP2102) | nạp và xem log |

Khung, motor, ESC và pin **dự án chưa chốt**. Mô hình Gazebo là x500 nặng khoảng 2 kg, mỗi motor đẩy
tối đa khoảng 8,5 N (lực đẩy/trọng lượng ≈ 1,7). Gợi ý để gần với mô phỏng: khung 500 mm, motor cỡ 2216 ~920 KV,
cánh 10 inch, pin 4S, ESC 30 A nhận PWM 1000–2000 µs ở 200 Hz.

## 3. Nguồn điện

Theo schematic FMUH750: 12 V → buck 5 V/5 A → công tắc nguồn AP22615 → 5 V ngoại vi → LDO kép → 3,3 V ngoại vi.
Schematic này ghi đầu vào 12 V. Nếu dùng pin 4S (tối đa 16,8 V), kiểm tra điện áp vào tối đa của buck trước.

- IMU và nRF24 dùng **3,3 V**. Cấp 5 V là hỏng nRF24.
- Hàn tụ 10–47 µF sát chân nguồn nRF24. Thiếu tụ là lý do phổ biến khiến radio chập chờn.
- Đo điện áp pin: firmware nhân với 11, nên cầu chia là 100 kΩ (phía pin) / 10 kΩ (phía GND), điểm giữa vào `PC2_C`.
  Pin 16,8 V cho ra 1,53 V, an toàn cho ADC 3,3 V.
- Nối chung GND giữa FC, ESC, GPS, Pi và USB-UART.
- Dây motor và ESC đi xa IMU, la bàn. La bàn và GPS nên đặt trên cột.

Trước khi cắm chip: đo thông mạch nguồn–GND, cấp nguồn có giới hạn dòng, rồi đo đúng 5,0 V và 3,3 V.

## 4. Nối dây

### Motor

Nhìn từ trên xuống, mũi drone hướng lên:

```
        mũi
   M3 (CW)   M1 (CCW)
        \   /
         [FC]
        /   \
   M2 (CCW)  M4 (CW)
```

| Motor | Vị trí | Chiều quay | Chân | Kênh |
|---|---|---|---|---|
| M1 | trước phải | ngược kim đồng hồ | PA0 | TIM2_CH1 |
| M2 | sau trái | ngược kim đồng hồ | PA1 | TIM2_CH2 |
| M3 | trước trái | cùng kim đồng hồ | PA2 | TIM2_CH3 |
| M4 | sau phải | cùng kim đồng hồ | PB11 | TIM2_CH4 |

Thứ tự này nằm trong `FC_Mixer_ConfigDefault`. Đấu sai một motor là drone lật ngay khi cất cánh.

### Cảm biến và radio

| Thiết bị | Tín hiệu → chân STM32 |
|---|---|
| IMU 0 (SPI1) | SCK PA5, MISO PB4, MOSI PD7, CS PA15 |
| IMU 1 (SPI2) | SCK PB10, MISO PB14, MOSI PB15, CS PB12 |
| BMM150 (I2C1) | SCL PB8, SDA PB9, cần trở kéo lên 3,3 V |
| GPS (UART7) | TX của GPS → PE7, RX của GPS → PE8 |
| nRF24 (SPI4) | SCK PE12, MISO PE13, MOSI PE14, CSN PE11, CE PD4 |
| Pin (ADC3) | điểm giữa cầu chia → PC2_C |

Lắp IMU **phẳng, mặt chip lên trên, trục X hướng mũi**: firmware chưa có tham số xoay IMU. Khi đó trục của chip là
X trước, Y **trái**, Z **lên**, còn firmware cần X trước, Y phải, Z xuống. Phải đảo dấu Y và Z, xem
[mục 10.3](#103-nối-imu-vào-vòng-điều-khiển).

### Giao tiếp

| Cổng | Chân | Nối tới |
|---|---|---|
| USART1, 115200 | PA9 TX, PA10 RX | USB-UART để xem log |
| USART2, 115200 | PD5 TX, PA3 RX | Pi: PD5 → GPIO15, PA3 ← GPIO14 |
| SWD | PA13 SWDIO, PA14 SWCLK | ST-Link |
| SDMMC1 | PC8–PC12, PD2 | thẻ SD |
| FDCAN2 | PB13 TX, PB5 RX | cần thêm chip thu phát CAN |

ESP32 phía PC: SCK 18, MISO 19, MOSI 23, CSN 5, CE 4, nguồn 3,3 V.

## 5. Cài công cụ và build

```bash
sudo apt install gcc-arm-none-eabi make gcc openocd python3-venv
git clone <repo> && cd STM32H750-board

make -j$(nproc)                       # app        -> build/STM32H750.{elf,bin,hex}
make -f Bootloader/Makefile           # bootloader -> build_boot/STM32H750_BOOT.*
```

**[đã thử]** Cả hai build sạch: app 156 KB text, bootloader 2,6 KB.

Chạy test trên PC. Phần `fc_*` không đụng tới HAL nên biên dịch được bằng `gcc` thường:

```bash
W="-std=c11 -Wall -Wextra -g -fsanitize=address,undefined -ICore/Inc"
gcc $W tests/test_fc_math.c Core/Src/fc_*.c Core/Src/imu_icm42688.c Core/Src/imu_port_spi.c -lm -o /tmp/t1 && /tmp/t1
gcc $W tests/test_fc_nav.c Core/Src/fc_gps.c Core/Src/fc_compass.c Core/Src/gps_parser.c Core/Src/gps_port_null.c -lm -o /tmp/t2 && /tmp/t2
gcc $W tests/test_fc_rftlm.c Core/Src/fc_rftlm.c Core/Src/fc_devscan.c -lm -o /tmp/t3 && /tmp/t3
gcc $W tests/test_fc_devscan.c Core/Src/fc_devscan.c -o /tmp/t4 && /tmp/t4
gcc $W tests/test_nrf24.c Core/Src/nrf24.c -o /tmp/t5 && /tmp/t5
python3 ros2_bridge/test_protocol.py
```

**[đã thử]** Tất cả pass.

## 6. Cấu hình CubeMX

Mở `STM32H750.ioc`. Nếu tự làm từ đầu, các giá trị cần có:

| Mục | Giá trị |
|---|---|
| Xung | HSE 25 MHz, PLL1 M=5 N=192 P=2 → CPU 480 MHz, HCLK 240 MHz |
| PLL1Q | 15 → 64 MHz, cấp cho SPI1/SPI2 (chia 4 = 16 MHz) và FDCAN |
| SPI1, SPI2 | master, 8 bit, mode 0; ICM-42688 tối đa 24 MHz |
| TIM2 | PWM 4 kênh, bật auto-reload preload |
| FreeRTOS | heap_4, tick 1 kHz, heap 128 KB |

Lưu ý khi bấm **Generate** lại, vì vài chỗ đã sửa tay nằm ngoài `USER CODE`:

- USART1 phải **tắt RTS/CTS** (`.ioc` vẫn đang bật). PA11/PA12 là chân USB trên board WeAct.
- Lỗi khởi tạo thẻ SD không được nhảy vào `Error_Handler`.
- SPI phải tắt "NSS pulse", nếu không CS bị nhả giữa hai byte và đọc thanh ghi ra rác.
- Luôn `git diff` sau khi generate.

Vì app chạy từ QSPI, **không được** khởi tạo lại QUADSPI trong app. `MX_QUADSPI_Init` đã có đoạn thoát sớm cho việc này.

## 7. Firmware chạy thế nào

`MX_FREERTOS_Init` trong `Core/Src/freertos.c` khởi tạo các module rồi tạo task:

| Task | Chu kỳ | Việc |
|---|---|---|
| `flight` | 2 ms (500 Hz) | đọc IMU, ước lượng, điều khiển, tính 4 motor |
| `motor` | 10 ms | nơi **duy nhất** ghi TIM2 |
| `ros2Comm` | 5 ms | nhận lệnh JSON từ Pi |
| `sensor` | 20 ms | đọc điện áp pin, gửi về Pi |
| `rflink` | 20 ms | telemetry và chỉnh PID qua nRF24 |
| `fdcan`, `sdlog`, `heartbeat` | – | CAN, thẻ SD, báo trạng thái |

Một vòng của `FC_Task` (`Core/Src/flight_controller.c`):

```
IMU ─► kiểm tra 2 IMU khớp nhau ─► kiểm tra mất liên kết ─► GPS, la bàn ─► estimator
   ─► mission ─► guard (nghiêng quá) ─► vòng vị trí ─► land detector
   ─► vòng góc ─► vòng tốc độ góc (PID) ─► mixer ─► motor
```

Hai quy tắc nên giữ khi viết thêm:

- File `fc_*.c` không gọi HAL hay FreeRTOS. Nhờ vậy cùng một file chạy trên board, trong test PC và trong Gazebo.
- Tên biến có đơn vị (`_rad`, `_mps`, `_us`), toàn bộ dùng hệ NED/FRD: X trước/bắc, Y phải/đông, Z **xuống**.

## 8. Viết phần điều khiển theo thứ tự nào

Mỗi bước phải có test pass rồi mới sang bước sau. Lỗi dấu ở bước dưới trông giống hệt lỗi PID ở bước trên.

| # | Module | Phải chứng minh được |
|---|---|---|
| 1 | `imu_icm42688` | WHO_AM_I = `0x47`, đứng yên đo khoảng 9,81 m/s² |
| 2 | `fc_estimator` | nghiêng phải cho roll dương, ngóc mũi cho pitch dương, **cả khi chỉ dùng gia tốc kế** (đang sai, xem lỗi 1 ở mục 11) |
| 3 | `fc_mixer` | roll dương làm hai motor **trái** mạnh lên; từng trục tác động riêng |
| 4 | `fc_rate` | mô-men chống lại chiều quay; tích phân có giới hạn |
| 5 | `fc_attitude` | sai số `2·sign(qe.w)·qe.xyz`, dấu đúng |
| 6 | `ros2_motor` | disarm là không có xung; mất lệnh thì dừng khi ở dưới đất |
| 7 | `fc_land`, `fc_guard` | không báo "đã đáp" khi đang bay |
| 8 | `fc_position`, `fc_hover` | giữ độ cao, tự ước lượng ga treo theo khối lượng |
| 9 | `fc_mission` | cất cánh, waypoint, loiter, RTL, hạ cánh |
| 10 | `fc_planner`, `fc_avoid`, `fc_rrt`, `fc_mpc`, `fc_slam` | né vật cản. **Hiện chỉ chạy trong mô phỏng**, `FC_Task` chưa gọi |

Tham số dùng tên PX4 và nằm hết trong `Core/Src/fc_param.c`. Giá trị vòng trong hiện tại:

| | P | I | D |
|---|---|---|---|
| `MC_PITCHRATE_*` | 0,15 | 0,2 | 0,003 |
| `MC_YAWRATE_*` | 0,2 | 0,1 | 0 |

Đây là giá trị cho drone mô phỏng. Khung thật cần chỉnh lại.

## 9. Bay mô phỏng trong Gazebo

Gazebo nạp chính các file `fc_*.c` của firmware dưới dạng thư viện, nên sửa firmware là sửa luôn drone mô phỏng.
Script gọi `gz sim --force-version 10`, tức cần **Gazebo 10**, không phải Harmonic (bản 8) như README của sim ghi.

```bash
# Build thư viện; chạy lại mỗi khi sửa Core/Src/fc_*.c
mkdir -p gazebo_sim/controller/build
gcc -std=c11 -O2 -shared -fPIC -ICore/Inc Core/Src/fc_*.c -lm -o gazebo_sim/controller/build/px4_ctl.so

# Terminal 1
bash gazebo_sim/run_gazebo.sh

# Terminal 2: cất cánh lên 3 m rồi hạ cánh
export GZ_IP=127.0.0.1 GZ_PARTITION=stm32_h750_sim
GZ_MISSION='22 0 0 0 n 0 0 3.0 ; 21 0 0 0 n 0 0 0' \
  python3 -u gazebo_sim/controller/px4_x500.py 3.0 10.0 0.8 0.5
```

**[đã thử]** Kết quả: cất cánh, hạ cánh, độ nghiêng lớn nhất 0,4°, động cơ tự tắt.

Clone mới còn thiếu `gazebo_sim/imu_plugin/libimu_plugin.so` vì `.gitignore` bỏ qua `*.so`. Cài `libgz-sim10-dev` rồi build
**[chưa thử, máy này không có gói dev]**:

```bash
g++ -std=c++17 -O2 -shared -fPIC gazebo_sim/imu_plugin/imu_plugin.cc \
  $(pkg-config --cflags --libs gz-sim) -o gazebo_sim/imu_plugin/libimu_plugin.so
```

Bay bằng QGroundControl có vật cản:

```bash
GZ_WORLD=obstacle_course bash gazebo_sim/run_gazebo_gui.sh   # tự mở bộ điều khiển cho QGC, UDP 14550
```

Chi tiết và cách đọc log: [gazebo_sim/README.md](../gazebo_sim/README.md).

## 10. Đưa lên board

**Tháo hết cánh quạt.** Làm lần lượt, bước nào chưa đạt thì dừng.

### 10.1 Nạp

```bash
# Bootloader vào flash trong
STM32_Programmer_CLI -c port=SWD -w build_boot/STM32H750_BOOT.bin 0x08000000 -v
# App vào W25Q64, cần file external loader (.stldr) dành cho board WeAct
STM32_Programmer_CLI -c port=SWD -el <W25Q64>.stldr -w build/STM32H750.bin 0x90000000 -v -rst
```

Lệnh OpenOCD `target/stm32h7x.cfg` thuần trong README không ghi được app, vì app nằm ở QSPI.
`tools/openocd/weact_h750_qspi.cfg` có cấu hình QSPI nhưng lần thử trên board đọc JEDEC ra `00`, chưa rõ lý do.

### 10.2 Xem log

Mở USB-UART 115200. Phải thấy theo thứ tự:

```
[BOOT] start
[BOOT] QSPI JEDEC 0x00EF4017
[BOOT] jump 0x90000000 ...
=== STM32H750 Flight Controller Debug UART Initialized ===
[RTOS] All tasks created
```

Gõ một phím bất kỳ để in báo cáo `HEALTH`: stack còn trống, trạng thái ngoại vi, lý do reset.

### 10.3 IMU trong vòng điều khiển

Đã nối sẵn trong `Core/Src/freertos.c` (`imu_setup`): ICM-42688 số 0 ở SPI1, số 1 ở SPI2, bus 16 MHz (chip chịu tối đa
24 MHz). `imu_icm42688.c` đã đổi trục chip sang X trước, Y phải, Z xuống. Thiếu một IMU thì khởi động chậm thêm khoảng 1 giây.
**[đã thử: unit test và build; chưa chạy với IMU thật]** Làm mục 10.4 trước khi tin vào dấu.

### 10.4 Kiểm tra dấu của cảm biến

Cầm board trên tay và xem góc qua telemetry RF (app `rf_tuner`):

| Thao tác | Phải thấy |
|---|---|
| Để phẳng | roll, pitch gần 0 |
| Nghiêng sang phải | roll dương |
| Ngóc mũi lên | pitch dương |
| Xoay cùng chiều kim đồng hồ, nhìn từ trên | yaw tăng |

Thử cả hai kiểu: nghiêng rồi xem ngay (gyro), và **bật nguồn khi board đang nghiêng sẵn** (gia tốc kế). Kiểu thứ hai
lộ ra lỗi 1 ở mục 11. Sai dấu thì sửa trục IMU hoặc estimator, **không** đổi dấu PID.

### 10.5 Radio

```bash
cd tools/esp32_nrf_bridge && pio run -t upload      # [chưa thử: máy này không có PlatformIO]
```

Kênh 76, 1 Mbps. FC tự nhận radio khi cắm lại. App PC: [drone-rf-tuner](https://github.com/ROBIN241223/drone-rf-tuner).

### 10.6 Raspberry Pi

Cài và chạy cầu ROS 2 theo [README](../README.md#raspberry-pi-5-setup). QGC không arm thì cầu không gửi lệnh nào đè lên
`/stm32/cmd/flight`. Không dùng QGC thì tắt hẳn bằng tham số `enable_mavlink:=false` của launch file.

## 11. Lỗi phải sửa trước khi lắp cánh quạt

Tám lỗi tìm thấy khi rà soát **đã sửa trong code**: dấu góc nghiêng từ gia tốc kế, trục IMU, IMU chưa nối, lệnh motor làm treo
chip, cầu MAVLink đè lệnh, GPS cũ bị coi là mới, motor giữ ga khi chip treo, một lỗi SPI loại hẳn IMU. Chưa cái nào được
thử trên board thật, nên vẫn phải kiểm tra theo mục 10.4 và 12.

Chưa có, cần thêm trước khi bay tự động: driver BMM150, barometer, failsafe pin yếu, và cách lưu tham số
(PID chỉnh qua RF mất khi tắt nguồn). `GPS_FUSE` mặc định là 0 nên mission chưa chạy trên board.

Chưa hoạt động: OTA, FDCAN và ghi thẻ SD. Đừng dựa vào ba phần này.

### Các thuật toán điều khiển thêm

| Thuật toán | File | Tham số bật | Mặc định trên board |
|---|---|---|---|
| Phân bổ lực ưu tiên roll/pitch, rồi ga, rồi yaw; chừa 10 % ga | `fc_mixer.c` | `MPC_THR_MAX` = 0.9 | bật |
| Ước lượng ga treo (khối lượng) | `fc_hover.c` | có sẵn | bật |
| Bù sụt áp pin | `fc_adapt.c` | `BAT_V_NOM` = điện áp lúc đo ga treo | tắt |
| Quan sát và bù mô-men nhiễu (DOB) | `fc_adapt.c` | `MC_DOB_EN` | tắt |
| Bù lực cản gió | `fc_position.c` | `MPC_DRAG_LIN`, `MPC_DRAG_QUAD` | tắt |
| Đổi gain theo tải | `fc_adapt.c` | `MC_GS_SLOPE` | tắt |
| MPC vận tốc ngang | `fc_vmpc.c` | `MPC_TILT_TAU` (khoảng 0.2–0.25) | tắt |
| INDI và ước lượng quán tính (RLS) | `fc_adapt.c` | `MC_INDI_EN`, `MC_RLS_EN` | tắt |
| Bù `ω×(Jω)` | `fc_adapt.c` | `MC_CORIOLIS_EN` | tắt |

Các mục tắt cần số đo của đúng máy bay. DOB, INDI, RLS và bù `ω×(Jω)` dùng `MC_G0_ROLL/PITCH/YAW`: gia tốc góc (rad/s²) khi mô-men
bằng 1. **Sai `MC_G0` nhiều lần có thể làm mất ổn định.** Cách làm:

1. Bay ổn định bằng PID trước. Tính `MC_G0 = 4 · lực tối đa một motor · cánh tay đòn / J` cho roll và pitch, thay cánh tay đòn
   bằng hệ số mô-men phản lực của cánh cho yaw. Đối chiếu với log: gia tốc góc chia cho mô-men thực phát.
2. Bật từng cái một, `MC_DOB_EN` trước, bay thấp, xem log rồi mới bật cái tiếp theo. INDI thay cho DOB, để sau cùng.
3. `MPC_DRAG_LIN`: bay thẳng đều ở tốc độ v, lấy `9.81 · tan(góc nghiêng) / v`.

Trong mô phỏng, chọn bằng biến `GZ_CTRL`, ví dụ `GZ_CTRL=none` hoặc `GZ_CTRL=dob,drag`; mặc định bật tất cả trừ INDI. `GZ_BATT=1`
mô phỏng pin sụt áp. Log `gazebo_sim/logs/flight-*.csv` ghi cả lệnh điều khiển: góc đặt, tốc độ góc đặt, mô-men PID, mô-men
thực phát và lệnh từng motor `n0`–`n3`.

Code vòng 500 Hz chạy trong ITCM (59/64 KB). Thêm code vào đó mà tràn thì trình liên kết báo lỗi.

## 12. Bay thật lần đầu

Chỉ làm khi mục 10 và 11 đã xong.

1. **Tháo cánh:** arm, tăng ga nhẹ. Cả bốn motor quay đúng chiều như sơ đồ mục 4. Firmware chưa có đường chạy riêng từng motor.
2. **Tháo cánh:** arm, nghiêng tay sang phải. Hai motor **bên phải** phải mạnh lên để chống lại.
3. **Tháo cánh:** rút dây liên kết. Motor phải dừng khi đang ở dưới đất. 
4. Lắp cánh, buộc drone hoặc dùng giá thử. Tăng ga chậm, sẵn sàng ngắt nguồn.
5. Chỉnh PID vòng tốc độ góc: tăng P tới khi bắt đầu rung nhanh rồi lùi khoảng 30 %, sau đó D, cuối cùng I.
6. Bay thấp dưới 1 m ngoài trời, ít gió, không có người xung quanh. Mỗi lần chỉ đổi một thứ và lưu log.
7. Treo ổn định rồi mới bật giữ độ cao, giữ vị trí GPS, và sau cùng là mission.

Tuân thủ quy định bay của địa phương.

## 13. Tra lỗi nhanh

| Hiện tượng | Xem trước |
|---|---|
| Không có log nào | đã nạp bootloader chưa, TX/RX có đảo không |
| `JEDEC 0x00000000` | chân QSPI, hoặc flash đang kẹt ở chế độ khác: rút hẳn nguồn rồi cắm lại |
| Dừng sau `[BOOT] jump` | app chưa ghi vào `0x90000000`, hoặc ghi sai địa chỉ |
| WHO_AM_I sai, đọc `0x00`/`0xFF` | CS, NSS pulse, nguồn 3,3 V |
| Lật ngay khi cất cánh | thứ tự motor, chiều quay, dấu trục IMU. Chưa phải PID |
| Tự xoay tròn, ngày càng nhanh | motor sai chiều quay, hoặc sai dấu yaw |
| Rung nhanh | P hoặc D quá cao, cánh mất cân bằng |
| Radio lúc được lúc mất | tụ nguồn nRF24, dây SPI dài |
| Mô phỏng báo thiếu `px4_ctl.so` | build lại thư viện ở mục 9 |

Lịch sử chi tiết của từng quyết định và lỗi nằm trong [PROJECT_LOG.md](../PROJECT_LOG.md).
