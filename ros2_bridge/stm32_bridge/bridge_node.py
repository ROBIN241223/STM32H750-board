#!/usr/bin/env python3
"""
ROS2 Serial Bridge for STM32H750 Flight Controller

This node bridges between ROS2 topics and the STM32 via UART serial.
It reads JSON messages from the STM32 and publishes them as ROS2 topics,
and subscribes to ROS2 commands and sends them to the STM32.

STM32 -> Pi (published topics):
  /stm32/sensor    (Float32MultiArray)  - ADC channels, vbat, temperature
  /stm32/status    (String)             - Heartbeat, uptime, heap, firmware version
  /stm32/fdcan_rx  (Int32MultiArray)    - FDCAN messages received by STM32
  /stm32/ota_resp  (String)             - OTA status responses

Pi -> STM32 (subscribed topics):
  /stm32/cmd/motor     (Float32MultiArray)  - Motor PWM commands [m1,m2,m3,m4,armed]
  /stm32/cmd/gpio      (Int32MultiArray)    - GPIO commands [pin, value]
  /stm32/cmd/fdcan_tx  (Int32MultiArray)    - FDCAN TX [id, dlc, data...]
  /stm32/cmd/sdlog     (String)             - SD log control {"start":true/false}
  /stm32/ota           (String)             - OTA commands (JSON)
"""

import json
import threading
import math
import queue
import time
import serial
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32MultiArray, Int32MultiArray


class STM32Bridge(Node):
    def __init__(self):
        super().__init__('stm32_bridge')

        # Parameters
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('log_level', 'info')
        self.declare_parameter('mavlink_udp_port', 14550)
        self.declare_parameter('enable_mavlink', True)

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value

        self.get_logger().info(f'Starting STM32 Bridge on {port} @ {baud}')

        # Serial connection
        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
            self.get_logger().info(f'Serial port {port} opened')
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open {port}: {e}')
            raise
        self.serial_lock = threading.Lock()
        self.mission_ack_queue = queue.Queue()
        self.running = True

        # Publishers (STM32 -> Pi)
        self.pub_sensor = self.create_publisher(Float32MultiArray, '/stm32/sensor', 10)
        self.pub_status = self.create_publisher(String, '/stm32/status', 10)
        self.pub_fdcan_rx = self.create_publisher(Int32MultiArray, '/stm32/fdcan_rx', 10)
        self.pub_ota_resp = self.create_publisher(String, '/stm32/ota_resp', 10)

        # Subscribers (Pi -> STM32)
        self.sub_motor = self.create_subscription(
            Float32MultiArray, '/stm32/cmd/motor', self.cmd_motor_cb, 10)
        self.sub_flight = self.create_subscription(
            Float32MultiArray, '/stm32/cmd/flight', self.cmd_flight_cb, 10)
        self.sub_gpio = self.create_subscription(
            Int32MultiArray, '/stm32/cmd/gpio', self.cmd_gpio_cb, 10)
        self.sub_fdcan_tx = self.create_subscription(
            Int32MultiArray, '/stm32/cmd/fdcan_tx', self.cmd_fdcan_tx_cb, 10)
        self.sub_sdlog = self.create_subscription(
            String, '/stm32/cmd/sdlog', self.cmd_sdlog_cb, 10)
        self.sub_ota = self.create_subscription(
            String, '/stm32/ota', self.cmd_ota_cb, 10)

        self.mav_armed = False          # QGC holds the arming: its keepalive runs, ROS setpoints wait
        self.mav_disarm_until = 0.0

        # Mark the workers live before starting either thread.
        self.mavlink_thread = None
        if self.get_parameter('enable_mavlink').value:
            self.mavlink_port = int(self.get_parameter('mavlink_udp_port').value)
            self.mavlink_thread = threading.Thread(target=self._mavlink_loop, daemon=True)
            self.mavlink_thread.start()

        # Serial reader thread
        self.reader_thread = threading.Thread(target=self._serial_reader, daemon=True)
        self.reader_thread.start()

        self.get_logger().info('STM32 Bridge started successfully')

    def _serial_reader(self):
        """Background thread that reads serial data and dispatches."""
        line_buffer = ''
        while self.running:
            try:
                if self.ser.in_waiting > 0:
                    data = self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore')
                    line_buffer += data

                    while '\n' in line_buffer:
                        line, line_buffer = line_buffer.split('\n', 1)
                        line = line.strip()
                        if line:
                            self._process_stm32_message(line)
                else:
                    threading.Event().wait(0.01)
            except serial.SerialException as e:
                self.get_logger().error(f'Serial read error: {e}')
                threading.Event().wait(0.5)
            except Exception as e:
                self.get_logger().error(f'Reader error: {e}')
                threading.Event().wait(0.1)

    def _process_stm32_message(self, line):
        """Parse JSON from STM32 and publish to ROS2 topics."""
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            self.get_logger().warn(f'Invalid JSON: {line[:80]}')
            return

        msg_type = msg.get('t', '')

        if msg_type == 'mi_ack':
            self.mission_ack_queue.put(bool(msg.get('ok', 0)))
        elif msg_type == 's':
            self._handle_sensor(msg)
        elif msg_type == 'h':
            self._handle_heartbeat(msg)
        elif msg_type == 'f':
            self._handle_fdcan_rx(msg)
        elif msg_type == 'o':
            self._handle_ota_response(msg)
        else:
            self.get_logger().debug(f'Unknown message type: {msg_type}')

    def _handle_sensor(self, msg):
        pub = Float32MultiArray()
        pub.data = [
            msg.get('ts', 0),
            msg.get('v', 0),
            msg.get('tp', 0),
        ]
        # Add ADC channels
        adc = msg.get('a', [0, 0, 0, 0])
        pub.data.extend(adc)
        self.pub_sensor.publish(pub)

    def _handle_heartbeat(self, msg):
        pub = String()
        pub.data = json.dumps(msg)
        self.pub_status.publish(pub)

    def _handle_fdcan_rx(self, msg):
        pub = Int32MultiArray()
        pub.data = [msg.get('id', 0), msg.get('dlc', 0)]
        hex_data = msg.get('d', '')
        for i in range(0, len(hex_data), 2):
            pub.data.append(int(hex_data[i:i+2], 16))
        self.pub_fdcan_rx.publish(pub)

    def _handle_ota_response(self, msg):
        pub = String()
        pub.data = json.dumps(msg)
        self.pub_ota_resp.publish(pub)

    # --- Command Callbacks (Pi -> STM32) ---

    def _send_json(self, obj):
        line = json.dumps(obj, separators=(',', ':')) + '\n'
        try:
            with self.serial_lock:
                self.ser.write(line.encode('utf-8'))
        except serial.SerialException as e:
            self.get_logger().error(f'Serial write error: {e}')

    def _send_json_batch(self, messages):
        payload = ''.join(json.dumps(obj, separators=(',', ':')) + '\n' for obj in messages)
        try:
            with self.serial_lock:
                self.ser.write(payload.encode('utf-8'))
        except serial.SerialException as e:
            self.get_logger().error(f'Serial write error: {e}')

    def _mission_item_to_local(self, item, origin):
        """Convert QGC GLOBAL_RELATIVE_ALT mission coordinates to local metres."""
        frame = int(item.frame)
        if frame in (3, 6):  # MAV_FRAME_GLOBAL_RELATIVE_ALT[_INT]
            scale = 1.0e7 if item.get_type() == 'MISSION_ITEM_INT' else 1.0
            lat = float(item.x) / scale
            lon = float(item.y) / scale
            if origin is None:
                origin = (lat, lon)
            north = math.radians(lat - origin[0]) * 6378137.0
            east = math.radians(lon - origin[1]) * 6378137.0 * math.cos(math.radians(origin[0]))
            # fc_mission items are NED offsets: x = north (pos_ned[0]), y = east.
            x, y = north, east
        else:
            raise ValueError(f'unsupported MAVLink mission frame {frame}; use GLOBAL_RELATIVE_ALT')
        return origin, x, y, float(item.z)

    def _mavlink_send_mission(self, mav, items):
        if not items or len(items) > 32:
            return False
        supported = {16, 18, 19, 20, 21, 22}
        if any(int(it.command) not in supported for it in items):
            self.get_logger().error('Mission rejected: only waypoint/loiter/RTL/land/takeoff supported')
            return False
        messages = [{'t': 'mi', 'op': 'begin', 'count': len(items)}]
        origin = None
        for seq, item in enumerate(items):
            origin, x, y, z = self._mission_item_to_local(item, origin)
            if int(item.command) == 20:
                x, y, z = 0.0, 0.0, 0.0
            elif int(item.command) == 21 and abs(float(item.x)) < 1e-9 and abs(float(item.y)) < 1e-9:
                x, y = 0.0, 0.0
            p4 = float(item.param4)
            if not math.isfinite(p4):
                p4 = 0.0
            messages.append({'t': 'mi', 'op': 'item', 'seq': seq,
                             'cmd': int(item.command), 'p1': float(item.param1),
                             'p2': float(item.param2), 'p3': float(item.param3),
                             'p4': p4, 'x': x, 'y': y, 'z': z})
        messages.append({'t': 'mi', 'op': 'commit'})
        while True:
            try:
                self.mission_ack_queue.get_nowait()
            except queue.Empty:
                break
        self._send_json_batch(messages)
        try:
            accepted = self.mission_ack_queue.get(timeout=3.0)
        except queue.Empty:
            self.get_logger().error('STM32 did not acknowledge the uploaded mission')
            return False
        if not accepted:
            self.get_logger().error('STM32 rejected the mission upload')
        return accepted

    def _send_fc(self, armed, thrust=0.0, roll=0.0, pitch=0.0, yaw_rate=0.0):
        self._send_json({'t': 'fc', 'a': 1 if armed else 0,
                         'th': thrust, 'r': roll, 'p': pitch, 'y': yaw_rate})

    def _mavlink_arm(self, armed, now):
        self.mav_armed = armed
        if not armed:
            self.mav_disarm_until = now + 1.0
            self._send_json({'t': 'mi', 'op': 'abort'})
            self._send_fc(False)

    def _mavlink_keepalive(self, now):
        """20 Hz. Only while QGC holds the arming (the firmware needs a live link), and
        for a second after its disarm. Idle QGC stays silent: a constant armed=0 here
        cut the motors of a vehicle flown from /stm32/cmd/flight."""
        if self.mav_armed or now < self.mav_disarm_until:
            self._send_fc(self.mav_armed)

    def _mavlink_loop(self):
        try:
            from pymavlink import mavutil
        except ImportError:
            self.get_logger().error('MAVLink disabled: install pymavlink on Raspberry Pi (python3 -m pip install pymavlink)')
            return
        try:
            mav = mavutil.mavlink_connection(f'udpin:0.0.0.0:{self.mavlink_port}',
                                             source_system=1, source_component=1)
        except Exception as exc:
            self.get_logger().error(f'Cannot open MAVLink UDP {self.mavlink_port}: {exc}')
            return
        self.get_logger().info(f'QGC MAVLink UDP listening on 0.0.0.0:{self.mavlink_port}')
        uploaded = []
        expected = 0
        last_hb = 0.0
        last_fc = 0.0
        while self.running:
            now = time.monotonic()
            armed = self.mav_armed
            if now - last_hb >= 1.0:
                mav.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_QUADROTOR,
                    mavutil.mavlink.MAV_AUTOPILOT_GENERIC,
                    mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0,
                    0, mavutil.mavlink.MAV_STATE_ACTIVE if armed else mavutil.mavlink.MAV_STATE_STANDBY)
                last_hb = now
            if now - last_fc >= 0.05:
                self._mavlink_keepalive(now)
                last_fc = now
            msg = mav.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            typ = msg.get_type()
            if typ == 'MISSION_COUNT':
                expected = int(msg.count)
                uploaded = [None] * expected
                if not 0 < expected <= 32:
                    mav.mav.mission_ack_send(msg.get_srcSystem(), msg.get_srcComponent(),
                        mavutil.mavlink.MAV_MISSION_NO_SPACE)
                    expected = 0
                    continue
                mav.mav.mission_request_int_send(msg.get_srcSystem(), msg.get_srcComponent(), 0,
                                                  )
            elif typ in ('MISSION_ITEM_INT', 'MISSION_ITEM') and expected:
                seq = int(msg.seq)
                if 0 <= seq < expected:
                    uploaded[seq] = msg
                missing = next((i for i, item in enumerate(uploaded) if item is None), None)
                if missing is None:
                    try:
                        ok = self._mavlink_send_mission(mav, uploaded)
                    except (ValueError, TypeError) as exc:
                        self.get_logger().error(f'Mission rejected: {exc}')
                        ok = False
                    result = mavutil.mavlink.MAV_MISSION_ACCEPTED if ok else mavutil.mavlink.MAV_MISSION_ERROR
                    mav.mav.mission_ack_send(msg.get_srcSystem(), msg.get_srcComponent(), result,
                        )
                    expected = 0
                else:
                    mav.mav.mission_request_int_send(msg.get_srcSystem(), msg.get_srcComponent(), missing,
                                                      )
            elif typ == 'COMMAND_LONG':
                command = int(msg.command)
                result = mavutil.mavlink.MAV_RESULT_UNSUPPORTED
                if command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    self._mavlink_arm(msg.param1 >= 0.5, time.monotonic())
                    result = mavutil.mavlink.MAV_RESULT_ACCEPTED
                elif command == mavutil.mavlink.MAV_CMD_MISSION_START:
                    self._send_json({'t': 'mi', 'op': 'start'})
                    result = mavutil.mavlink.MAV_RESULT_ACCEPTED
                elif command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    result = mavutil.mavlink.MAV_RESULT_ACCEPTED
                mav.mav.command_ack_send(command, result)

    def cmd_motor_cb(self, msg):
        data = msg.data
        if len(data) >= 5:
            self._send_json({
                't': 'm',
                'm1': int(data[0]),
                'm2': int(data[1]),
                'm3': int(data[2]),
                'm4': int(data[3]),
                'a': 1 if data[4] > 0.5 else 0,
            })

    def cmd_flight_cb(self, msg):
        data = msg.data
        if len(data) >= 5:
            armed = data[4] > 0.5
            if armed and self.mav_armed:
                self.get_logger().warn('/stm32/cmd/flight ignored: QGC has armed the vehicle')
                return
            self.mav_armed = False      # a ROS disarm always wins
            self.mav_disarm_until = 0.0
            self._send_fc(armed, float(data[0]), float(data[1]), float(data[2]), float(data[3]))

    def cmd_gpio_cb(self, msg):
        data = msg.data
        if len(data) >= 2:
            self._send_json({
                't': 'g',
                'pin': int(data[0]),
                'val': int(data[1]),
            })

    def cmd_fdcan_tx_cb(self, msg):
        data = msg.data
        if len(data) >= 2:
            self._send_json({
                't': 'c',
                'id': int(data[0]),
                'dlc': int(data[1]),
                'data': [int(d) for d in data[2:10]],
            })

    def cmd_sdlog_cb(self, msg):
        try:
            cmd = json.loads(msg.data)
            self._send_json({
                't': 'l',
                'start': 1 if cmd.get('start', False) else 0,
            })
        except json.JSONDecodeError:
            pass

    def cmd_ota_cb(self, msg):
        try:
            cmd = json.loads(msg.data)
            cmd['t'] = 'o'
            self._send_json(cmd)
        except json.JSONDecodeError:
            pass

    def destroy_node(self):
        self.running = False
        if self.mavlink_thread:
            self.mavlink_thread.join(timeout=2)
        if hasattr(self, 'reader_thread'):
            self.reader_thread.join(timeout=2)
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = STM32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
