"""Small QGroundControl UDP endpoint for the local Gazebo SIL controller.

This is a temporary workstation stand-in for the Raspberry Pi serial bridge.
The flight-control and mission trajectory remain in the project's C firmware.
"""

import json
import math
import os
import struct
import threading
import time
import zlib
from collections import deque

from sim_shell import SimShell


# NAV commands the C navigator (fc_mission.c) executes.
NAV_COMMANDS = {16, 18, 19, 20, 21, 22}
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22
# QGC inserts MAV_CMD_DO_CHANGE_SPEED (178) when the plan sets a flight
# speed: it becomes the navigator cruise speed. Other DO_/camera items
# (>= 80, no position) have no meaning in this SIL and are skipped.
MAV_CMD_DO_CHANGE_SPEED = 178
MAX_ITEMS = 32
# Synthetic home of the Gazebo pad (PX4 SITL default location), 500 m AMSL.
HOME_LAT = 47.397742
HOME_LON = 8.545594
HOME_AMSL = 500.0
EARTH_R = 6378137.0
PX4_CUSTOM_MAIN_MODE_AUTO = 4
PX4_CUSTOM_SUB_MODE_AUTO_MISSION = 4
PX4_CUSTOM_MODE_AUTO_MISSION = (PX4_CUSTOM_MAIN_MODE_AUTO << 16) | (PX4_CUSTOM_SUB_MODE_AUTO_MISSION << 24)
PX4_CUSTOM_MODE_MANUAL = 1 << 16
PX4_CUSTOM_MODE_AUTO_TAKEOFF = (4 << 16) | (2 << 24)
PX4_CUSTOM_MODE_AUTO_LOITER = (4 << 16) | (3 << 24)
MIS_TAKEOFF_ALT = 2.5   # PX4 default when QGC sends no altitude
PX4_CUSTOM_MODE_AUTO_RTL = (4 << 16) | (5 << 24)
PX4_CUSTOM_MODE_AUTO_LAND = (4 << 16) | (6 << 24)
# Decision asked from QGC when the onboard planner finds no path
# (QGC MavlinkActions file DroneDecision.json sends MAV_CMD_USER_1 param1=1..4).
MAV_CMD_DRONE_DECISION = 31010
DECISION_CONTINUE, DECISION_LAND, DECISION_BACK, DECISION_HOME = 1, 2, 3, 4
MAV_FRAME_MISSION = 2
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
WRITABLE_PARAMETERS = {
    'FC_ACC_XY_MAX', 'FC_POS_XY_P', 'FC_POS_Z_P',
    'FC_LOITER_RATE', 'FC_CLIMB_RATE', 'FC_DESC_RATE', 'FC_XY_CRUISE',
}


class QgcMavlink:
    def __init__(self, port=14550):
        os.environ.setdefault('MAVLINK20', '1')   # PX4 and QGC speak MAVLink 2
        from pymavlink import mavutil

        self.mavutil = mavutil
        self.conn = mavutil.mavlink_connection(
            f'udpout:127.0.0.1:{int(port)}', source_system=1, source_component=1)
        self.lock = threading.Lock()
        self.uploaded = None
        self.items = None
        self.count = 0
        self.stored_raw = []        # mission as QGC sent it (for download)
        self.stored_items = None    # converted C navigator items
        self.stored_seq = []        # C navigator index -> QGC mission seq
        self.stored_speed = None
        self.seq_map = []
        self.mission_speed = None
        self.current_seq = 0
        self.last_current = 0.0
        self.reached_sent = set()
        self.armed = False
        self.start_requested = False
        self.custom_mode = PX4_CUSTOM_MODE_MANUAL
        self.gcs_seen = False
        self.last_heartbeat = 0.0
        self.last_telemetry = 0.0
        self.last_health = 0.0
        self.last_home = 0.0
        self.param_values = {}
        self.param_updates = deque()
        self.parameter_push_sent = False
        self.mission_id = 0          # PX4: CRC32 of the stored mission (MISSION_CURRENT.mission_id)
        self.awaiting_decision = False
        self.decision = None
        self.not_ready = 'dang khoi dong'
        self.takeoff_alt = None
        self.snapshot = {}           # live controller state for the console (px4_x500.py)
        self.reposition = None       # QGC "Go here" target
        self.pause = False           # QGC "Pause" / Hold mode: stop where it is
        self.shell = SimShell(self)
        self.last_obstacle = 0.0
        self.alive = True
        self.thread = threading.Thread(target=self._receive, daemon=True)
        self.thread.start()
        print(f'QGC MAVLink UDP -> 127.0.0.1:{port}', flush=True)

    @staticmethod
    def _target(msg):
        return msg.get_srcSystem(), msg.get_srcComponent()

    def _send_ack(self, msg, result):
        self.conn.mav.command_ack_send(int(msg.command), result)

    def _send_v2(self, msg_id, crc_extra, payload):
        """Send a MAVLink 2 frame by hand. pymavlink 2.4.50 lacks the newer
        extension fields (mission_id / opaque_id) that QGC uses to notice that
        the mission on the vehicle has changed."""
        from pymavlink.generator.mavcrc import x25crc
        mav = self.conn.mav
        while len(payload) > 1 and payload[-1] == 0:   # MAVLink 2 payload truncation
            payload = payload[:-1]
        header = struct.pack('<BBBBBBBHB', 0xFD, len(payload), 0, 0, mav.seq,
                             mav.srcSystem, mav.srcComponent, msg_id & 0xFFFF, msg_id >> 16)
        crc = x25crc(header[1:] + payload)
        crc.accumulate(bytes([crc_extra]))
        mav.seq = (mav.seq + 1) % 256
        self.conn.write(header + payload + struct.pack('<H', crc.crc))

    def _send_mission_current(self, seq, total, mission_id):
        self._send_v2(42, 28, struct.pack('<HHBBIII', seq, total, 0, 0, mission_id, 0, 0))

    def _send_mission_count(self, target_system, target_component, count, mission_type, opaque_id):
        self._send_v2(44, 221, struct.pack('<HBBBI', count, target_system, target_component,
                                           mission_type, opaque_id))

    def _send_mission_ack(self, target_system, target_component, result, opaque_id=0, mission_type=0):
        """MISSION_ACK echoing mission_type: QGC retries an ack of the wrong type."""
        self._send_v2(47, 153, struct.pack('<BBBBI', target_system, target_component, result,
                                           mission_type, opaque_id))

    @staticmethod
    def _mission_crc(raw):
        crc = 0
        for it in raw:
            crc = zlib.crc32(struct.pack('<HBffffiif', int(it.command), int(it.frame),
                                         float(it.param1), float(it.param2), float(it.param3),
                                         float(it.param4), int(it.x), int(it.y), float(it.z)), crc)
        return crc or 1

    def _statustext(self, severity, text):
        for i in range(0, len(text), 50):
            self.conn.mav.statustext_send(severity, text[i:i + 50].encode())
        print(f'QGC <- STATUSTEXT {text}', flush=True)

    def _mode_selected(self, custom_mode):
        """QGC flight-mode buttons in flight map onto the planner decisions."""
        if not self.armed:
            return
        if custom_mode == PX4_CUSTOM_MODE_AUTO_LAND:
            self.decision = DECISION_LAND
        elif custom_mode == PX4_CUSTOM_MODE_AUTO_RTL:
            self.decision = DECISION_HOME
        elif custom_mode == PX4_CUSTOM_MODE_AUTO_MISSION and self.awaiting_decision:
            self.decision = DECISION_CONTINUE
        elif custom_mode == PX4_CUSTOM_MODE_AUTO_LOITER:
            self.pause = True        # Hold selected in the mode menu: stop where it is

    def _receive(self):
        mav = self.mavutil.mavlink
        while self.alive:
            msg = self.conn.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            kind = msg.get_type()
            if kind not in ('HEARTBEAT', 'GLOBAL_POSITION_INT', 'ATTITUDE',
                            'HIGHRES_IMU', 'SYS_STATUS', 'GPS_RAW_INT',
                            'HOME_POSITION', 'EXTENDED_SYS_STATE', 'COMMAND_LONG',
                            'SERIAL_CONTROL'):
                print(f'QGC/MAVLink request: {kind}', flush=True)
            if kind == 'HEARTBEAT' and msg.get_srcSystem() != 1:
                if not self.gcs_seen:
                    self.gcs_seen = True
                    print(f'QGC heartbeat received (sysid {msg.get_srcSystem()})', flush=True)
            elif kind == 'MISSION_REQUEST_LIST':
                target_system, target_component = self._target(msg)
                mission_type = int(getattr(msg, 'mission_type', 0))
                with self.lock:
                    n = len(self.stored_raw) if mission_type == 0 else 0
                    opaque_id = self.mission_id if mission_type == 0 else 0
                self._send_mission_count(target_system, target_component, n, mission_type, opaque_id)
                print(f'QGC requested mission list; sending {n} stored items', flush=True)
            elif kind in ('MISSION_REQUEST_INT', 'MISSION_REQUEST'):
                self._send_stored_item(msg)
            elif kind == 'MISSION_CLEAR_ALL':
                target_system, target_component = self._target(msg)
                mission_type = int(getattr(msg, 'mission_type', 0))
                with self.lock:
                    # geofence / rally are not stored: clearing them changes nothing
                    accepted = mission_type != 0 or not self.armed
                    if accepted and mission_type == 0:
                        self.stored_raw, self.stored_items, self.stored_seq = [], None, []
                        self.items = []
                        self.mission_id = 0
                self._send_mission_ack(target_system, target_component,
                                       mav.MAV_MISSION_ACCEPTED if accepted else mav.MAV_MISSION_DENIED,
                                       mission_type=mission_type)
                print(f'QGC cleared mission type {mission_type} (accepted={accepted})', flush=True)
            elif kind == 'MISSION_COUNT' and int(getattr(msg, 'mission_type', 0)) != 0:
                # geofence / rally upload: an empty one is accepted, content is not supported
                mission_type = int(msg.mission_type)
                target_system, target_component = self._target(msg)
                self._send_mission_ack(target_system, target_component,
                                       mav.MAV_MISSION_ACCEPTED if int(msg.count) == 0
                                       else mav.MAV_MISSION_UNSUPPORTED, mission_type=mission_type)
                print(f'QGC upload mission type {mission_type}: {int(msg.count)} items '
                      f'({"ok, empty" if int(msg.count) == 0 else "not supported"})', flush=True)
            elif kind == 'MISSION_COUNT':
                count = int(msg.count)
                with self.lock:
                    self.uploaded = [None] * count if 0 < count <= MAX_ITEMS else None
                    self.count = count if self.uploaded is not None else 0
                target_system, target_component = self._target(msg)
                if self.count:
                    self.conn.mav.mission_request_int_send(target_system, target_component, 0)
                    print(f'QGC <- MISSION_REQUEST_INT seq 0 (upload of {count} items)', flush=True)
                elif count == 0 and not self.armed_state():
                    # an empty upload is how QGC clears the vehicle mission
                    with self.lock:
                        self.stored_raw, self.stored_items, self.stored_seq = [], None, []
                        self.items = []
                        self.mission_id = 0
                    self._send_mission_ack(target_system, target_component, mav.MAV_MISSION_ACCEPTED)
                    print('QGC uploaded an empty mission (cleared)', flush=True)
                else:
                    self._send_mission_ack(target_system, target_component,
                                           mav.MAV_MISSION_DENIED if count == 0 else mav.MAV_MISSION_NO_SPACE)
            elif kind in ('MISSION_ITEM_INT', 'MISSION_ITEM'):
                with self.lock:
                    if self.uploaded is None:
                        continue
                    if self.armed:
                        target_system, target_component = self._target(msg)
                        self.uploaded = None
                        self.items = None
                        self._send_mission_ack(target_system, target_component, mav.MAV_MISSION_DENIED)
                        continue
                    seq = int(msg.seq)
                    if not 0 <= seq < len(self.uploaded):
                        continue
                    self.uploaded[seq] = msg
                    missing = next((i for i, it in enumerate(self.uploaded) if it is None), None)
                    if missing is None:
                        try:
                            completed_items, seq_map, speed = self._accept_mission(self.uploaded)
                            result = mav.MAV_MISSION_ACCEPTED
                        except (ValueError, TypeError) as exc:
                            print(f'QGC mission rejected: {exc}', flush=True)
                            self.items = None
                            result = mav.MAV_MISSION_ERROR
                        self.uploaded = None
                    else:
                        self.items = None
                        result = None
                target_system, target_component = self._target(msg)
                if result is None:
                    self.conn.mav.mission_request_int_send(
                        target_system, target_component, missing)
                else:
                    self._send_mission_ack(target_system, target_component, result,
                                           self.mission_id if result == mav.MAV_MISSION_ACCEPTED else 0)
                    if result != mav.MAV_MISSION_ACCEPTED:
                        print(f'QGC upload rejected (MISSION_ACK {result})', flush=True)
                    if result == mav.MAV_MISSION_ACCEPTED:
                        print(f'QGC uploaded mission ({len(completed_items)} items)', flush=True)
                        for i, (it, sq) in enumerate(zip(completed_items, seq_map)):
                            print(f'   C[{i}] <- QGC seq {sq}: cmd={it[0]} p1={it[1]:g} p2={it[2]:g} '
                                  f'p3={it[3]:g} N={it[5]:+.2f} E={it[6]:+.2f} alt={it[7]:.2f}', flush=True)
                        if speed:
                            print(f'   cruise speed from DO_CHANGE_SPEED: {speed:.2f} m/s', flush=True)
            elif kind == 'PARAM_REQUEST_LIST':
                print(f'QGC requested parameters from sysid {msg.get_srcSystem()}', flush=True)
                self._send_all_parameters()
            elif kind == 'PARAM_REQUEST_READ':
                self._send_requested_parameter(msg)
            elif kind == 'PARAM_SET':
                self._set_parameter(msg)
            elif kind == 'SET_MODE':
                if int(msg.target_system) in (0, 1):
                    custom_mode = int(msg.custom_mode)
                    with self.lock:
                        self.custom_mode = custom_mode
                        if custom_mode == PX4_CUSTOM_MODE_AUTO_MISSION:
                            self.start_requested = True
                        self._mode_selected(custom_mode)
                        self.last_heartbeat = 0.0   # report the new mode at once
                    print(f'QGC selected flight mode 0x{custom_mode:08x}', flush=True)
            elif kind == 'AUTOPILOT_VERSION_REQUEST':
                print('QGC requested AUTOPILOT_VERSION', flush=True)
                self._send_autopilot_version()
            elif kind == 'SERIAL_CONTROL':
                self._serial_control(msg)
            elif kind == 'FILE_TRANSFER_PROTOCOL':
                self._ftp_file_not_found(msg)
            elif kind == 'COMMAND_INT' or (kind == 'COMMAND_LONG' and int(msg.command) == 192):
                self._reposition(msg, kind == 'COMMAND_INT')
            elif kind == 'COMMAND_LONG':
                command = int(msg.command)
                params = tuple(float(getattr(msg, f'param{index}'))
                               for index in range(1, 8))
                print(f'QGC COMMAND_LONG id={command} '
                      f'target={msg.target_system}/{msg.target_component} '
                      f'params={params}', flush=True)
                result = mav.MAV_RESULT_UNSUPPORTED
                reject_reason = None
                with self.lock:
                    if command == mav.MAV_CMD_COMPONENT_ARM_DISARM:
                        result, reject_reason = self._arm(msg.param1 >= 0.5,
                                                          force=int(round(msg.param2)) == 21196)
                    elif command == mav.MAV_CMD_NAV_TAKEOFF:
                        # QGC sends the takeoff altitude AMSL in param7 and arms after the ACK
                        result, reject_reason = self._takeoff(float(msg.param7) - HOME_AMSL)
                    elif command == mav.MAV_CMD_MISSION_START:
                        self.start_requested = True
                        result = mav.MAV_RESULT_ACCEPTED
                    elif command == mav.MAV_CMD_DO_SET_MODE:
                        main_mode = int(msg.param2) if math.isfinite(msg.param2) else -1
                        sub_mode = int(msg.param3) if math.isfinite(msg.param3) else -1
                        if not (0 <= main_mode <= 255 and 0 <= sub_mode <= 255):
                            result = mav.MAV_RESULT_DENIED     # malformed: never crash the link
                        else:
                            if (main_mode == PX4_CUSTOM_MAIN_MODE_AUTO
                                    and sub_mode == PX4_CUSTOM_SUB_MODE_AUTO_MISSION):
                                self.custom_mode = PX4_CUSTOM_MODE_AUTO_MISSION
                                self.start_requested = True
                            else:
                                self.custom_mode = (main_mode << 16) | (sub_mode << 24)
                            self._mode_selected(self.custom_mode)
                            self.last_heartbeat = 0.0
                            result = mav.MAV_RESULT_ACCEPTED
                    elif command == MAV_CMD_DRONE_DECISION:
                        choice = int(round(msg.param1))
                        if self.armed and DECISION_CONTINUE <= choice <= DECISION_HOME:
                            self.decision = choice
                            result = mav.MAV_RESULT_ACCEPTED
                        else:
                            result = mav.MAV_RESULT_DENIED
                self._send_ack(msg, result)
                print(f'QGC COMMAND_LONG id={command} ACK={result}', flush=True)
                if reject_reason:
                    self._statustext(mav.MAV_SEVERITY_CRITICAL,
                                     reject_reason if reject_reason.startswith('Disarm') else
                                     'Preflight Fail: ' + reject_reason)

    def _accept_mission(self, raw):
        """Store a complete MISSION_ITEM_INT list as the vehicle mission and
        hand it to the controller. Caller holds self.lock; raises ValueError."""
        completed_items, seq_map, speed = self._convert_mission(raw)
        self.items = completed_items
        self.seq_map = seq_map
        self.mission_speed = speed
        self.stored_raw = list(raw)
        self.stored_items = completed_items
        self.stored_seq = seq_map
        self.stored_speed = speed
        self.mission_id = self._mission_crc(self.stored_raw)   # QGC re-downloads it
        self.current_seq = 0
        self.reached_sent = set()
        return completed_items, seq_map, speed

    @staticmethod
    def _convert_mission(items):
        """QGC MISSION_ITEM(_INT) list -> C navigator items.

        Horizontal positions are offsets from the vehicle HOME (not from the
        first item) in the navigator's NED axes: x = north = pos_ned[0],
        y = east = pos_ned[1].  Returns (items, seq_map, cruise_speed)."""
        result = []
        seq_map = []
        speed = None
        cos_home = math.cos(math.radians(HOME_LAT))
        for seq, item in enumerate(items):
            command = int(item.command)
            if command == MAV_CMD_DO_CHANGE_SPEED:
                if float(item.param2) > 0.0:
                    speed = float(item.param2)
                continue
            if command not in NAV_COMMANDS:
                if command >= 80:
                    print(f'QGC mission: skipping non-NAV command {command} (seq {seq})', flush=True)
                    continue
                raise ValueError(f'unsupported NAV command {command} (seq {seq})')
            frame = int(item.frame)
            if frame == 2 and command in (MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_LAND):
                frame = 3   # MAV_FRAME_MISSION: item without a position
            if frame not in (0, 3, 5, 6):
                raise ValueError(f'unsupported mission frame {frame} (seq {seq}); '
                                 'use relative or AMSL altitude, not terrain')
            scale = 1e7 if item.get_type() == 'MISSION_ITEM_INT' else 1.0
            lat = float(item.x) / scale
            lon = float(item.y) / scale
            z = float(item.z)
            if frame in (0, 5):          # AMSL -> relative to the home pad
                z -= HOME_AMSL
            if lat == 0.0 and lon == 0.0:
                north = east = 0.0       # "current/home position"
            else:
                north = math.radians(lat - HOME_LAT) * EARTH_R
                east = math.radians(lon - HOME_LON) * EARTH_R * cos_home
            if command == MAV_CMD_NAV_RETURN_TO_LAUNCH:
                north, east, z = 0.0, 0.0, 0.0
            elif command == MAV_CMD_NAV_TAKEOFF and z <= 0.5:
                raise ValueError(f'takeoff altitude {z:.2f} m too low (seq {seq})')
            if abs(north) > 2000.0 or abs(east) > 2000.0:
                raise ValueError(f'item {seq} is {math.hypot(north, east):.0f} m from home')
            result.append((command, float(item.param1), float(item.param2),
                           float(item.param3), float(item.param4), north, east, z))
            seq_map.append(seq)
            if command == MAV_CMD_NAV_RETURN_TO_LAUNCH:
                # PX4 RTL = return home and land: append the landing leg.
                result.append((MAV_CMD_NAV_LAND, 0.0, 0.0, 0.0, float('nan'), 0.0, 0.0, 0.0))
                seq_map.append(seq)
        if not result:
            raise ValueError('mission has no navigation items')
        return result, seq_map, speed

    def _send_stored_item(self, msg):
        with self.lock:
            raw = list(self.stored_raw)
        seq = int(msg.seq)
        if not 0 <= seq < len(raw):
            return
        it = raw[seq]
        target_system, target_component = self._target(msg)
        if it.get_type() == 'MISSION_ITEM_INT':
            x, y = int(it.x), int(it.y)
        else:
            x, y = int(round(float(it.x) * 1e7)), int(round(float(it.y) * 1e7))
        self.conn.mav.mission_item_int_send(
            target_system, target_component, seq, int(it.frame), int(it.command),
            1 if seq == self.current_seq else 0, int(it.autocontinue),
            float(it.param1), float(it.param2), float(it.param3), float(it.param4),
            x, y, float(it.z), 0)

    def reload_stored_mission(self):
        """Hand the last accepted mission to the navigator again (new flight)."""
        with self.lock:
            if self.stored_items and self.items is None:
                self.items = list(self.stored_items)
                self.seq_map = list(self.stored_seq)
                self.mission_speed = self.stored_speed
            self.current_seq = 0
            self.reached_sent = set()

    def take_speed(self):
        with self.lock:
            speed, self.mission_speed = self.mission_speed, None
            return speed

    def set_progress(self, nav_index):
        """C navigator index -> MISSION_CURRENT / MISSION_ITEM_REACHED."""
        with self.lock:
            seq_map = list(self.stored_seq)
        if not seq_map:
            return
        reached = []
        with self.lock:
            for i in range(min(nav_index, len(seq_map))):
                sq = seq_map[i]
                if sq not in self.reached_sent and (i + 1 >= len(seq_map) or seq_map[i + 1] != sq
                                                    or i + 1 < nav_index):
                    self.reached_sent.add(sq)
                    reached.append(sq)
            new_seq = seq_map[min(nav_index, len(seq_map) - 1)]
            changed = new_seq != self.current_seq
            self.current_seq = new_seq
            if changed:
                self.last_current = 0.0
        for sq in reached:
            self.conn.mav.mission_item_reached_send(sq)
            print(f'QGC <- MISSION_ITEM_REACHED seq {sq}', flush=True)

    def mission_finished(self):
        """PX4 disarms after the landing of a mission; mirror that for QGC."""
        with self.lock:
            last = self.stored_seq[-1] if self.stored_seq else None
            if last is not None and last not in self.reached_sent:
                self.reached_sent.add(last)
            else:
                last = None
            self.armed = False
            self.start_requested = False
            self.awaiting_decision = False
            self.decision = None
            self.last_heartbeat = 0.0
        if last is not None:
            self.conn.mav.mission_item_reached_send(last)
        self.conn.mav.statustext_send(
            self.mavutil.mavlink.MAV_SEVERITY_INFO, b'Mission finished, landed and disarmed')
        print('QGC <- mission finished, vehicle disarmed', flush=True)

    def take_mission(self):
        with self.lock:
            items = self.items
            self.items = None
            return items

    def take_start_request(self):
        with self.lock:
            requested = self.start_requested and self.armed
            if requested:
                self.start_requested = False
            return requested

    # --- arming / takeoff (shared by COMMAND_LONG and the MAVLink Console) --
    def _arm(self, arm, force=False):
        """Caller holds self.lock. Returns (MAV_RESULT, reject reason)."""
        mav = self.mavutil.mavlink
        if arm and self.not_ready:
            # preflight check (PX4 commander style): no arming without fresh pose data
            return mav.MAV_RESULT_TEMPORARILY_REJECTED, self.not_ready
        if not arm and not force and self.armed and not self.snapshot.get('landed', True):
            # like PX4: no disarm in the air (the motors would stop and it falls);
            # QGC's forced disarm (param2 = 21196) still works
            return mav.MAV_RESULT_DENIED, 'Disarm bi tu choi: drone dang bay, hay Land truoc'
        self.reposition = None
        self.pause = False
        self.armed = arm
        if not arm:
            self.start_requested = False
            self.takeoff_alt = None
        self.last_heartbeat = 0.0   # QGC waits ~1 s for the armed flag
        return mav.MAV_RESULT_ACCEPTED, None

    def _takeoff(self, alt_rel):
        """PX4 AUTO.TAKEOFF: climb over the current position, then Hold. Caller holds the lock."""
        mav = self.mavutil.mavlink
        if self.not_ready:
            return mav.MAV_RESULT_TEMPORARILY_REJECTED, self.not_ready
        self.takeoff_alt = (min(max(alt_rel, 1.0), 30.0) if math.isfinite(alt_rel)
                            else MIS_TAKEOFF_ALT)
        self.custom_mode = PX4_CUSTOM_MODE_AUTO_TAKEOFF
        self.last_heartbeat = 0.0
        return mav.MAV_RESULT_ACCEPTED, None

    # --- MAVLink Console (SERIAL_CONTROL, device SHELL) -----------------------
    def _serial_control(self, msg):
        mav = self.mavutil.mavlink
        if (int(msg.device) != mav.SERIAL_CONTROL_DEV_SHELL or int(msg.flags) & mav.SERIAL_CONTROL_FLAG_REPLY
                or int(getattr(msg, 'target_system', 0)) not in (0, 1)):
            return
        text = bytes(msg.data[:int(msg.count)]).decode('ascii', errors='replace')
        if text.strip():
            print(f'QGC console > {text.strip()!r}', flush=True)
        out = self.shell.feed(text).encode()
        for i in range(0, len(out), 70):
            chunk = out[i:i + 70]
            self.conn.mav.serial_control_send(mav.SERIAL_CONTROL_DEV_SHELL, mav.SERIAL_CONTROL_FLAG_REPLY,
                                              0, 0, len(chunk), list(chunk) + [0] * (70 - len(chunk)))

    def _reposition(self, msg, is_int):
        """MAV_CMD_DO_REPOSITION (QGC "Go here"): fly there and Hold, like PX4."""
        mav = self.mavutil.mavlink
        if int(msg.command) != mav.MAV_CMD_DO_REPOSITION:
            self._send_ack(msg, mav.MAV_RESULT_UNSUPPORTED)
            print(f'QGC COMMAND_INT id={int(msg.command)} ACK=unsupported', flush=True)
            return
        if is_int:
            lat, lon, alt = msg.x * 1e-7, msg.y * 1e-7, float(msg.z)
            relative = int(msg.frame) in (3, 6)          # GLOBAL_RELATIVE_ALT(_INT)
        else:
            lat, lon, alt = float(msg.param5), float(msg.param6), float(msg.param7)
            relative = False
        with self.lock:
            flying = self.armed and not self.snapshot.get('landed', True)
            if flying and not (math.isfinite(lat) and math.isfinite(lon)):
                # QGC "Pause" (PX4 plugin): DO_REPOSITION with NaN lat/lon =
                # hold at the current position, switching to AUTO.LOITER
                self.pause = True
                self.reposition = None
                self.custom_mode = PX4_CUSTOM_MODE_AUTO_LOITER
                self.last_heartbeat = 0.0
                result = mav.MAV_RESULT_ACCEPTED
            elif flying and math.isfinite(lat) and math.isfinite(lon):
                north = math.radians(lat - HOME_LAT) * EARTH_R
                east = math.radians(lon - HOME_LON) * EARTH_R * math.cos(math.radians(HOME_LAT))
                alt_rel = (alt if relative else alt - HOME_AMSL) if math.isfinite(alt) else None
                if alt_rel is not None:
                    alt_rel = min(max(alt_rel, 1.0), 30.0)
                self.reposition = (north, east, alt_rel)
                self.custom_mode = PX4_CUSTOM_MODE_AUTO_LOITER
                self.last_heartbeat = 0.0
                result = mav.MAV_RESULT_ACCEPTED
            else:
                result = mav.MAV_RESULT_DENIED
        self._send_ack(msg, result)
        print(f'QGC {"Pause" if self.pause else "Go here"} ({lat:.7f}, {lon:.7f}, alt {alt:.1f}) ACK={result}', flush=True)
        if result != mav.MAV_RESULT_ACCEPTED:
            self._statustext(mav.MAV_SEVERITY_WARNING, 'Go here: drone phai dang bay')

    def pause_request(self):
        """Pending QGC Pause / Hold, once."""
        with self.lock:
            pause, self.pause = self.pause, False
            return pause

    def reposition_request(self):
        """Pending "Go here" target (north, east, alt or None), once."""
        with self.lock:
            target, self.reposition = self.reposition, None
            return target

    def shell_arm(self, arm):
        with self.lock:
            _, reason = self._arm(arm)
        return ('armed' if arm else 'disarmed') if reason is None else 'arming denied: ' + reason

    def shell_takeoff(self, alt):
        with self.lock:
            _, reason = self._takeoff(MIS_TAKEOFF_ALT if alt is None else alt)
            alt_set = self.takeoff_alt
        if reason:
            return 'takeoff denied: ' + reason
        return f'takeoff to {alt_set:.1f} m accepted, arm to start'

    def shell_decision(self, choice):
        with self.lock:
            if not self.armed:
                return 'not armed'
            self.decision = choice
        return 'land requested' if choice == DECISION_LAND else 'return to home requested'

    def shell_mode(self, name):
        with self.lock:
            if name == 'mission':
                self.custom_mode = PX4_CUSTOM_MODE_AUTO_MISSION
                self.start_requested = True
                self._mode_selected(self.custom_mode)
            elif name == 'hold':
                self.custom_mode = PX4_CUSTOM_MODE_AUTO_LOITER
                self.pause = self.armed
            else:
                return 'modes: mission | hold'
            self.last_heartbeat = 0.0
        return 'mode ' + name

    def shell_load_plan(self, path):
        """MAVLink Console `mission load`: a QGC .plan file, as if QGC uploaded it."""
        mav = self.mavutil.mavlink
        try:
            with open(path) as fh:
                plan = json.load(fh)
            raw = []
            for seq, it in enumerate(plan['mission']['items']):
                p = [float('nan') if v is None else float(v) for v in it['params']]
                raw.append(mav.MAVLink_mission_item_int_message(
                    1, 1, seq, int(it['frame']), int(it['command']), 0, 1, p[0], p[1], p[2], p[3],
                    int(round(p[4] * 1e7)), int(round(p[5] * 1e7)), p[6], 0))
        except (OSError, ValueError, KeyError, TypeError) as exc:
            return f'mission load: {exc}'
        with self.lock:
            if self.armed:
                return 'mission load: disarm first (like a QGC upload)'
            try:
                items, _, _ = self._accept_mission(raw)
            except (ValueError, TypeError) as exc:
                return f'mission load: rejected: {exc}'
        return f'mission loaded: {len(items)} items from {os.path.basename(path)}; arm + mode mission to fly'

    def shell_goto(self, north, east, alt):
        """MAVLink Console `goto`: same as QGC "Go here" (fly via avoidance, then Hold)."""
        with self.lock:
            if not (self.armed and not self.snapshot.get('landed', True)):
                return 'goto: vehicle must be flying (takeoff first)'
            self.reposition = (north, east, None if alt is None else min(max(alt, 1.0), 30.0))
            self.custom_mode = PX4_CUSTOM_MODE_AUTO_LOITER
            self.last_heartbeat = 0.0
        return f'goto N={north:.1f} E={east:.1f} accepted (avoidance on, Hold on arrival)'

    def shell_param_set(self, name, value):
        with self.lock:
            if name not in self.param_values:
                return 'param: not found'
            if name not in WRITABLE_PARAMETERS:
                return 'param: read only'
            self.param_values[name] = value
            self.param_updates.append((name, value))
            index = list(self.param_values).index(name)
        self._send_parameter(name, index)     # QGC's parameter page follows the change
        return f'{name} = {value:g}'

    def takeoff_request(self):
        """Pending takeoff altitude (m above home) once the vehicle is armed."""
        with self.lock:
            if self.takeoff_alt is None or not self.armed:
                return None
            alt, self.takeoff_alt = self.takeoff_alt, None
            return alt

    def set_hold(self):
        """Takeoff done: report AUTO.LOITER (Hold) like PX4."""
        with self.lock:
            self.custom_mode = PX4_CUSTOM_MODE_AUTO_LOITER
            self.last_heartbeat = 0.0

    def set_ready(self, reason):
        """reason = '' when the vehicle may arm, else why not (shown in QGC)."""
        with self.lock:
            self.not_ready = reason

    def armed_state(self):
        with self.lock:
            return self.armed

    def set_parameters(self, parameters):
        with self.lock:
            self.param_values = {name: float(value) for name, value in parameters.items()}
            self.parameter_push_sent = False
        print(f'Initialized {len(self.param_values)} QGC parameters', flush=True)

    def _send_parameter(self, name, index):
        with self.lock:
            value = self.param_values.get(name)
            count = len(self.param_values)
        if value is not None:
            self.conn.mav.param_value_send(name.encode('ascii'), value,
                self.mavutil.mavlink.MAV_PARAM_TYPE_REAL32, count, index)

    def _send_all_parameters(self):
        with self.lock:
            parameters = list(self.param_values.items())
        for index, (name, value) in enumerate(parameters):
            self.conn.mav.param_value_send(name.encode('ascii'), value,
                self.mavutil.mavlink.MAV_PARAM_TYPE_REAL32, len(parameters), index)
        print(f'Sent {len(parameters)} QGC parameters', flush=True)

    def _send_requested_parameter(self, msg):
        raw_id = msg.param_id
        name = raw_id.decode('ascii', errors='ignore').rstrip('\x00') if isinstance(raw_id, bytes) else str(raw_id)
        with self.lock:
            parameters = list(self.param_values.items())
        if name and name in self.param_values:
            index = next(i for i, (key, _) in enumerate(parameters) if key == name)
            self._send_parameter(name, index)
        elif 0 <= int(msg.param_index) < len(parameters):
            key, _ = parameters[int(msg.param_index)]
            self._send_parameter(key, int(msg.param_index))

    def _set_parameter(self, msg):
        raw_id = msg.param_id
        name = raw_id.decode('ascii', errors='ignore').rstrip('\x00') if isinstance(raw_id, bytes) else str(raw_id)
        with self.lock:
            parameters = list(self.param_values.items())
            index = next((i for i, (key, _) in enumerate(parameters) if key == name), None)
            if index is None:
                return
            if name in WRITABLE_PARAMETERS:
                value = float(msg.param_value)
                self.param_values[name] = value
                self.param_updates.append((name, value))
            else:
                value = self.param_values[name]
        self._send_parameter(name, index)

    def take_parameter_updates(self):
        with self.lock:
            updates = list(self.param_updates)
            self.param_updates.clear()
            return updates

    def _send_autopilot_version(self):
        mav = self.mavutil.mavlink
        caps = mav.MAV_PROTOCOL_CAPABILITY_MISSION_INT | mav.MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT
        self.conn.mav.autopilot_version_send(caps, 1, 0, 0, 0,
                                             [0] * 8, [0] * 8, [0] * 8,
                                             0, 0, 0)

    def _ftp_file_not_found(self, msg):
        """Decline QGC's optional packed-parameter FTP probe so it falls back
        to the standard PARAM_REQUEST_LIST/PARAM_VALUE protocol."""
        raw = bytes(msg.payload)
        if len(raw) < 12:
            return
        seq, = struct.unpack_from('<H', raw, 0)
        session, opcode = raw[2], raw[3]
        header = struct.pack('<HBBBBBBI', (seq + 1) & 0xffff, session,
                             self.mavutil.mavlink.MAV_FTP_OPCODE_NAK, 1,
                             opcode, 0, 0, 0)
        payload = list(header + bytes([self.mavutil.mavlink.MAV_FTP_ERR_FILENOTFOUND]) + bytes(238))
        self.conn.mav.file_transfer_protocol_send(
            int(msg.target_network), msg.get_srcSystem(), msg.get_srcComponent(), payload)

    # --- onboard re-planning <-> QGC ------------------------------------------
    def mission_from_c(self, items_c, nav_index):
        """The C navigator changed the mission (detour / decision): make it
        the vehicle's mission for QGC. A new mission_id in MISSION_CURRENT
        makes QGC download it again and redraw the route."""
        cos_home = math.cos(math.radians(HOME_LAT))
        raw, nav_items, seq_map = [], [], []
        for i, it in enumerate(items_c):
            cmd, p1, p2, p3, p4, north, east, alt, _flags = it
            nav_items.append(tuple(it[:8]))
            if (cmd == MAV_CMD_NAV_LAND and i > 0 and items_c[i - 1][0] == MAV_CMD_NAV_RETURN_TO_LAUNCH):
                seq_map.append(len(raw) - 1)     # landing half of an RTL item
                continue
            if cmd == MAV_CMD_NAV_RETURN_TO_LAUNCH:
                frame, lat_i, lon_i, alt = MAV_FRAME_MISSION, 0, 0, 0.0
            else:
                frame = MAV_FRAME_GLOBAL_RELATIVE_ALT
                lat_i = int(round((HOME_LAT + math.degrees(north / EARTH_R)) * 1e7))
                lon_i = int(round((HOME_LON + math.degrees(east / (EARTH_R * cos_home))) * 1e7))
            p4 = 0.0 if math.isnan(p4) else p4
            seq_map.append(len(raw))
            raw.append(self.conn.mav.mission_item_int_encode(
                0, 0, len(raw), frame, cmd, 0, 1, p1, p2, p3, p4, lat_i, lon_i, alt))
        with self.lock:
            self.stored_raw = raw
            self.stored_items = nav_items
            self.stored_seq = seq_map
            self.mission_id = self._mission_crc(raw)
            self.current_seq = seq_map[min(nav_index, len(seq_map) - 1)] if seq_map else 0
            self.reached_sent = {seq_map[i] for i in range(min(nav_index, len(seq_map)))
                                 if seq_map[i] != self.current_seq}
            self.last_current = 0.0        # announce the new mission_id at once
            mission_id = self.mission_id
        self._statustext(self.mavutil.mavlink.MAV_SEVERITY_WARNING,
                         f'Quy dao moi: {len(raw)} lenh (mission_id {mission_id:08x})')

    def send_obstacles(self, ranges, max_range):
        """OBSTACLE_DISTANCE (body FRD, 5 deg bins) for the QGC map, 5 Hz."""
        now = time.monotonic()
        if now - self.last_obstacle < 0.2:
            return
        self.last_obstacle = now
        max_cm = int(max_range * 100)
        dist = [min(int(r * 100), max_cm) if r > 0 else max_cm + 1 for r in ranges[:72]]
        dist += [65535] * (72 - len(dist))
        self.conn.mav.obstacle_distance_send(int(now * 1e6), 0, dist, 5, 10, max_cm,
                                             0.0, 0.0, 12)

    def request_decision(self, blocked):
        """No path to the goal (or arrived back at the leg start): hold
        position in AUTO.LOITER and ask the operator what to do."""
        with self.lock:
            self.awaiting_decision = True
            self.custom_mode = PX4_CUSTOM_MODE_AUTO_LOITER
            self.last_heartbeat = 0.0
        crit = self.mavutil.mavlink.MAV_SEVERITY_CRITICAL
        self._statustext(crit, 'Khong tim duoc duong toi dich, dang giu vi tri' if blocked
                         else 'Da ve diem dau chang, dang giu vi tri')
        self._statustext(crit, 'Chon: 1 bay tiep | 2 ha canh tai cho')
        self._statustext(crit, '3 ve diem dau chang | 4 ve Home')

    def take_decision(self):
        with self.lock:
            choice, self.decision = self.decision, None
            return choice

    def decision_applied(self, choice, accepted):
        with self.lock:
            if accepted:
                self.awaiting_decision = False
                self.custom_mode = {DECISION_LAND: PX4_CUSTOM_MODE_AUTO_LAND,
                                    DECISION_HOME: PX4_CUSTOM_MODE_AUTO_RTL}.get(
                                        choice, PX4_CUSTOM_MODE_AUTO_MISSION)
                self.last_heartbeat = 0.0
        name = {1: 'bay tiep', 2: 'ha canh tai cho', 3: 've diem dau chang', 4: 've Home'}.get(choice, '?')
        self._statustext(self.mavutil.mavlink.MAV_SEVERITY_NOTICE if accepted
                         else self.mavutil.mavlink.MAV_SEVERITY_ERROR,
                         f'Lenh {choice} ({name}): ' + ('da ap dung' if accepted else 'bi tu choi'))

    def publish(self, state, sim_pose, home_lat=HOME_LAT, home_lon=HOME_LON):
        now = time.monotonic()
        mav = self.mavutil.mavlink
        armed = self.armed_state()
        with self.lock:
            custom_mode = self.custom_mode
        if now - self.last_heartbeat >= 1.0:
            base_mode = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if armed:
                base_mode |= mav.MAV_MODE_FLAG_SAFETY_ARMED
            if (custom_mode >> 16) == PX4_CUSTOM_MAIN_MODE_AUTO:
                base_mode |= mav.MAV_MODE_FLAG_AUTO_ENABLED
            self.conn.mav.heartbeat_send(
                mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_PX4,
                base_mode, custom_mode,
                mav.MAV_STATE_ACTIVE if armed else mav.MAV_STATE_STANDBY)
            self.last_heartbeat = now
        # Some GCS versions do not start PARAM_REQUEST_LIST for a generic
        # autopilot heartbeat. Once QGC is present, proactively send the same
        # indexed PARAM_VALUE list PX4 would send in response to that request.
        with self.lock:
            should_push_parameters = (self.gcs_seen and self.param_values
                                      and not self.parameter_push_sent)
            if should_push_parameters:
                self.parameter_push_sent = True
        if should_push_parameters:
            self._send_all_parameters()
        if now - self.last_telemetry >= 0.1:
            # Same axes as the navigator / estimator: N = sim x, E = -sim y.
            north = float(sim_pose['x'])
            east = -float(sim_pose['y'])
            alt = float(sim_pose['z'])
            lat = home_lat + math.degrees(north / 6378137.0)
            lon = home_lon + math.degrees(east / (6378137.0 * math.cos(math.radians(home_lat))))
            self.conn.mav.global_position_int_send(
                int(now * 1000) & 0xffffffff, int(lat * 1e7), int(lon * 1e7),
                int((500.0 + alt) * 1000), int(alt * 1000),
                int(state.vel_ned[0] * 100), int(state.vel_ned[1] * 100),
                int(state.vel_ned[2] * 100), 0)
            self.conn.mav.attitude_send(
                int(now * 1000) & 0xffffffff, float(state.roll_rad),
                float(state.pitch_rad), float(state.yaw_rad),
                float(state.gyro_rad_s[0]), float(state.gyro_rad_s[1]),
                float(state.gyro_rad_s[2]))
            self.conn.mav.gps_raw_int_send(
                int(now * 1e6), 3, int(lat * 1e7), int(lon * 1e7),
                int((500.0 + alt) * 1000), 100, 150,
                int(math.sqrt(state.vel_ned[0] ** 2 + state.vel_ned[1] ** 2) * 100),
                0, 12)
            self.conn.mav.highres_imu_send(
                int(now * 1e6), float(sim_pose['ax']), float(sim_pose['ay']), float(sim_pose['az']),
                float(state.gyro_rad_s[0]), float(state.gyro_rad_s[1]), float(state.gyro_rad_s[2]),
                float(sim_pose['mx']) * 0.01, float(sim_pose['my']) * 0.01,
                float(sim_pose['mz']) * 0.01, 0.0, 0.0, 0.0, 0.0,
                0x1ff if sim_pose.get('has_mag') else 0x3f)
            self.conn.mav.extended_sys_state_send(
                0, self.mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND if alt < 0.15
                else self.mavutil.mavlink.MAV_LANDED_STATE_IN_AIR)
            self.last_telemetry = now
        with self.lock:
            send_current = bool(self.stored_raw) and now - self.last_current >= 1.0
            cur, total, mission_id = self.current_seq, len(self.stored_raw), self.mission_id
            if send_current:
                self.last_current = now
        if send_current:
            self._send_mission_current(cur, total, mission_id)
        if now - self.last_health >= 1.0:
            mav = self.mavutil.mavlink
            sensors = (mav.MAV_SYS_STATUS_SENSOR_3D_GYRO |
                       mav.MAV_SYS_STATUS_SENSOR_3D_ACCEL |
                       mav.MAV_SYS_STATUS_SENSOR_GPS)
            if sim_pose.get('has_mag'):
                sensors |= mav.MAV_SYS_STATUS_SENSOR_3D_MAG
            sensor_status = sensors | mav.MAV_SYS_STATUS_PREARM_CHECK
            self.conn.mav.sys_status_send(
                sensor_status, sensor_status, sensor_status, 0, 0xffff,
                -1, -1, 0, 0, 0, 0, 0, 0)
            self._send_autopilot_version()
            self.last_health = now
        if now - self.last_home >= 2.0:
            q = [1.0, 0.0, 0.0, 0.0]
            self.conn.mav.home_position_send(
                int(home_lat * 1e7), int(home_lon * 1e7), 500000,
                0.0, 0.0, 0.0, q, 0.0, 0.0, 0.0)
            self.last_home = now

    def close(self):
        self.alive = False
        self.thread.join(timeout=1.0)
        self.conn.close()
