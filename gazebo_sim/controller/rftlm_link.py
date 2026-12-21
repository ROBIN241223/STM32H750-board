"""The FC's RF telemetry link (Core/Inc/fc_rftlm.h) on a pseudo-terminal, for drone-rf-tuner.

px4_x500.py with GZ_RFTLM=1 opens a pty and links it to $XDG_RUNTIME_DIR/<GZ_PARTITION>.pty, then
    rf_tuner --watch $XDG_RUNTIME_DIR/stm32_h750_sim.pty
shows the Gazebo drone live: TLM (motors, attitude), STATE (rates, rate setpoints, torque, thrust,
position, velocity), SETPOINT (attitude/position/velocity setpoints, mission item, guard),
SENSORS (IMU, gyro bias, estimator error against the Gazebo truth) and PID, and SET_PID changes the C rate loop's gains in flight like rf_link.c.
"""
import math
import os
import struct
import tty

SYNC = b'\xA5\x5A'
TLM, PID, ACK, STATE, SETPOINT, SENSORS, SET_PID, GET_PID, GET_DEVICES = 0x01, 0x02, 0x03, 0x06, 0x07, 0x08, 0x10, 0x11, 0x12
ACK_OK, ACK_BAD_VALUE, ACK_BAD_AXIS, ACK_BUSY = 0, 1, 2, 3
STATE_SCALE = (10,) * 6 + (1e4,) * 4 + (100,) * 6   # must match k_state_scale in fc_rftlm.c


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def frame(typ, payload):
    body = bytes([typ, len(payload)]) + payload
    return SYNC + body + struct.pack('<H', crc16(body))


def _i16(v, scale):
    return 0 if not math.isfinite(v) else max(-32768, min(32767, round(v * scale)))


def _na_i16(v, scale):   # NaN = not available -> -32768 (fc_rftlm.c na_i16)
    return -32768 if not math.isfinite(v) else max(-32767, min(32767, round(v * scale)))


def _na_u(v, scale, all_ones):   # NaN -> all ones
    return all_ones if not math.isfinite(v) else max(0, min(all_ones - 1, round(v * scale)))


class RftlmLink:
    def __init__(self, rate_cfg, hz=100.0):
        self.rate_cfg, self.period = rate_cfg, 1.0 / hz
        self.path = os.path.join(os.environ.get('XDG_RUNTIME_DIR', '/tmp'),
                                 os.environ.get('GZ_PARTITION', 'default') + '.pty')
        self.master = None
        self._open()
        self.buf, self.seq, self.next_tlm, self.next_pid, self.axis_rr = bytearray(), 0, 0.0, 0.0, 0
        self.next_sensors = 0.0

    def _open(self):
        """A fresh pty behind the symlink. The slave end is not kept open here: a tuner opens it
        exclusively (TIOCEXCL) and that flag outlives the tuner, so each tuner gets its own pty."""
        if self.master is not None:
            os.close(self.master)
        self.master, slave = os.openpty()
        tty.setraw(slave)
        self.tty = os.ttyname(slave)
        os.close(slave)
        os.set_blocking(self.master, False)
        self.attached = False
        tmp = self.path + '.new'
        try:
            os.unlink(tmp)
        except FileNotFoundError:
            pass
        os.symlink(self.tty, tmp)
        os.replace(tmp, self.path)   # atomic: a tuner never sees the link missing

    def close(self):
        try:
            if os.readlink(self.path) == self.tty:
                os.unlink(self.path)
        except OSError:
            pass

    def _write(self, data):
        try:
            os.write(self.master, data)
        except (BlockingIOError, OSError):
            pass   # no reader and the pty buffer is full: drop, like a lost radio frame

    def _pid(self, typ, a):
        c = self.rate_cfg
        return frame(typ, struct.pack('<Bfff', a, c.gain_rate_p[a], c.gain_rate_i[a], c.gain_rate_d[a]))

    def poll(self, now, busy=False):
        """Answer GET_PID / SET_PID. busy: a guard owns the gains now (it restores its own copy)."""
        try:
            self.buf += os.read(self.master, 256)
            self.attached = True
        except BlockingIOError:
            self.attached = True    # a tuner has the pty open, nothing to read
        except OSError:             # EIO: no tuner on the slave end
            if self.attached:       # it left: its exclusive lock stays on this pty, so move on
                self._open()
                print('-> rf_tuner left; new link %s -> %s' % (self.path, self.tty), flush=True)
            return
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]
                return
            del self.buf[:i]
            if len(self.buf) < 4:
                return
            n = self.buf[3]
            if n > 32:
                del self.buf[:1]
                continue
            if len(self.buf) < 6 + n:
                return
            body, (crc,) = bytes(self.buf[2:4 + n]), struct.unpack('<H', self.buf[4 + n:6 + n])
            if crc16(body) != crc:
                del self.buf[:1]
                continue
            del self.buf[:6 + n]
            typ, p = body[0], body[2:]
            if typ == GET_PID:
                for a in range(3):
                    self._write(self._pid(PID, a))
            elif typ == SET_PID and len(p) == 13:
                a, kp, ki, kd = struct.unpack('<Bfff', p)
                ok = all(math.isfinite(g) and 0.0 <= g <= 10.0 for g in (kp, ki, kd))
                status = ACK_BAD_AXIS if a > 2 else ACK_BAD_VALUE if not ok else ACK_BUSY if busy else ACK_OK
                if status == ACK_OK:
                    self.rate_cfg.gain_rate_p[a], self.rate_cfg.gain_rate_i[a], self.rate_cfg.gain_rate_d[a] = kp, ki, kd
                    print('-> rf_tuner: rate PID axis %d = %.5f %.5f %.5f' % (a, kp, ki, kd), flush=True)
                self._write(frame(ACK, bytes([SET_PID, status, a])))
            # GET_DEVICES: the sim has no device scan, the tuner's table stays empty

    def send(self, now, motor01, att_deg, armed, valid, state16, sp, sensors):
        """motor01: 4 normalized outputs; att_deg: roll, pitch, yaw; state16: the STATE fields in order;
        sp: dict att (deg), pos (m NED), vel (m/s NED), mode (MAV_CMD), guard;
        sensors: accel[3] m/s^2, mag[3] uT, gyro bias[3] deg/s, battery V, current A, GPS sats, fix, hdop,
        estimator yaw error deg, position error m (NaN / 255 = not available)."""
        if now < self.next_tlm:
            return
        self.next_tlm = now + self.period
        pulses = [int(1000 + 1000 * max(0.0, min(1.0, m))) if armed else 0 for m in motor01]
        self._write(frame(TLM, struct.pack('<HI4H3hB', self.seq & 0xFFFF, int(now * 1000) & 0xFFFFFFFF, *pulses,
                                           *(_i16(a, 100) for a in att_deg), (1 if armed else 0) | (2 if valid else 0))))
        self._write(frame(STATE, struct.pack('<16h', *(_i16(v, s) for v, s in zip(state16, STATE_SCALE)))))
        self._write(frame(SETPOINT, struct.pack('<9h2B', *(_i16(v, 100) for v in (*sp['att'], *sp['pos'], *sp['vel'])),
                                                sp['mode'] & 0xFF, sp['guard'] & 0xFF)))
        if now >= self.next_sensors:   # 10 Hz, like rf_link.c
            self.next_sensors = now + 0.1
            v = sensors
            self._write(frame(SENSORS, struct.pack(
                '<9hHhBBBhH', *(_i16(x, 100) for x in v[0:3]), *(_i16(x, 10) for x in v[3:6]),
                *(_i16(x, 100) for x in v[6:9]), _na_u(v[9], 1000, 0xFFFF), _na_i16(v[10], 100),
                v[11] & 0xFF, v[12] & 0xFF, _na_u(v[13], 10, 0xFF), _na_i16(v[14], 100), _na_u(v[15], 100, 0xFFFF))))
        self.seq += 1
        if now >= self.next_pid:   # like rf_link.c: one axis every 1/3 s so the tuner's "on FC" column stays fresh
            self.next_pid = now + 1.0 / 3
            self._write(self._pid(PID, self.axis_rr))
            self.axis_rr = (self.axis_rr + 1) % 3
