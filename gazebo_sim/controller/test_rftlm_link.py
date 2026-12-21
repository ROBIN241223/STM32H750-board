#!/usr/bin/env python3
"""Self-check for rftlm_link.py: a second tuner can attach after the first one left
(the first one's exclusive lock stays on its pty), and SET_PID reaches the gains.
    python3 gazebo_sim/controller/test_rftlm_link.py"""
import fcntl, os, struct, sys, tempfile, termios, time

os.environ['XDG_RUNTIME_DIR'] = tempfile.mkdtemp()
os.environ['GZ_PARTITION'] = 'selftest'
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rftlm_link import RftlmLink, frame, SET_PID, ACK


class Gains:
    def __init__(self):
        self.gain_rate_p, self.gain_rate_i, self.gain_rate_d = [0.1] * 3, [0.0] * 3, [0.0] * 3


def tuner_open(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    fcntl.ioctl(fd, termios.TIOCEXCL)   # what QSerialPort does
    return fd


def read_all(fd):
    out = b''
    for _ in range(20):
        try:
            out += os.read(fd, 4096)
        except BlockingIOError:
            time.sleep(0.01)
    return out


g = Gains()
link = RftlmLink(g)
sp = {'att': (0, 0, 0), 'pos': (0, 0, 0), 'vel': (0, 0, 0), 'mode': 0, 'guard': 0}
args = ([0.5] * 4, (1.0, 2.0, 3.0), True, True, [0.0] * 16, sp, [0.0] * 9 + [float('nan')] * 2 + [255, 255] + [float('nan')] * 3)

link.poll(0.0)                                  # no tuner yet: stays on its first pty
a = tuner_open(link.path)
link.poll(0.1)
link.send(0.1, *args)
assert b'\xA5\x5A\x01' in read_all(a), 'tuner 1 gets telemetry'
os.write(a, frame(SET_PID, struct.pack('<Bfff', 1, 0.3, 0.05, 0.002)))
time.sleep(0.05)
link.poll(0.2)
assert abs(g.gain_rate_p[1] - 0.3) < 1e-6 and abs(g.gain_rate_d[1] - 0.002) < 1e-6, 'SET_PID applied'
assert bytes([0xA5, 0x5A, ACK, 3, SET_PID, 0, 1]) in read_all(a), 'ACK OK sent'
os.close(a)                                     # tuner 1 quits, its TIOCEXCL stays on that pty
link.poll(0.3)                                  # -> a fresh pty (the kernel may reuse the number)
b = tuner_open(link.path)                       # tuner 2 must get in (was EBUSY before the fix)
link.poll(0.4)
link.send(0.5, *args)
assert b'\xA5\x5A\x01' in read_all(b), 'tuner 2 gets telemetry'
link.close()
assert not os.path.lexists(link.path)
print('test_rftlm_link: OK')
