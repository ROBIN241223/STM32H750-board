"""Draws the onboard avoidance state in the Gazebo GUI (SIL display only).

  route     green line   - the route the navigator flies (Hybrid A* path
                           pulled tight by the elastic band, mission points)
  push      red line     - the repulsion ("magnet") offset on the setpoint, x3
  obstacles orange dots  - occupied cells of the onboard lidar map
  slam_map  blue dots    - the SLAM map (GZ_SLAM=1)
  slam_path magenta line - where the SLAM thinks the drone flew
  true_path white line   - where it really flew (Gazebo pose)

Gazebo's /marker service is called from a child process: a gz-transport
request holds the Python GIL while it waits, which would stall the control
loop (same reason as lidar_sim's scene server). The parent writes one JSON
line per marker into a NON-blocking pipe and drops the frame when the pipe
is full: drawing must never hold up the motors (without a GUI the request
times out and a blocking pipe once froze the control loop for 5 s). The
child keeps only the newest frame of each layer. Positions are NED (north,
east, down), converted to the world frame (x = north, y = -east, z = up).
"""
import importlib
import json
import os
import subprocess
import sys
import threading

GREEN = (0.1, 0.9, 0.2)
RED = (1.0, 0.1, 0.1)
ORANGE = (1.0, 0.55, 0.0)
BLUE = (0.1, 0.45, 1.0)
MAGENTA = (1.0, 0.1, 0.9)
WHITE = (0.95, 0.95, 0.95)


class MarkerViz:
    def __init__(self):
        self.proc = subprocess.Popen([sys.executable, os.path.abspath(__file__), '--marker-server'],
                                     stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)
        os.set_blocking(self.proc.stdin.fileno(), False)

    def _send(self, ns, kind, color, pts, size):
        data = (json.dumps({'ns': ns, 'type': kind, 'color': color,
                            'pts': [[round(v, 2) for v in p] for p in pts], 'size': size}) + '\n').encode()
        try:
            os.write(self.proc.stdin.fileno(), data)   # a cut frame is discarded by the child
        except (BlockingIOError, BrokenPipeError, OSError):
            pass                                       # pipe full / child gone: skip this frame

    def route(self, ned_points):
        self._send('route', 'LINE_STRIP', GREEN, ned_points, 0.08)

    def push(self, n, e, alt, push_n, push_e):
        self._send('push', 'LINE_LIST', RED, [(n, e, -alt), (n + 3 * push_n, e + 3 * push_e, -alt)], 0.1)

    def obstacles(self, ne_points, alt):
        self._send('obstacles', 'POINTS', ORANGE, [(n, e, -alt) for n, e in ne_points], 0.25)

    def slam(self, map_ne, alt, slam_path, true_path):
        self._send('slam_map', 'POINTS', BLUE, [(n, e, -alt) for n, e in map_ne], 0.15)
        if len(slam_path) > 1:
            self._send('slam_path', 'LINE_STRIP', MAGENTA, slam_path, 0.08)
            self._send('true_path', 'LINE_STRIP', WHITE, true_path, 0.05)

    def close(self):
        self.proc.terminate()


def _marker_server():
    marker_pb = importlib.import_module('gz.msgs.marker_pb2')
    empty_pb = importlib.import_module('gz.msgs.empty_pb2')
    node = importlib.import_module('gz.transport').Node()
    parent = os.getppid()
    latest = {}
    cond = threading.Condition()

    def reader():                 # newest frame per layer; older ones are dropped
        buf = b''
        while True:
            chunk = os.read(0, 65536)
            if not chunk:
                os._exit(0)
            buf += chunk
            *lines, buf = buf.split(b'\n')
            with cond:
                for ln in lines:
                    try:
                        req = json.loads(ln)
                    except ValueError:
                        continue              # a frame cut by a full pipe
                    latest[req['ns']] = req
                cond.notify()

    threading.Thread(target=reader, daemon=True).start()
    while os.getppid() == parent:
        with cond:
            while not latest:
                cond.wait(1.0)
                if os.getppid() != parent:
                    return
            req = latest.pop(next(iter(latest)))
        m = marker_pb.Marker()
        m.ns = req['ns']
        m.id = 1
        m.action = marker_pb.Marker.ADD_MODIFY
        m.type = getattr(marker_pb.Marker, req['type'])
        m.scale.x = m.scale.y = m.scale.z = req['size']
        r, g, b = req['color']
        for c in (m.material.ambient, m.material.diffuse, m.material.emissive):
            c.r, c.g, c.b, c.a = r, g, b, 1.0
        for n, e, d in req['pts']:
            p = m.point.add()
            p.x, p.y, p.z = n, -e, -d
        node.request('/marker', m, marker_pb.Marker, empty_pb.Empty, 500)


if __name__ == '__main__' and sys.argv[1:] == ['--marker-server']:
    try:
        _marker_server()
    except (BrokenPipeError, KeyboardInterrupt):
        os._exit(0)
