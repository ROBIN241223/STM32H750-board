"""360 deg horizontal range sensor for the Gazebo SIL.

GzLidar reads the gpu_lidar of the x500_nav model (worlds/obstacle_course).
LidarSim below is the fallback for worlds without that sensor:

Stands in for a real 2-D lidar / OBSTACLE_DISTANCE source. Every scan casts
rays in the horizontal plane at the vehicle altitude against the geometry of
the models that are in the world *right now* (asked from Gazebo through the
scene/info service, refreshed in the background, so obstacles spawned during a
flight show up). Only ranges leave this module: the onboard planner
(fc_planner.c) never sees the world description, exactly as with a real
sensor.  This is simulated sensor data, not a measurement.

Beams: body FRD angle k*step clockwise from the nose, k = 0..n-1.

The scene query runs in a child process: a gz-transport request holds the
Python GIL while it waits for Gazebo, which would stall the 100 Hz control
loop of px4_x500.py.
"""
import importlib
import math
import os
import random
import struct
import subprocess
import sys
import threading
import time

_scene_pb = importlib.import_module('gz.msgs.scene_pb2')
_empty_pb = importlib.import_module('gz.msgs.empty_pb2')
_laser_pb = importlib.import_module('gz.msgs.laserscan_pb2')

IGNORE = {'x500', 'ground_plane', 'landing_pad'}


def _qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def _qrot(q, v):
    w, x, y, z = q
    p = _qmul(_qmul(q, (0.0, v[0], v[1], v[2])), (w, -x, -y, -z))
    return p[1], p[2], p[3]


def _compose(parent, child):
    (pp, pq), (cp, cq) = parent, child
    r = _qrot(pq, cp)
    return (pp[0] + r[0], pp[1] + r[1], pp[2] + r[2]), _qmul(pq, cq)


def _pose(msg):
    p, o = msg.position, msg.orientation
    q = (o.w, o.x, o.y, o.z)
    if q == (0.0, 0.0, 0.0, 0.0):
        q = (1.0, 0.0, 0.0, 0.0)
    return (p.x, p.y, p.z), q


def _scene_server(world, period):
    """Child process: stream serialized gz.msgs.Scene, length-prefixed."""
    node = importlib.import_module('gz.transport').Node()
    out = sys.stdout.buffer
    parent = os.getppid()
    while os.getppid() == parent:      # stop with the controller
        ok, scene = node.request(f'/world/{world}/scene/info', _empty_pb.Empty(), _empty_pb.Empty,
                                 _scene_pb.Scene, 2000)
        if ok:
            data = scene.SerializeToString()
            out.write(struct.pack('<I', len(data)) + data)
            out.flush()
        time.sleep(period)


class GzLidar:
    """The x500_nav gpu_lidar (worlds/obstacle_course): Gazebo renders the
    beams, this only rebins the latest LaserScan to `beams` body-FRD sectors
    (nearest return per sector). Same scan() interface as LidarSim; x, y and
    yaw are unused because the sensor rides on the vehicle, while altitude,
    roll and pitch drop returns that hit the ground when the vehicle tilts."""
    GROUND_CLEARANCE_M = 0.3

    def __init__(self, topic='/x500/lidar/scan', beams=72, max_range=15.0):
        self.beams = beams
        self.step = 2.0 * math.pi / beams
        self.max_range = max_range
        self.latest = None
        self.stamp = 0.0
        self.node = importlib.import_module('gz.transport').Node()
        self.node.subscribe(_laser_pb.LaserScan, topic, self._on_scan)

    def _on_scan(self, msg):
        self.latest = msg
        self.stamp = time.monotonic()

    def wait(self, timeout_s):
        end = time.monotonic() + timeout_s
        while self.latest is None and time.monotonic() < end:
            time.sleep(0.05)
        return self.latest is not None

    def scan(self, x, y, z, yaw_enu, roll=0.0, pitch=0.0):
        """Ranges (m) per beam; -1 = nothing within max_range (or no fresh scan)."""
        msg = self.latest
        out = [-1.0] * self.beams
        if msg is None or time.monotonic() - self.stamp > 0.5:
            return out
        a0, da = msg.angle_min, msg.angle_step
        raw = [r if msg.range_min <= r < min(msg.range_max, self.max_range) else math.inf
               for r in msg.ranges]
        n = len(raw)
        for j in range(n):
            # median of 3 neighbouring beams: drops the single-beam spikes the
            # gpu_lidar renders on its cube-map seams (exactly 45/135/225/315 deg)
            r = sorted((raw[j - 1], raw[j], raw[(j + 1) % n]))[1]
            if r == math.inf:
                continue
            # LaserScan angles are FLU counter-clockwise; beams are FRD clockwise
            a = -(a0 + j * da)
            down = -math.sin(pitch) * math.cos(a) + math.sin(roll) * math.cos(pitch) * math.sin(a)
            if z - r * down < self.GROUND_CLEARANCE_M:
                continue                    # tilted beam reached the ground
            k = int(round(a / self.step)) % self.beams
            if out[k] < 0.0 or r < out[k]:
                out[k] = r
        return out

    def close(self):
        pass


class GzRange:
    """The x500_nav downward rangefinder (one gpu_lidar beam): metres to what
    is under the vehicle along the body z axis, NaN when stale or no return."""

    def __init__(self, topic='/x500/range_down'):
        self.value = math.nan
        self.stamp = 0.0
        self.node = importlib.import_module('gz.transport').Node()
        self.node.subscribe(_laser_pb.LaserScan, topic, self._on_scan)

    def _on_scan(self, msg):
        r = msg.ranges[0] if len(msg.ranges) else math.inf
        self.value = r if msg.range_min <= r < msg.range_max else math.nan
        self.stamp = time.monotonic()

    def read(self):
        return self.value if time.monotonic() - self.stamp < 0.5 else math.nan


class LidarSim:
    def __init__(self, world='quadcopter_world', beams=72, max_range=15.0,
                 noise=0.02, refresh_s=1.0):
        self.beams = beams
        self.step = 2.0 * math.pi / beams
        self.max_range = max_range
        self.noise = noise
        self.shapes = []
        self.names = set()
        self.lock = threading.Lock()
        self.proc = subprocess.Popen(
            [sys.executable, os.path.abspath(__file__), '--scene-server', world, str(refresh_s)],
            stdout=subprocess.PIPE)
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        pipe = self.proc.stdout
        while True:
            head = pipe.read(4)          # blocking read releases the GIL
            if len(head) < 4:
                return
            data = pipe.read(struct.unpack('<I', head)[0])
            try:
                self._load(_scene_pb.Scene.FromString(data))
            except Exception as exc:  # keep the last map on a bad message
                print(f'lidar_sim: scene update failed: {exc}', flush=True)

    def _load(self, scene):
        shapes, names = [], set()
        for model in scene.model:
            if model.name in IGNORE:
                continue
            mpose = _pose(model.pose)
            for link in model.link:
                lpose = _compose(mpose, _pose(link.pose))
                for vis in link.visual:
                    (cx, cy, cz), q = _compose(lpose, _pose(vis.pose))
                    g = vis.geometry
                    yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
                    if g.HasField('box'):
                        s = g.box.size
                        shapes.append(('box', cx, cy, cz, yaw, s.x / 2, s.y / 2, s.z / 2))
                    elif g.HasField('cylinder'):
                        shapes.append(('cyl', cx, cy, cz, 0.0, g.cylinder.radius, 0.0,
                                       g.cylinder.length / 2))
                    elif g.HasField('sphere'):
                        r = g.sphere.radius
                        shapes.append(('cyl', cx, cy, cz, 0.0, r, 0.0, r))
                    names.add(model.name)
        with self.lock:
            self.shapes, self.names = shapes, names

    @staticmethod
    def _ray_box(ox, oy, dx, dy, sh):
        _, cx, cy, _, yaw, hx, hy, _ = sh
        c, s = math.cos(-yaw), math.sin(-yaw)
        px, py = (ox - cx) * c - (oy - cy) * s, (ox - cx) * s + (oy - cy) * c
        vx, vy = dx * c - dy * s, dx * s + dy * c
        t0, t1 = -1e9, 1e9
        for p, v, h in ((px, vx, hx), (py, vy, hy)):
            if abs(v) < 1e-9:
                if abs(p) > h:
                    return None
                continue
            a, b = (-h - p) / v, (h - p) / v
            if a > b:
                a, b = b, a
            t0, t1 = max(t0, a), min(t1, b)
            if t0 > t1:
                return None
        if t1 < 0:
            return None
        return max(t0, 0.0)

    @staticmethod
    def _ray_cyl(ox, oy, dx, dy, sh):
        _, cx, cy, _, _, r, _, _ = sh
        fx, fy = ox - cx, oy - cy
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - r * r
        disc = b * b - c
        if disc < 0:
            return None
        t = -b - math.sqrt(disc)
        if t < 0:
            t = -b + math.sqrt(disc)
            if t < 0:
                return None
            return 0.0
        return t

    def scan(self, x, y, z, yaw_enu, roll=0.0, pitch=0.0):
        """Ranges (m) per beam; -1 = nothing within max_range. The rays stay level."""
        with self.lock:
            shapes = [s for s in self.shapes if abs(z - s[3]) <= s[7]]
        out = []
        for k in range(self.beams):
            a = yaw_enu - k * self.step          # FRD clockwise -> ENU counter-clockwise
            dx, dy = math.cos(a), math.sin(a)
            best = self.max_range
            for sh in shapes:
                t = self._ray_box(x, y, dx, dy, sh) if sh[0] == 'box' else self._ray_cyl(x, y, dx, dy, sh)
                if t is not None and t < best:
                    best = t
            if best < self.max_range:
                best = max(0.05, best + random.gauss(0.0, self.noise))
                out.append(best)
            else:
                out.append(-1.0)
        return out

    def close(self):
        self.proc.terminate()


if __name__ == '__main__' and len(sys.argv) == 4 and sys.argv[1] == '--scene-server':
    try:
        _scene_server(sys.argv[2], float(sys.argv[3]))
    except (BrokenPipeError, KeyboardInterrupt):    # controller exited first
        os._exit(0)
