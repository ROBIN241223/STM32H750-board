#!/usr/bin/env python3
"""Headless stand-in for QGroundControl, for automated checks only.

Does what QGC (PX4 firmware plugin) does with a .plan: mission upload
(MISSION_COUNT -> MISSION_REQUEST_INT -> MISSION_ITEM_INT -> MISSION_ACK),
download back for verification, then "Start Mission" = SET_MODE AUTO.MISSION
+ MAV_CMD_COMPONENT_ARM_DISARM.  Prints the vehicle track until it lands.

Like QGC it also watches MISSION_CURRENT.mission_id: when the vehicle
re-plans around an obstacle the id changes and the new route is downloaded.

Test hooks (not QGC features):
  --wall N,E,LEN,THICK,HEIGHT[,YAW_DEG]@SEQ  spawn a wall in Gazebo once
        MISSION_ITEM_REACHED SEQ arrives (an obstacle the plan did not know)
  --pause SEQ,SECONDS  1 s after MISSION_ITEM_REACHED SEQ press QGC "Pause"
        (DO_REPOSITION, NaN lat/lon: hold here), SECONDS later select Mission
  --decide C[,C...]  answer the vehicle's "no path" question with
        MAV_CMD_USER_1 (31010) param1 = C (1 continue, 2 land, 3 back, 4 home),
        as the DroneDecision.json action buttons do in QGC

Usage: python3 gcs_emulator.py PLAN [UDP_PORT=14551] [--wall ...] [--decide ...]
"""
import argparse, json, math, os, re, struct, subprocess, sys, time
os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil

ap = argparse.ArgumentParser()
ap.add_argument('plan')
ap.add_argument('port', nargs='?', type=int, default=14551)
ap.add_argument('--wall', action='append', default=[])
ap.add_argument('--decide', default='')
ap.add_argument('--pause', default='')
args = ap.parse_args()
plan = json.load(open(args.plan))
port = args.port
decisions = [int(c) for c in args.decide.split(',') if c]
walls = []
for spec in args.wall:
    geo, seq = spec.split('@')
    v = [float(x) for x in geo.split(',')]
    walls.append({'n': v[0], 'e': v[1], 'len': v[2], 'thick': v[3], 'h': v[4],
                  'yaw': v[5] if len(v) > 5 else 0.0, 'seq': int(seq)})
items = plan['mission']['items']
# test walls go to the Gazebo the vehicle flies in (GZ_PARTITION), the GUI one by default
GZ_ENV = dict(os.environ, GZ_IP='127.0.0.1', GZ_PARTITION=os.environ.get('GZ_PARTITION', 'stm32_h750_sim'))
GZ_WORLD = '/world/quadcopter_world'


def gz_service(name, reqtype, req):
    return subprocess.run(['gz', 'service', '-s', GZ_WORLD + name, '--reqtype', reqtype,
                           '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req],
                          env=GZ_ENV, capture_output=True, text=True).stdout.strip()


def remove_walls():
    # only the test walls that exist: removing a missing one makes Gazebo log
    # "Entity named [test_wall_N] ... not found" for every N
    out = subprocess.run(['gz', 'model', '--list'], env=GZ_ENV, capture_output=True,
                         text=True, timeout=10).stdout
    for name in re.findall(r'^\s*-\s*(test_wall_\d+)\s*$', out, re.M):
        gz_service('/remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL')


def spawn_wall(k, w):
    # sim axes: x = north, y = -east; the wall length runs east-west at yaw 0
    sdf = (f'<sdf version="1.9"><model name="test_wall_{k}"><static>true</static><link name="l">'
           f'<collision name="c"><geometry><box><size>{w["thick"]} {w["len"]} {w["h"]}</size></box></geometry></collision>'
           f'<visual name="v"><geometry><box><size>{w["thick"]} {w["len"]} {w["h"]}</size></box></geometry>'
           f'<material><diffuse>0.8 0.2 0.2 1</diffuse></material></visual></link></model></sdf>')
    req = ('sdf: ' + json.dumps(sdf) +
           f' pose: {{position: {{x: {w["n"]}, y: {-w["e"]}, z: {w["h"] / 2}}}'
           f' orientation: {{z: {math.sin(math.radians(-w["yaw"]) / 2)}, w: {math.cos(math.radians(-w["yaw"]) / 2)}}}}}')
    out = gz_service('/create', 'gz.msgs.EntityFactory', req)
    print('SPAWN test_wall_%d N=%+.1f E=%+.1f len=%.1f h=%.1f -> %s' % (
        k, w['n'], w['e'], w['len'], w['h'], out.replace('\n', ' ')), flush=True)


def mission_id_of(msg):
    """MISSION_CURRENT.mission_id (MAVLink 2 extension, not in pymavlink 2.4.50)."""
    buf = msg.get_msgbuf()
    if buf[0] != 0xFD:
        return 0
    payload = bytes(buf[10:10 + buf[1]]) + bytes(18)
    return struct.unpack_from('<I', payload, 6)[0]
m = mavutil.mavlink_connection(f'udpin:0.0.0.0:{port}', source_system=255, source_component=190)
mav = mavutil.mavlink


def hb():
    m.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)


remove_walls()
print('waiting for vehicle heartbeat ...', flush=True)
while True:
    hb()
    msg = m.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
    if msg and msg.get_srcSystem() == 1:
        break
print('vehicle autopilot=%d custom_mode=0x%08x' % (msg.autopilot, msg.custom_mode), flush=True)

# ---- upload (QGC PlanManager: 1.5 s ack timeout, up to 5 retries)
m.mav.mission_count_send(1, 1, len(items), 0)
retries = 0
last_rx = time.time()
while True:
    msg = m.recv_match(type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'], blocking=True, timeout=0.5)
    if msg is None:
        if time.time() - last_rx > 1.5:
            retries += 1
            if retries > 5:
                sys.exit('upload timeout')
            print('upload: no reply, resend MISSION_COUNT (retry %d)' % retries, flush=True)
            m.mav.mission_count_send(1, 1, len(items), 0)
            last_rx = time.time()
        continue
    last_rx = time.time()
    if msg.get_type() == 'MISSION_ACK':
        print('MISSION_ACK type', msg.type, flush=True)
        if msg.type != 0:
            sys.exit('upload rejected')
        break
    it = items[msg.seq]
    p = [float('nan') if v is None else float(v) for v in it['params']]
    m.mav.mission_item_int_send(1, 1, msg.seq, it['frame'], it['command'], 0, 1,
                                p[0], p[1], p[2], p[3], int(round(p[4] * 1e7)), int(round(p[5] * 1e7)), p[6], 0)

# ---- download back (what QGC shows after reconnect / after a vehicle change)
def download(title):
    m.mav.mission_request_list_send(1, 1, 0)
    msg = m.recv_match(type='MISSION_COUNT', blocking=True, timeout=3)
    print('%s: count %s' % (title, msg.count if msg else None), flush=True)
    for seq in range(msg.count if msg else 0):
        m.mav.mission_request_int_send(1, 1, seq, 0)
        r = m.recv_match(type='MISSION_ITEM_INT', blocking=True, timeout=2)
        if r is None:
            print('  dl seq %d timeout' % seq, flush=True)
            continue
        n = math.radians(r.x / 1e7 - 47.397742) * 6378137.0 if r.x else 0.0
        e = (math.radians(r.y / 1e7 - 8.545594) * 6378137.0 * math.cos(math.radians(47.397742))
             if r.y else 0.0)
        print('  dl seq %d cmd %d N=%+6.2f E=%+6.2f alt %.1f' % (r.seq, r.command, n, e, r.z), flush=True)
    m.mav.mission_ack_send(1, 1, 0)


download('download')

time.sleep(1.0)
# ---- Start Mission (PX4FirmwarePlugin::startMission): mode then arm
m.mav.set_mode_send(1, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, (4 << 16) | (4 << 24))
t0 = time.time()
while time.time() - t0 < 1.0:
    msg = m.recv_match(type='HEARTBEAT', blocking=True, timeout=0.2)
    if msg and msg.get_srcSystem() == 1 and msg.custom_mode == ((4 << 16) | (4 << 24)):
        print('mode AUTO.MISSION confirmed in %.2f s' % (time.time() - t0), flush=True)
        break
else:
    sys.exit('mode change not confirmed within 1 s (QGC would refuse)')
m.mav.command_long_send(1, 1, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
t0 = time.time()
while time.time() - t0 < 1.0:
    msg = m.recv_match(type='HEARTBEAT', blocking=True, timeout=0.2)
    if msg and msg.get_srcSystem() == 1 and msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED:
        print('armed confirmed in %.2f s' % (time.time() - t0), flush=True)
        break
else:
    sys.exit('arm not confirmed within 1 s (QGC would refuse)')

# ---- monitor
last_hb = last_pr = 0
known_id = None
decide_at = None
spawned = set()
pause_seq, pause_s = ((int(args.pause.split(',')[0]), float(args.pause.split(',')[1]))
                      if args.pause else (None, 0.0))
pause_at = resume_at = None
while True:
    if pause_at is not None and time.time() >= pause_at:
        pause_at = None
        resume_at = time.time() + pause_s
        nan = float('nan')
        # what QGC's PX4 plugin sends for Pause
        print('GCS -> Pause: DO_REPOSITION (192) lat/lon NaN', flush=True)
        m.mav.command_long_send(1, 1, 192, 0, -1, mav.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, nan, nan, nan, nan)
    if resume_at is not None and time.time() >= resume_at:
        resume_at = None
        print('GCS -> Mission mode (resume)', flush=True)
        m.mav.set_mode_send(1, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, (4 << 16) | (4 << 24))
    if time.time() - last_hb > 1:
        hb(); last_hb = time.time()
    msg = m.recv_match(blocking=True, timeout=1)
    if msg is None:
        continue
    k = msg.get_type()
    if decide_at is not None and time.time() >= decide_at:
        decide_at = None
        choice = decisions.pop(0)
        print('GCS -> MAV_CMD_USER_1 (31010) param1=%d' % choice, flush=True)
        m.mav.command_long_send(1, 1, 31010, 0, choice, 0, 0, 0, 0, 0, 0)
    if k == 'MISSION_CURRENT':
        mid = mission_id_of(msg)
        if known_id is None:
            known_id = mid
            print('MISSION_CURRENT seq %d mission_id %08x' % (msg.seq, mid), flush=True)
        elif mid != known_id:
            known_id = mid
            print('MISSION_CURRENT seq %d: mission_id doi -> %08x, tai lai quy dao' % (msg.seq, mid), flush=True)
            download('QUY DAO MOI tu drone')
    elif k == 'MISSION_ITEM_REACHED':
        print('MISSION_ITEM_REACHED', msg.seq, flush=True)
        if pause_seq is not None and msg.seq == pause_seq:
            pause_seq = None
            pause_at = time.time() + 1.0
        for kw, w in enumerate(walls):
            if w['seq'] == msg.seq and kw not in spawned:
                spawned.add(kw)
                spawn_wall(kw, w)
    elif k == 'COMMAND_ACK':
        print('COMMAND_ACK cmd %d result %d' % (msg.command, msg.result), flush=True)
    elif k == 'STATUSTEXT':
        print('STATUSTEXT [%d] %s' % (msg.severity, msg.text), flush=True)
        if 'landed and disarmed' in msg.text:
            # a one-shot controller (GZ_LOG set) exits right after this, before a disarmed HEARTBEAT
            print('vehicle disarmed -> done', flush=True)
            break
        if msg.text.startswith('Chon:') and decisions and decide_at is None:
            decide_at = time.time() + 3.0     # operator reads the question
    elif k == 'GLOBAL_POSITION_INT' and time.time() - last_pr > 2:
        last_pr = time.time()
        n = math.radians(msg.lat / 1e7 - 47.397742) * 6378137.0
        e = math.radians(msg.lon / 1e7 - 8.545594) * 6378137.0 * math.cos(math.radians(47.397742))
        print('pos N=%+6.2f E=%+6.2f alt=%5.2f' % (n, e, msg.relative_alt / 1000), flush=True)
    elif k == 'HEARTBEAT' and msg.get_srcSystem() == 1:
        if not msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED:
            print('vehicle disarmed -> done', flush=True)
            break
remove_walls()
