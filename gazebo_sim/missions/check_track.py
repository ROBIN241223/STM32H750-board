#!/usr/bin/env python3
"""Compare a Gazebo SIL flight CSV with the QGC mission it flew.

Reads the CSV written by controller/px4_x500.py (sim pose x, y, z + events);
the mission comes from the 'qgc_mission' event the adapter logs on upload.
Axes: N = sim x, E = -sim y (same as the navigator and the QGC map).

For every leg it reports how far the vehicle was from the commanded path:
  WAYPOINT/TAKEOFF/RTL/LAND: cross-track error to the straight segment from
      the previous point, and the closest approach to the goal point
  LOITER: distance from the circle (|r - R|) while on the circle, the turn
      direction and the angle travelled
After an onboard re-plan ('replan' event) the firmware rounds the corners and
swings smoothly onto the new route, so those legs are checked against the
setpoints it commanded (within SP_WINDOW_S), not the straight lines; --wall (same spec as gcs_emulator.py)
also reports the closest approach to each spawned obstacle.
Usage: python3 check_track.py [FLIGHT.csv] [--wall N,E,LEN,THICK,H[,YAW]]
"""
import csv, glob, math, os, re, sys

NAME = {16: 'WAYPOINT', 18: 'LOITER', 19: 'LOITERTIME', 20: 'RTL', 21: 'LAND', 22: 'TAKEOFF'}


def load(path):
    rows, events = [], []
    with open(path) as f:
        lines = f.read().splitlines()
    header = None
    for ln in lines:
        if ln.startswith('#'):
            m = re.match(r'#\s*event\s+([-\d.]+)\s+(\S+)\s*(.*)', ln)
            if m:
                events.append((float(m.group(1)), m.group(2), m.group(3)))
            continue
        if header is None:
            header = next(csv.reader([ln]))
            continue
        vals = next(csv.reader([ln]))
        if len(vals) != len(header):
            continue
        rows.append(dict(zip(header, vals)))
    return rows, events


def seg_dist(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 < 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def wall_dist(n, e, w):
    """Distance from (n, e) to a wall rectangle (length along east at yaw 0)."""
    a = math.radians(w['yaw'])
    dn, de = n - w['n'], e - w['e']
    u = dn * math.cos(a) + de * math.sin(a)       # across the wall
    v = -dn * math.sin(a) + de * math.cos(a)      # along the wall
    du = max(abs(u) - w['thick'] / 2, 0.0)
    dv = max(abs(v) - w['len'] / 2, 0.0)
    return math.hypot(du, dv)


WALLS = []
SP_WINDOW_S = 2.0


def path_dist(p, sps):
    """Distance from the vehicle to the path its setpoint drew around that time."""
    near = [s for s in sps if abs(s[0] - p[0]) <= SP_WINDOW_S]
    return min(seg_dist((p[1], p[2]), a[1:], b[1:]) for a, b in zip(near, near[1:])) if len(near) > 1 else math.inf


def main():
    argv = [a for a in sys.argv[1:]]
    while '--wall' in argv:
        k = argv.index('--wall')
        v = [float(x) for x in argv[k + 1].split('@')[0].split(',')]
        WALLS.append({'n': v[0], 'e': v[1], 'len': v[2], 'thick': v[3], 'h': v[4],
                      'yaw': v[5] if len(v) > 5 else 0.0})
        del argv[k:k + 2]
    sys.argv[1:] = argv
    if len(sys.argv) > 1:
        path = sys.argv[1]
    else:   # newest log of a QGC flight
        logs = sorted(glob.glob(os.path.join(os.path.dirname(__file__), '..', 'logs', 'flight-*.csv')),
                      key=os.path.getmtime, reverse=True)
        path = next(p for p in logs if 'qgc_mission' in open(p).read())
    rows, events = load(path)
    print('log:', os.path.abspath(path), '| rows', len(rows), '| events', len(events))
    # mission revisions: the uploaded plan, then every onboard re-plan
    revs = []
    for t, name, detail in events:
        if name in ('qgc_mission', 'replan'):
            body = detail.split(' | ', 1)[1] if name == 'replan' else detail
            mission = []
            for part in body.split(' | '):
                m = re.match(r'(\d+)\((\w+)(\*?)\) N=([-\d.]+) E=([-\d.]+) alt=([-\d.]+) r=([-\w.]+)', part)
                mission.append((int(m.group(1)), float(m.group(4)), float(m.group(5)),
                                float(m.group(6)), float(m.group(7)), m.group(3) == '*'))
            revs.append((0.0 if name == 'qgc_mission' else t, mission))
    if not revs:
        sys.exit('no qgc_mission event in log')
    for t, name, detail in events:
        if name not in ('leg',):
            print('  event %7.1fs %s %s' % (t, name, detail[:160]))
    # a "segment" = (revision, leg index) flown between two leg/replan events
    marks = []
    for t, n, d in events:
        if n == 'leg':
            marks.append((t, int(re.search(r'idx=(\d+)', d).group(1))))
    def seg_at(t):
        rv = max(k for k, (t0, _) in enumerate(revs) if t0 <= t or k == 0)
        i = 0
        for tt, ii in marks:
            if t >= tt:
                i = ii
        return rv, i
    per = {}
    sps = []            # commanded (t, N, E); the log holds sp_x = -N, sp_y = -E
    for r in rows:
        try:
            t = float(r['t']); n = float(r['x']); e = -float(r['y']); z = float(r['z'])
        except (KeyError, ValueError):
            continue
        if r.get('sp_x') and r.get('sp_y'):
            sps.append((t, -float(r['sp_x']), -float(r['sp_y'])))
        per.setdefault(seg_at(t), []).append((t, n, e, z, float(r['roll_deg']), float(r['pitch_deg'])))
    track = [p for k in sorted(per) for p in per[k]]
    ok = True
    prev = (0.0, 0.0)
    for (rv, i) in sorted(per):
        mission = revs[rv][1]
        pts = per[(rv, i)]
        if i >= len(mission):
            continue
        cmd, N, E, alt, rad, detour = mission[i]
        superseded = (rv + 1 < len(revs) and pts[-1][0] >= revs[rv + 1][0] - 0.2)
        name = NAME.get(cmd, str(cmd)) + ('*' if detour else '')
        tilt = max(max(abs(p[4]), abs(p[5])) for p in pts)
        t0, t1 = pts[0][0], pts[-1][0]
        tag = 'r%d #%d' % (rv, i)
        if cmd in (18, 19):
            R = abs(rad)
            dr = [abs(math.hypot(p[1] - N, p[2] - E) - R) for p in pts]
            k0 = next((k for k, d in enumerate(dr) if d < 1.0), len(dr))
            on = dr[k0:]
            ang = 0.0
            for a, b in zip(pts[k0:], pts[k0 + 1:]):
                pa = math.atan2(a[2] - E, a[1] - N); pb = math.atan2(b[2] - E, b[1] - N)
                ang += math.atan2(math.sin(pb - pa), math.cos(pb - pa))
            want = 'CW' if rad >= 0 else 'CCW'
            got = 'CW' if ang > 0 else 'CCW'
            maxdr = max(on) if on else float('nan')
            good = bool(on) and maxdr < 1.5 and want == got
            ok &= good
            print('%-6s %-10s c=(%+.1f,%+.1f) R=%.1f %s | %5.1f-%5.1fs | |r-R| max %.2f m mean %.2f m | '
                  'quay %s %.0f deg (%.2f vong) | tilt max %.1f deg  %s' % (
                      tag, name, N, E, R, want, t0, t1, maxdr, sum(on) / max(len(on), 1), got,
                      math.degrees(abs(ang)), abs(ang) / 2 / math.pi, tilt, 'OK' if good else 'FAIL'))
            prev = (pts[-1][1], pts[-1][2])
            continue
        if cmd == 20:
            N, E = 0.0, 0.0
        if math.hypot(pts[0][1] - prev[0], pts[0][2] - prev[1]) > 1.5:
            prev = (pts[0][1], pts[0][2])     # leg entered mid-way (re-plan / decision)
        if rv > 0:
            xt = max(path_dist(p, sps) for p in pts)
        else:
            xt = max(seg_dist((p[1], p[2]), prev, (N, E)) for p in pts)
        closest = min(math.hypot(p[1] - N, p[2] - E) for p in pts)
        if superseded:
            good = xt < 1.5
            verdict = 'thay the boi quy dao moi' + ('' if good else ' FAIL')
        else:
            good = xt < 1.5 and (detour or closest < 1.0)     # detour corners are rounded, only mission points must be reached
            verdict = 'OK' if good else 'FAIL'
        ok &= good
        print('%-6s %-10s goal=(%+.1f,%+.1f) alt=%.1f | %5.1f-%5.1fs | lech duong max %.2f m | '
              'cach dich min %.2f m | z cuoi %.2f | tilt max %.1f deg  %s' % (
                  tag, name, N, E, alt, t0, t1, xt, closest, pts[-1][3], tilt, verdict))
        prev = (N, E) if not superseded else (pts[-1][1], pts[-1][2])
    for w in WALLS:
        clear = min(wall_dist(p[1], p[2], w) for p in track if p[3] < w['h'] + 0.5)
        good = clear > 0.5
        ok &= good
        print('vat can N=%+.1f E=%+.1f dai %.1f m: khoang cach gan nhat %.2f m  %s' % (
            w['n'], w['e'], w['len'], clear, 'OK' if good else 'VA CHAM/QUA SAT'))
    print('KET LUAN:', 'BAY DUNG MISSION' if ok else 'CO CHANG BAY SAI')


main()
