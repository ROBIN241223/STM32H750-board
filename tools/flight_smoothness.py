#!/usr/bin/env python3
"""Score how smoothly avoidance flights move, from px4_x500.py CSV logs.

A "stall" is the vehicle crawling (< STALL_V m/s horizontally) during the
mission's horizontal phase (first WAYPOINT leg until LAND) while more than
NEAR_M from every waypoint the user planned (mission items and home): there it
has no reason to slow down, so it is the planner/smoother hesitating.
"Corner" samples turn faster than 15 deg/s; their mean speed shows whether turns
are flown through or braked into.

Usage: flight_smoothness.py DIR_OR_CSV... [--csv out.csv]
       (a DIR is a batch_fly.py output: every */flight.csv inside it)
"""
import glob, math, os, re, sys
import xml.etree.ElementTree as ET

STALL_V = 1.0
NEAR_M = 3.0
WORLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'gazebo_sim', 'worlds',
                     'obstacle_course.world.sdf')


def _pose(el):
    p = el.find('pose') if el is not None else None
    return [float(v) for v in p.text.split()] if p is not None else [0.0] * 6


def obstacles(world=WORLD):
    """Collision shapes of the world (box / cylinder / sphere), sim frame, yaw only."""
    out = []
    for mdl in ET.parse(world).getroot().iter('model'):
        if mdl.get('name') in ('ground_plane', 'landing_pad'):
            continue
        mp = _pose(mdl)
        for col in mdl.iter('collision'):
            cp = _pose(col)
            ca, sa = math.cos(mp[5]), math.sin(mp[5])
            cx = mp[0] + ca * cp[0] - sa * cp[1]
            cy = mp[1] + sa * cp[0] + ca * cp[1]
            g = col.find('geometry')
            box, cyl, sph = g.find('box'), g.find('cylinder'), g.find('sphere')
            if box is not None:
                sx, sy, sz = map(float, box.find('size').text.split())
                out.append(('box', cx, cy, mp[2] + cp[2], mp[5] + cp[5], sx, sy, sz))
            elif cyl is not None:
                out.append(('cyl', cx, cy, mp[2] + cp[2], float(cyl.find('radius').text),
                            float(cyl.find('length').text)))
            elif sph is not None:
                out.append(('sph', cx, cy, mp[2] + cp[2], float(sph.find('radius').text)))
    return out


def clearance(x, y, z, obs):
    """Distance from the vehicle centre to the nearest obstacle surface (m)."""
    best = 99.0
    for o in obs:
        if o[0] == 'box':
            _, cx, cy, cz, yaw, sx, sy, sz = o
            dx, dy = x - cx, y - cy
            u = math.cos(yaw) * dx + math.sin(yaw) * dy
            v = -math.sin(yaw) * dx + math.cos(yaw) * dy
            d = math.sqrt(max(abs(u) - sx / 2, 0) ** 2 + max(abs(v) - sy / 2, 0) ** 2 +
                          max(abs(z - cz) - sz / 2, 0) ** 2)
        elif o[0] == 'cyl':
            _, cx, cy, cz, r, ln = o
            d = math.hypot(max(math.hypot(x - cx, y - cy) - r, 0), max(abs(z - cz) - ln / 2, 0))
        else:
            _, cx, cy, cz, r = o
            d = max(math.sqrt((x - cx) ** 2 + (y - cy) ** 2 + (z - cz) ** 2) - r, 0)
        best = min(best, d)
    return best


def load(path):
    rows, events, cols = [], [], None
    for line in open(path, encoding='utf-8'):
        if line.startswith('# event '):
            p = line[8:].split(' ', 2)
            events.append((float(p[0]), p[1], p[2].strip() if len(p) > 2 else ''))
        elif line.startswith('#') or not line.strip():
            continue
        elif cols is None:
            cols = line.strip().split(',')
        else:
            rows.append(dict(zip(cols, map(float, line.split(',')))))
    return rows, events


def score(path):
    rows, events = load(path)
    m = {'flight': os.path.basename(os.path.dirname(path)) or path}
    summary = open(path).read().split('# summary ')[-1].split('\n')[0] if '# summary' in open(path).read() else ''
    m['landed'] = 'landed' in summary
    plan = next((d for _, k, d in events if k == 'qgc_mission'), '')
    # planned points in the CSV frame (x = N, y = -E)
    pts = [(0.0, 0.0)] + [(float(n), -float(e)) for c, n, e in
                          re.findall(r'(\d+)\(\w+\) N=(\S+) E=(\S+)', plan) if c in ('16', '18')]
    m['replans'] = sum(1 for _, k, _ in events if k == 'replan')
    m['blocked'] = sum(1 for _, k, _ in events if k.startswith('blocked') or k == 'decision')
    obs = obstacles()
    m['clear_min'] = min((clearance(r['x'], r['y'], r['z'], obs) for r in rows[::5] if r['z'] > 0.5),
                         default=float('nan'))
    moving = [r for r in rows if r['leg'] in (16, 18, 19, 20)]
    if len(moving) < 10:
        m.update(stall_s=float('nan'), stalls=0, v_mean=0, v_corner=float('nan'), jerk_p99=float('nan'), t_move=0)
        return m
    dt = (moving[-1]['t'] - moving[0]['t']) / max(1, len(moving) - 1)
    stall_s, stalls, in_stall = 0.0, 0, False
    corner_v, jerks = [], []
    prev = None
    for r in moving:
        v = math.hypot(r['vx'], r['vy'])
        far = min(math.hypot(r['x'] - px, r['y'] - py) for px, py in pts) > NEAR_M
        stall = far and v < STALL_V and r['leg'] in (16, 20)
        if stall:
            stall_s += dt
            if not in_stall:
                stalls += 1
        in_stall = stall
        if prev is not None and r['t'] > prev['t']:
            h = math.atan2(r['vy'], r['vx']); hp = math.atan2(prev['vy'], prev['vx'])
            rate = abs((h - hp + math.pi) % (2 * math.pi) - math.pi) / (r['t'] - prev['t'])
            if v > 0.3 and math.degrees(rate) > 15 and far:
                corner_v.append(v)
            jerks.append(math.hypot(r['acc_sp_x'] - prev['acc_sp_x'], r['acc_sp_y'] - prev['acc_sp_y'])
                         / (r['t'] - prev['t']))
        prev = r
    jerks.sort()
    m.update(stall_s=stall_s, stalls=stalls,
             v_mean=sum(math.hypot(r['vx'], r['vy']) for r in moving) / len(moving),
             v_corner=sum(corner_v) / len(corner_v) if corner_v else float('nan'),
             jerk_p99=jerks[int(0.99 * (len(jerks) - 1))] if jerks else float('nan'),
             t_move=moving[-1]['t'] - moving[0]['t'])
    return m


def main():
    paths, out = [], None
    a = sys.argv[1:]
    if '--csv' in a:
        out = a[a.index('--csv') + 1]
        del a[a.index('--csv'):a.index('--csv') + 2]
    for p in a:
        paths += sorted(glob.glob(os.path.join(p, '*', 'flight.csv'))) if os.path.isdir(p) else [p]
    keys = ['flight', 'landed', 't_move', 'v_mean', 'v_corner', 'stall_s', 'stalls', 'replans', 'blocked',
            'jerk_p99', 'clear_min']
    res = [score(p) for p in paths]
    fmt = lambda v: ('%.2f' % v) if isinstance(v, float) else str(v)
    print(' '.join('%-22s' % k if i == 0 else '%9s' % k for i, k in enumerate(keys)))
    for m in res:
        print(' '.join('%-22s' % fmt(m[k]) if i == 0 else '%9s' % fmt(m[k]) for i, k in enumerate(keys)))
    # per-plan means (plan = flight name after the number), then all flights
    groups = {}
    for m in res:
        groups.setdefault(m['flight'].split('-', 1)[-1], []).append(m)
    groups['ALL'] = res
    print('\n%-14s %3s %6s %7s %8s %8s %8s %9s' % ('plan', 'n', 'landed', 'v_mean', 'v_corner', 'stall_s', 'replans',
                                                  'clear_lo'))
    for g, ms in groups.items():
        avg = lambda k: sum(x[k] for x in ms if x[k] == x[k]) / max(1, sum(1 for x in ms if x[k] == x[k]))
        print('%-14s %3d %6d %7.2f %8.2f %8.2f %8.1f %9.2f' % (
            g, len(ms), sum(x['landed'] for x in ms), avg('v_mean'), avg('v_corner'), avg('stall_s'),
            avg('replans'), min(x['clear_min'] for x in ms)))
    if out:
        with open(out, 'w') as fh:
            fh.write(','.join(keys) + '\n')
            for m in res:
                fh.write(','.join(fmt(m[k]) for k in keys) + '\n')


if __name__ == '__main__':
    main()
