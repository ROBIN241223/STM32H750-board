#!/usr/bin/env python3
"""Score gauntlet flights (gazebo_sim/missions/gauntlet.plan) test by test.

Usage: gauntlet_score.py FLIGHT.csv|DIR [...]   (DIR: every */flight.csv of a gauntlet)

Each test passes when its waypoints are reached in order and its own check
holds; a flight scores the number of tests passed (of 10) plus the
flight_smoothness metrics (stall, corner speed, clearance) of the whole flight.
"""
import glob, math, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flight_smoothness as fs

# plan waypoints (N, E, alt), as make_plan.py writes them
WP = [(8, 6, 5), (20, 9, 5), (20, -2, 5), (31.5, -9, 5), (40.5, -6.5, 5), (40.5, -17, 5),
      (22, -20, 5), (14.5, -20, 5), (14.5, -9, 5), (8, 0, 12), (24, 0, 12), (-6, 7, 2.5),
      (-30, 13, 2.5), (-8, 19, 2.5), (-30, 25, 2.5), (-6, 27, 5)]
TOWER = (0.0, 20.0, 4.5)        # orbit centre N, E and radius
REACH_M = 1.5
MIN_CLEAR = 0.5                 # m, vehicle centre to an obstacle surface (frame 0.35)


def ne(r):
    return r['x'], -r['y']


def arrivals(rows):
    """index of the row where each waypoint is first reached, in order (None: never)"""
    out, k = [], 0
    for w in WP:
        hit = None
        while k < len(rows):
            n, e = ne(rows[k])
            if math.hypot(n - w[0], e - w[1]) < REACH_M and abs(rows[k]['z'] - w[2]) < 1.0:
                hit = k
                break
            k += 1
        out.append(hit)
        if hit is None:
            break
    return out + [None] * (len(WP) - len(out))


def seg(rows, arr, a, b):
    """rows from waypoint a (index into WP, -1 = start) to waypoint b"""
    i = 0 if a < 0 else arr[a]
    j = arr[b]
    return rows[i:j + 1] if (i is not None and j is not None) else []


def stall(rs):
    return sum(0.04 for r in rs if math.hypot(r['vx'], r['vy']) < 1.0 and r['leg'] == 16 and
               min(math.hypot(ne(r)[0] - w[0], ne(r)[1] - w[1]) for w in WP) > 3.0)


def score(path):
    rows, ev = fs.load(path)
    obs = fs.obstacles()
    clear = lambda rs: min((fs.clearance(r['x'], r['y'], r['z'], obs) for r in rs[::3]), default=float('nan'))
    near = lambda rs, n, e: min((math.hypot(ne(r)[0] - n, ne(r)[1] - e) for r in rs), default=99.0)
    arr = arrivals(rows)
    tests = []

    def test(name, a, b, check, info):
        rs = seg(rows, arr, a, b)
        ok = bool(rs) and check(rs) and clear(rs) >= MIN_CLEAR
        t = (rs[-1]['t'] - rs[0]['t']) if rs else float('nan')
        tests.append((name, ok, t, clear(rs) if rs else float('nan'), stall(rs) if rs else float('nan'),
                      info(rs) if rs else 'not reached'))

    # gaps on a waypoint are checked to the next waypoint: "reached" is 1.5 m before it
    test('poles 3.2 m gap', 0, 2, lambda rs: near(rs, 20, 9) < 1.0,
         lambda rs: 'gap centre %.2f m' % near(rs, 20, 9))
    test('hairpin 150 deg', 1, 2, lambda rs: True,
         lambda rs: 'min v %.2f m/s' % min(math.hypot(r['vx'], r['vy']) for r in rs[len(rs) // 4:]))
    test('3 m gap city_0/1', 2, 3, lambda rs: True, lambda rs: '')
    test('3 m gap city_1/4', 3, 5, lambda rs: near(rs, 40.5, -6.5) < 1.0,
         lambda rs: 'off gap %.2f m' % near(rs, 40.5, -6.5))
    # the hold: the 3 s before the vehicle leaves the point (last row within 0.5 m of it)
    s78 = seg(rows, arr, 7, 8)
    d8 = [math.hypot(ne(r)[0] - 14.5, ne(r)[1] + 20) for r in s78]
    last = max((i for i, d in enumerate(d8) if d < 0.5), default=None)
    hold = [d for r, d in zip(s78, d8) if last is not None and s78[last]['t'] - 3.0 <= r['t'] <= s78[last]['t']]
    herr = max(hold, default=99.0)
    test('corridor + 3 s hold', 5, 7, lambda rs: herr < 0.5, lambda rs: 'hold error %.2f m' % herr)
    test('3 m door', 7, 8, lambda rs: near(rs, 14.5, -14) < 1.0,
         lambda rs: 'door centre %.2f m' % near(rs, 14.5, -14))
    over = lambda rs: [r for r in rs if abs(ne(r)[0] - 15) < 2.5 and abs(ne(r)[1]) < 4.5]
    test('climb over 10 m block', 8, 10, lambda rs: bool(over(rs)) and min(r['z'] for r in over(rs)) > 10.5,
         lambda rs: 'lowest over it %.1f m' % min((r['z'] for r in over(rs)), default=float('nan')))
    test('dive + forest zig-zag', 10, 14,
         lambda rs: all(abs(r['z'] - 2.5) < 0.7 for r in rs if ne(r)[0] < -9),
         lambda rs: 'alt %.1f-%.1f m in the trees' % (min((r['z'] for r in rs if ne(r)[0] < -9), default=0),
                                                      max((r['z'] for r in rs if ne(r)[0] < -9), default=0)))
    orb = [r for r in rows if r['leg'] == 18]
    rad = [math.hypot(ne(r)[0] - TOWER[0], ne(r)[1] - TOWER[1]) for r in orb]
    # the way in ends where the vehicle stops on the circle; the circle follows
    on = next((i for i, (r, x) in enumerate(zip(orb, rad))
               if math.hypot(r['vx'], r['vy']) < 0.3 and abs(x - TOWER[2]) < 1.2), len(rad))
    rerr = [abs(x - TOWER[2]) for x in rad[on:]]
    entry = TOWER[2] - min(rad[:on + 1], default=TOWER[2])     # cut in towards the tower
    tests.append(('orbit 3.3 m off tower', bool(orb) and max(rerr, default=99) < 0.6 and entry < 0.5 and
                  clear(orb) >= MIN_CLEAR,
                  (orb[-1]['t'] - orb[0]['t']) if orb else float('nan'), clear(orb) if orb else float('nan'),
                  0.0, 'radius error max %.2f m, cut in %.2f m on the way in' % (max(rerr, default=float('nan')),
                                                                                  max(entry, 0.0))))
    landed = 'landed' in open(path).read().split('# summary')[-1]
    td = next((t for t, k, d in ev if k == 'touchdown'), None)
    pad = next((r for r in rows if td is not None and r['t'] >= td), None)
    perr = math.hypot(*ne(pad)) if pad else 99.0
    tests.append(('RTL + landing', landed and perr < 0.5, float('nan'), float('nan'), 0.0,
                  'on the pad %.2f m off' % perr if pad else 'no touchdown'))
    return tests, fs.score(path)


def main():
    paths = []
    for a in sys.argv[1:]:
        paths += sorted(glob.glob(os.path.join(a, '*gauntlet*/flight.csv'))) if os.path.isdir(a) else [a]
    if not paths:
        sys.exit(__doc__)
    totals = []
    for p in paths:
        tests, m = score(p)
        passed = sum(1 for t in tests if t[1])
        totals.append((passed, m))
        print('== %s  %d/%d tests  stall %.1f s  v_corner %.2f m/s  clear_min %.2f m  t_move %.0f s' %
              (m['flight'], passed, len(tests), m['stall_s'], m['v_corner'], m['clear_min'], m['t_move']))
        for name, ok, t, c, st, info in tests:
            print('   %-24s %s  %5.1f s  clear %4.2f  stall %4.1f  %s' % (name, 'PASS' if ok else 'FAIL', t, c, st, info))
    if len(totals) > 1:
        n = len(totals)
        print('ALL %d flights: %.1f tests passed, stall %.1f s, v_corner %.2f, clear_min %.2f' % (
            n, sum(t[0] for t in totals) / n, sum(t[1]['stall_s'] for t in totals) / n,
            sum(t[1]['v_corner'] for t in totals) / n, min(t[1]['clear_min'] for t in totals)))


if __name__ == '__main__':
    main()
