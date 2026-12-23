"""What the drone learns between flights of the same mission: map and flying style.

The first flight maps while it flies; the map is saved at touchdown. The next
flight of that mission starts with it, so routes are planned round obstacles
the lidar has not reached yet. The lidar keeps correcting it.

Tuner: trial and error on a few limits (a (1+1) evolution strategy, the simplest
kind of reinforcement learning). Each limit is judged on the part of the flight it
drives, over two flights: faster and safe is kept, else undone and tried smaller.
"""
import json, math, os

LEVEL_M = 0.5       # a map is valid this close to the altitude it was made at
WINDOW_M = 30.0     # always inside the planner grid (+-40 m, recentred every 10 m)


def same(a, b):
    """Same mission: same commands, numbers within 0.3 (GPS rounding)."""
    return len(a) == len(b) and all(
        p[0] == q[0] and all((math.isnan(x) and math.isnan(y)) or abs(x - y) < 0.3
                             for x, y in zip(p[1:8], q[1:8])) for p, q in zip(a, b))


# start value, hard limit, first step (fraction)
TUNED = {'acc_xy': (1.5, 3.0, 0.25), 'climb_rate': (0.3, 0.8, 0.5)}
MIN_CLEAR_M = 0.75      # lidar range below this: not safe
MAX_ERR_M = 1.5         # further than this from the setpoint: not safe
MAX_OVER_M = 0.5        # higher than this above the mission altitude: climb not safe
RUNS = 2                # flights per value: equal flights differ by several seconds
GAIN = 0.98             # faster by 2 % at least: less is noise


class Tuner:
    def __init__(self, d=None):
        d = d or {}
        self.flights = int(d.get('flights', 0))
        self.p = {k: dict({'best': v[0], 'step': v[2], 'score': None, 'now': v[0], 'runs': []},
                          **d.get('p', {}).get(k, {})) for k, v in TUNED.items()}
        if d.get('flying'):             # took off and never landed: counts as unsafe
            self.result({}, TUNED)
        self.flying = False

    def state(self):
        return {'flights': self.flights, 'flying': self.flying, 'p': self.p}

    def start(self):
        """Limits to fly with. The first flights use the start values."""
        self.flying = True
        return {k: q['now'] for k, q in self.p.items()}

    def result(self, times, unsafe=()):
        """times: seconds of the part of the flight each limit drives.
        unsafe: the limits to blame for an unsafe flight; the others are scored."""
        self.flights += 1
        self.flying = False
        for k, q in self.p.items():
            trial = q['now'] != q['best']
            if k not in unsafe:
                q['runs'].append(times[k])
                if len(q['runs']) < RUNS:
                    continue
                mean = sum(q['runs']) / RUNS
                if q['score'] is None or (trial and mean < q['score'] * GAIN):
                    q['best'], q['score'] = q['now'], mean
                elif trial:
                    q['step'] *= 0.5
            elif trial:
                q['step'] *= 0.5
            q['runs'] = []
            q['now'] = q['best']
            if q['score'] is not None and q['step'] >= 0.05:
                q['now'] = min(q['best'] * (1.0 + q['step']), TUNED[k][1])


class MapMemory:
    def __init__(self, folder):
        self.folder, self.items, self.levels, self.map_alt = folder, [], {}, None
        self.tuner = Tuner()

    def load(self, items):
        """Returns the number of remembered cells (0: mission not flown before)."""
        items = [tuple(float(v) for v in it[:8]) for it in items]
        if not self.folder or same(items, self.items):
            return sum(map(len, self.levels.values()))
        self.items, self.levels, self.map_alt, self.path = items, {}, None, None
        self.tuner = Tuner()
        os.makedirs(self.folder, exist_ok=True)
        names = sorted(f for f in os.listdir(self.folder) if f.endswith('.json'))
        for f in names:
            try:
                with open(os.path.join(self.folder, f)) as fh:
                    d = json.load(fh)
                if same(items, d['items']):
                    self.levels = {float(a): {tuple(c) for c in cells} for a, cells in d['levels'].items()}
                    self.tuner = Tuner(d.get('tuner'))
                    self.path = os.path.join(self.folder, f)
                    break
            except (ValueError, KeyError, TypeError, OSError) as e:
                print('! bo qua ban do hong %s: %s' % (f, e), flush=True)
        if self.path is None:
            k = 1
            while 'mission-%03d.json' % k in names:
                k += 1
            self.path = os.path.join(self.folder, 'mission-%03d.json' % k)
        return sum(map(len, self.levels.values()))

    def step(self, alt, map_alt, n, e, occupied, seed):
        """About once a second in level flight. occupied() -> cells, seed(cells)."""
        if not self.folder or not self.items:
            return
        lvl = next((a for a in self.levels if abs(a - alt) < LEVEL_M), None)
        if lvl is None:
            lvl = round(alt, 1)
            self.levels[lvl] = set()
        if (lvl, map_alt) != self.map_alt:      # the planner has just cleared its map
            self.map_alt = (lvl, map_alt)
            seed(self.levels[lvl])
            return
        far = {c for c in self.levels[lvl] if max(abs(c[0] - n), abs(c[1] - e)) > WINDOW_M}
        seed(far)                               # the grid follows the vehicle: cells come back in
        self.levels[lvl] = far | set(occupied())

    def save(self):
        if not self.folder or not self.items:
            return
        with open(self.path + '.tmp', 'w') as f:
            json.dump({'items': self.items, 'levels': {a: sorted(c) for a, c in self.levels.items() if c},
                       'tuner': self.tuner.state()}, f)
        os.replace(self.path + '.tmp', self.path)


if __name__ == '__main__':
    import tempfile
    nan = float('nan')
    A = [(22, 0, 0, 0, nan, 0, 0, 5), (16, 0, 0, 0, nan, 20, 0, 5)]
    B = [A[0], (16, 0, 0, 0, nan, 25, 0, 5)]
    with tempfile.TemporaryDirectory() as d:
        grid = {(10.25, 0.25), (50.25, 0.25)}
        m = MapMemory(d)
        assert m.load(A) == 0
        m.step(5.0, 4.0, 0, 0, lambda: grid, lambda c: None)
        m.step(5.0, 4.0, 0, 0, lambda: grid, lambda c: None)
        m.save()
        m = MapMemory(d)
        assert m.load(B) == 0                   # another mission: nothing remembered
        assert m.load([(22, 0, 0, 0, nan, 0.1, 0, 5), A[1]]) == 2
        got = []
        m.step(5.1, 3.0, 0, 0, set, got.extend)
        assert set(got) == grid                 # given back before anything is seen
        m.step(5.1, 3.0, 0, 0, set, lambda c: None)
        assert m.levels[5.0] == {(50.25, 0.25)} # seen gone nearby, far one kept
        m.step(8.0, 8.0, 0, 0, set, lambda c: None)
        assert m.levels[8.0] == set()           # another altitude has its own map
        with open(os.path.join(d, 'mission-000.json'), 'w') as f:
            f.write('{')
        assert MapMemory(d).load(A) == 2        # a damaged file is skipped

        def fly(cruise, climb, unsafe=(), land=True):
            m = MapMemory(d)
            m.load(A)
            p = m.tuner.start()
            m.save()
            if land:
                m.tuner.result({'acc_xy': cruise, 'climb_rate': climb}, unsafe)
                m.save()
            return round(p['acc_xy'], 4), round(p['climb_rate'], 4)
        assert fly(80, 16) == fly(90, 16) == (1.5, 0.3)     # the first flights change nothing
        assert fly(84, 12) == fly(85, 12) == (1.875, 0.45)  # climb faster: kept. cruise 1 %: noise
        assert fly(70, 9) == (1.6875, 0.675)
        assert fly(70, 9, unsafe=['acc_xy']) == (1.6875, 0.675)     # only what caused it is undone
        assert fly(70, 8.8, land=False) == (1.5938, 0.8)    # never landed: both undone
        m = MapMemory(d)
        m.load(A)
        assert m.tuner.p['acc_xy']['best'] == 1.5 and abs(m.tuner.p['climb_rate']['best'] - 0.675) < 1e-6
        assert m.tuner.flights == 7 and m.tuner.p['climb_rate']['step'] == 0.25
        for _ in range(40):
            p = fly(999, 999)
            assert p[0] <= 3.0 and p[1] <= 0.8
        assert p == (1.5, 0.675)                            # nothing left to try: flies the best
    print('map_memory: OK')
