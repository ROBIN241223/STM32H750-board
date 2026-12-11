"""Command shell for the QGC MAVLink Console (SIL only).

QGC sends the typed characters in SERIAL_CONTROL (device SHELL) and shows
whatever the vehicle sends back. The commands read the live state the
controller publishes in `link.snapshot` (estimator, mission, motors, planner)
and drive the same arm / takeoff / land / mode paths as the equivalent MAVLink
commands. Sensor values are simulated (Gazebo).
"""
import re
import math
import os

PROMPT = 'h750> '
MISSIONS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'missions')
HELP = """Commands (STM32H750 flight controller, SIL):
  help                    this list
  version                 firmware / build info
  status                  armed, flight mode, preflight, landed
  arm | disarm
  takeoff [alt]           climb to alt (m, default 2.5) and hold; arm to start
  land | rtl
  mode mission|hold
  goto N E [alt]          fly to N/E metres from home through obstacle avoidance, then hold
  mission load NAME       load gazebo_sim/missions/NAME.plan as if QGC uploaded it
  show <topic>            attitude position sensors motors mission obstacles
  param show [NAME]       list parameters
  param set NAME VALUE    change a writable parameter
  mission                 current mission as the navigator holds it
  avoid                   obstacle map / re-planning state
"""
NAV_NAME = {16: 'WAYPOINT', 18: 'LOITER_TURNS', 19: 'LOITER_TIME', 20: 'RTL', 21: 'LAND', 22: 'TAKEOFF'}
MODE_NAME = {0x00010000: 'MANUAL', 0x00020000: 'ALTITUDE', 0x00030000: 'POSITION',
             0x02040000: 'TAKEOFF', 0x03040000: 'HOLD', 0x04040000: 'MISSION',
             0x05040000: 'RETURN', 0x06040000: 'LAND'}


class SimShell:
    def __init__(self, link):
        self.link = link
        self.buf = ''

    def feed(self, text):
        """Characters from QGC -> output text (echo, command result, prompt)."""
        out = []
        for ch in text:
            if ch in '\r\n':
                line, self.buf = self.buf.strip(), ''
                out.append('\n')
                # several commands on one line: "mission load straight; arm; mode mission"
                for part in re.split(r'[;,]', line):
                    part = part.strip()
                    if not part:
                        continue
                    try:
                        out.append(self.run(part))
                    except Exception as exc:          # never let a typo kill the link
                        out.append(f'error: {exc}\n')
                out.append(PROMPT)
            elif ch in '\x08\x7f':
                if self.buf:
                    self.buf = self.buf[:-1]
                    out.append('\b \b')
            elif ch == '\x03':                          # Ctrl-C
                self.buf = ''
                out.append('^C\n' + PROMPT)
            else:
                self.buf += ch
                out.append(ch)                          # echo what is typed
        return ''.join(out)

    # --- commands ------------------------------------------------------------
    def run(self, line):
        args = line.split()
        link = self.link
        cmd, rest = args[0], args[1:]
        if cmd == 'help':
            return HELP
        if cmd == 'version':
            return ('board: STM32H750 flight controller (software-in-the-loop, Gazebo)\n'
                    'firmware: Core/Src/fc_* flight core, same sources as the target build\n'
                    'link: MAVLink 2\n')
        if cmd == 'status':
            return self._status()
        if cmd in ('arm', 'disarm'):
            return link.shell_arm(cmd == 'arm') + '\n'
        if cmd == 'takeoff':
            return link.shell_takeoff(float(rest[0]) if rest else None) + '\n'
        if cmd in ('land', 'rtl'):
            return link.shell_decision(2 if cmd == 'land' else 4) + '\n'
        if cmd == 'mode' and rest:
            return link.shell_mode(rest[0]) + '\n'
        if cmd == 'show':
            return self._show(rest[0] if rest else '')
        if cmd == 'param':
            return self._param(rest)
        if cmd == 'goto' and len(rest) >= 2:
            return link.shell_goto(float(rest[0]), float(rest[1]),
                                   float(rest[2]) if len(rest) > 2 else None) + '\n'
        if cmd == 'mission' and len(rest) == 2 and rest[0] == 'load':
            name = os.path.basename(rest[1])
            path = os.path.join(MISSIONS_DIR, name if name.endswith('.plan') else name + '.plan')
            return link.shell_load_plan(path) + '\n'
        if cmd == 'mission':
            return self._mission()
        if cmd == 'avoid':
            return self._avoid()
        return f'{cmd}: unknown command (try help)\n'

    def _snap(self):
        snap = self.link.snapshot
        if not snap:
            raise RuntimeError('controller has no state yet')
        return snap

    def _status(self):
        s, link = self._snap(), self.link
        return 'armed: %s\nmode: %s\npreflight: %s\nlanded: %s\nguard: %s\n' % (
            link.armed_state(), MODE_NAME.get(link.custom_mode, '0x%08x' % link.custom_mode),
            link.not_ready or 'OK', s['landed'], s['guard'])

    def _show(self, topic):
        s = self._snap()
        if topic == 'attitude':
            return ('attitude (estimator)\n  roll %.2f deg  pitch %.2f deg  yaw %.2f deg\n'
                    '  rates [%.3f, %.3f, %.3f] rad/s\n' % (
                        math.degrees(s['roll']), math.degrees(s['pitch']), math.degrees(s['yaw']),
                        *s['gyro']))
        if topic == 'position':
            return ('position (NED, m)\n  x %.2f  y %.2f  z %.2f\n'
                    '  vx %.2f  vy %.2f  vz %.2f\n  alt above home %.2f m\n' % (
                        *s['pos'], *s['vel'], -s['pos'][2]))
        if topic == 'sensors':
            return ('sensors (simulated IMU/mag)\n  gyro  [%.3f, %.3f, %.3f] rad/s\n'
                    '  accel [%.2f, %.2f, %.2f] m/s^2\n  mag   [%.1f, %.1f, %.1f] uT\n' % (
                        *s['gyro_raw'], *s['accel'], *s['mag']))
        if topic == 'motors':
            return 'motors (rad/s)\n  m0 %.0f  m1 %.0f  m2 %.0f  m3 %.0f  thrust %.3f\n' % (
                *s['motors'], s['thrust'])
        if topic == 'mission':
            return self._mission()
        if topic == 'obstacles':
            return self._avoid()
        return 'usage: show attitude|position|sensors|motors|mission|obstacles\n'

    def _param(self, args):
        link = self.link
        if args and args[0] == 'set' and len(args) == 3:
            return link.shell_param_set(args[1], float(args[2])) + '\n'
        if not args or args[0] == 'show':
            want = args[1] if len(args) > 1 else None
            rows = ['  %-18s %g' % (k, v) for k, v in sorted(link.param_values.items())
                    if want is None or k == want]
            return '\n'.join(rows) + '\n' if rows else 'param: not found\n'
        return 'usage: param show [NAME] | param set NAME VALUE\n'

    def _mission(self):
        s = self._snap()
        rows = ['mission: %d items, current #%d, revision %d%s' % (
            len(s['items']), s['index'], s['revision'], ', HOLD' if s['paused'] else '')]
        for i, it in enumerate(s['items']):
            rows.append('  %s%2d %-13s N=%7.2f E=%7.2f alt=%5.1f%s' % (
                '>' if i == s['index'] else ' ', i, NAV_NAME.get(it[0], str(it[0])),
                it[5], it[6], it[7], '  (detour)' if len(it) > 8 and it[8] & 1 else ''))
        return '\n'.join(rows) + '\n'

    def _avoid(self):
        s = self._snap()
        return ('avoid: %s, re-plans %d, occupied cells %d (0.5 m grid, simulated lidar)\n'
                '  nearest obstacle %.1f m, repulsion push %.2f m\n'
                '  route search: %s, MPC solutions used %d, RRT* routes used %d (last search: %d ways round)\n'
                '  flight levels tried at dead ends %d, flying level: %s\n' % (
                    s['avoid_status'], s['replans'], s['occupied'], s['clearance'], s['push'],
                    'MPC (dynamics)' if s.get('mpc') else ('RRT*' if s.get('rrt') else 'Hybrid A*'),
                    s.get('mpc_plans', 0), s.get('rrt_plans', 0), s.get('rrt_routes', 0),
                    s.get('level_probes', 0),
                    'mission altitude' if s.get('level_alt', float('nan')) != s.get('level_alt', float('nan'))
                    else '%.1f m' % s['level_alt']))
