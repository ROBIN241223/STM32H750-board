#!/usr/bin/env python3
# gz-sim SIL for the STM32H750 PX4-style controller.
#
# Loads the EXACT C modules (fc_position.c, fc_attitude.c, fc_mixer.c) built as
# a shared library (controller/build/px4_ctl.so) and drives the x500 Gazebo
# model with them via ctypes. Nothing important is re-implemented in Python:
# the Python side only marshals Gazebo sensors into fc_estimator_state_t and
# the resulting fc_motor_output_t normalized values into rotor speeds.
#
# Mission is a MAVLink-style command sequence (a QGC-style list of NAV_* items).
# The navigator executes one item after another and streams the trajectory
# setpoint (position + velocity/acceleration feed-forward) to the C position
# controller, exactly like PX4 navigator -> vehicle_trajectory_setpoint.
#
# Item format (MAV_CMD semantics, NED offsets from HOME, altitude positive up):
#   (cmd, p1, p2, p3, p4, x, y, z)
#   NAV_TAKEOFF       (22) p4=yaw(deg,nan=keep)               z=altitude
#   NAV_WAYPOINT      (16) p1=hold(s) p2=acceptance(m) p4=yaw z=altitude
#   NAV_LOITER_TURNS  (18) p1=#laps p2=heading_req p3=radius  z=altitude
#   NAV_LOITER_TIME   (19) p1=seconds p3=radius               z=altitude
#   NAV_RETURN_TO_LAUNCH (20)                                  -> home pad
#   NAV_LAND          (21) p3=abort alt                        z=ground
#
# Missions load from GZ_MISSION_FILE (text: `cmd p1..p4 x y z`, '#' = comment)
# or fall back to a built-in preset for MISSION ('hold' | 'circle').
#
# Usage:
#   python3 -u controller/px4_x500.py [ALT] [DUR] [CLIMB] [LAND_RATE] [MISSION]
# Env: GZ_K GZ_MG GZ_TELEPORT GZ_DBG GZ_MISSION_FILE GZ_CIRCLE_R GZ_CIRCLE_OMEGA
#      GZ_CIRCLE_LAPS GZ_ACC_HOR GZ_LOITER_RAMP GZ_WP_ACC_R

import ctypes, importlib, math, os, subprocess, sys, time

os.environ.setdefault('GZ_PARTITION', 'stm32_h750_sim')
os.environ.setdefault('GZ_IP', '127.0.0.1')

_msgs = importlib.import_module('gz.msgs')
_pose_pb = importlib.import_module('gz.msgs.pose_v_pb2')
_imu_pb = importlib.import_module('gz.msgs.imu_pb2')
_mag_pb = importlib.import_module('gz.msgs.magnetometer_pb2')
_act_pb = importlib.import_module('gz.msgs.actuators_pb2')
_tr = importlib.import_module('gz.transport')

# Only one controller may drive the motors: two instances on the same model
# fight over /x500/command/motor_speed and the vehicle departs. One lock per
# Gazebo partition (another partition is another simulator and drone).
import fcntl
_LOCK_FH = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'build',
                             '.controller-%s.lock' % os.environ.get('GZ_PARTITION', 'default')), 'w')
try:
    fcntl.flock(_LOCK_FH, fcntl.LOCK_EX | fcntl.LOCK_NB)
except OSError:
    sys.exit('another px4_x500.py controller is already running on this Gazebo (stop it first)')

QGC_LINK = None
if os.environ.get('GZ_QGC', '0') == '1':
    from qgc_mavlink import QgcMavlink
    QGC_LINK = QgcMavlink(int(os.environ.get('GZ_QGC_UDP_PORT', '14550')))

MODEL = 'x500'
POSE = '/world/quadcopter_world/pose/info'
IMU = '/x500/imu'
MAG = '/x500/mag'
MOTOR = '/x500/command/motor_speed'

ALT = float(sys.argv[1] if len(sys.argv) > 1 else 3.0)
DUR = float(sys.argv[2] if len(sys.argv) > 2 else 60.0)
CLIMB = max(0.01, float(sys.argv[3] if len(sys.argv) > 3 else 0.3))
LAND_RATE = float(sys.argv[4] if len(sys.argv) > 4 else 0.3)
MISSION = sys.argv[5] if len(sys.argv) > 5 else 'hold'

# --- navigator / trajectory knobs (firmware-side, fc_mission_config_t) -----
ACC_H = float(os.environ.get('GZ_ACC_HOR', '3.0'))            # max horizontal accel (m/s^2)
LOIT_OMEGA = float(os.environ.get('GZ_LOITER_OMEGA', '0.5'))  # loiter angular rate (rad/s)
LOIT_RAMP = float(os.environ.get('GZ_LOITER_RAMP', '3.0'))    # s to spiral onto the circle
CLIMB_R = float(os.environ.get('GZ_CLIMB_RATE', '0.4'))       # climb rate (m/s up)
DESC_R = float(os.environ.get('GZ_DESC_RATE', '0.3'))         # descend rate (m/s down)
XY_ACC_R = float(os.environ.get('GZ_WP_ACC_R', '0.8'))        # waypoint acceptance radius (m)
LAND_TOUCH_Z = 0.03    # m, Gazebo z on the pad is -0.013: on the ground below this
LAND_RAMP_S = float(os.environ.get('GZ_LAND_RAMP_S', '2.0'))   # throttle down to idle over this
LAND_HOLD_S = float(os.environ.get('GZ_LAND_HOLD_S', '5.0'))   # motors stop this long after touchdown
CRUISE = float(os.environ.get('GZ_CRUISE', '4.0'))            # mission cruise speed (m/s), as FC_Mission_ConfigDefault
ACC_XY = float(os.environ.get('GZ_ACC_XY', '1.5'))            # reference-point accel (m/s^2)

# --- flight-path logging (GZ_LOG / GZ_LOG_HZ / GZ_LOG_NOHEADER) ------------
# Every controller iteration can be appended to a CSV so a flight can be
# replayed and analysed offline (tools/analyze_flight.py). Without it, tilt
# during LOITER/RTL/LAND can only be guessed at from the 2 Hz stdout line.
LOG_HZ = float(os.environ.get('GZ_LOG_HZ', '25.0'))
SYSID_AMP = float(os.environ.get('GZ_SYSID', '0'))  # torque doublet amplitude, 0 = off
LOG_PATH = os.environ.get('GZ_LOG', '')
LOG_QUIET = os.environ.get('GZ_LOG_NOHEADER', '') != ''
LOG_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                       os.pardir, 'logs'))
LOG_FIELDS = (
    't', 'leg', 'x', 'y', 'z', 'sp_x', 'sp_y', 'sp_z', 'sp_vx', 'sp_vy', 'sp_vz',
    'vx', 'vy', 'vz', 'roll_deg', 'pitch_deg', 'yaw_pose_deg', 'yaw_est_deg',
    'roll_est_deg', 'pitch_est_deg', 'gyr_x', 'gyr_y', 'gyr_z',
    'acc_x', 'acc_y', 'acc_z', 'thr', 'tq_roll', 'tq_pitch', 'tq_yaw',
    'm0', 'm1', 'm2', 'm3', 'acc_sp_x', 'acc_sp_y', 'acc_sp_z',
    'guard', 'gc', 'ml', 'ld', 'launched',
    'cap', 'cpv',   # avoidance speed cap (0 = none), collision-prevention allowed speed (-1 = not limiting)
    'hover',        # hover thrust in use (estimated mass)
    # control commands, loop by loop: attitude and rate setpoint, rate PID torque
    # (tq_* above is what the mixer got), torque the mixer delivered, motor commands 0..1,
    # J0/J and cancelled disturbance torque per axis, battery voltage and its scale
    'att_sp_r', 'att_sp_p', 'att_sp_y', 'rate_sp_x', 'rate_sp_y', 'rate_sp_z',
    'pid_r', 'pid_p', 'pid_y', 'ach_r', 'ach_p', 'ach_y', 'n0', 'n1', 'n2', 'n3',
    'k_r', 'k_p', 'k_y', 'd_r', 'd_p', 'd_y', 'vbat', 'bscale',
)

def _default_log_path():
    """logs/flight-<YYYYmmdd-HHMMSS>.csv so consecutive runs never overwrite."""
    stamp = time.strftime('%Y%m%d-%H%M%S')
    return os.path.join(LOG_DIR, 'flight-%s.csv' % stamp)


class FlightLog:
    """Buffered CSV writer for the flight path (telemetry + setpoints + guard)."""

    def __init__(self, path, meta):
        self.path = path
        self.events = []
        self.rows = 0
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.fh = open(path, 'w', encoding='utf-8', buffering=1 << 16)
        if not LOG_QUIET:
            for key, val in meta:
                self.fh.write('# %s %s\n' % (key, val))
            self.fh.write('# columns ' + ' '.join(LOG_FIELDS) + '\n')
        self.fh.write(','.join(LOG_FIELDS) + '\n')

    def row(self, values):
        self.fh.write(','.join(('%.6g' % v) if isinstance(v, float) else str(v)
                               for v in values) + '\n')
        self.rows += 1

    def event(self, t_rel, name, detail=''):
        # collapse repeats (the takeoff kick fires every loop until handover)
        if self.events and self.events[-1][1] == name and self.events[-1][2] == detail:
            return
        self.events.append((round(t_rel, 3), name, detail))
        # written immediately so a killed run still keeps its events
        self.fh.write('# event %.3f %s %s\n' % (t_rel, name, detail))

    def close(self, summary=None):
        if summary is not None:
            self.fh.write('# summary ' + ' '.join('%s=%s' % (k, v)
                                                  for k, v in summary.items()) + '\n')
        self.fh.close()


def wrap_deg(rad):
    return (math.degrees(rad) + 180.0) % 360.0 - 180.0


# --- MAVLink-style mission commands (MAV_CMD_NAV_*) ------------------------
MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_LOITER_TURNS = 18
MAV_CMD_NAV_LOITER_TIME = 19
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22
FC_MISSION_MAX_ITEMS = 32
_MAV_NAME = {MAV_CMD_NAV_WAYPOINT: 'WAYPOINT', MAV_CMD_NAV_LOITER_TURNS: 'LOITER',
             MAV_CMD_NAV_LOITER_TIME: 'LOITERTIME', MAV_CMD_NAV_RETURN_TO_LAUNCH: 'RTL',
             MAV_CMD_NAV_LAND: 'LAND', MAV_CMD_NAV_TAKEOFF: 'TAKEOFF'}


def parse_mission_text(text):
    """Parse 'cmd p1 p2 p3 p4 x y z; ...' into (cmd, p1..p4, x, y, z) tuples."""
    items = []
    for tok in text.replace(',', ' ').split(';'):
        tok = tok.split('#', 1)[0].strip()
        if not tok:
            continue
        parts = tok.split()
        cmd = int(parts[0])
        vals = []
        for p in parts[1:]:
            if p.lower() in ('n', 'nan'):
                vals.append(float('nan'))
            else:
                vals.append(float(p))
        if len(vals) != 7:
            raise ValueError(f'mot lenh can 8 truong, co {len(vals) + 1}: {tok!r}')
        items.append((cmd, vals[0], vals[1], vals[2], vals[3], vals[4], vals[5], vals[6]))
    return items


def default_mission(mode, alt, dur):
    """Minimal fallback mission (takeoff -> waypoint hold -> land) so that bare
    CLI invocations keep working; the demo missions are always SHIPPED as a
    MAVLink-style command string (GZ_MISSION / GZ_MISSION_FILE), never edited
    into the controller."""
    del mode
    return [
        (MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 0.0, float('nan'), 0.0, 0.0, alt),
        (MAV_CMD_NAV_WAYPOINT, dur, XY_ACC_R, 0.0, float('nan'), 0.0, 0.0, alt),
        (MAV_CMD_NAV_LAND, 0.0, 0.0, 0.0, float('nan'), 0.0, 0.0, 0.0),
    ]


def load_mission():
    """Build the command sequence to SHIP into the C navigator (fc_mission.c).

    The mission travels as a MAVLink-style string, like a GCS uploading
    MISSION_ITEMs:  GZ_MISSION='cmd p1..p4 x y z ; cmd ...'  or a file via
    GZ_MISSION_FILE (one item per line).  With neither, a minimal hold mission
    is sent so bare CLI invocations (acceptance tests/README) work unchanged.
    """
    text = os.environ.get('GZ_MISSION')
    if text:
        items = parse_mission_text(text)
        print('-> NAN mission GZ_MISSION (%d lenh): %s' %
              (len(items), ' > '.join(_MAV_NAME.get(it[0], str(it[0])) for it in items)), flush=True)
        return items
    path = os.environ.get('GZ_MISSION_FILE')
    if path:
        items = parse_mission_text('\n'.join(open(path).readlines()))
        print('-> NAN mission GZ_MISSION_FILE (%d lenh): %s' %
              (len(items), ' > '.join(_MAV_NAME.get(it[0], str(it[0])) for it in items)), flush=True)
        return items
    mission = default_mission(MISSION, ALT, DUR)
    print('-> mission mac dinh: ' + ' > '.join(_MAV_NAME.get(it[0], str(it[0])) for it in mission), flush=True)
    return mission

STAR = float(os.environ.get('GZ_START_ALT', '3.0'))
K = float(os.environ.get('GZ_K', '8.54858e-06'))
MG = float(os.environ.get('GZ_MG', '20.25'))
DBG = os.environ.get('GZ_DBG', '0') == '1'
WMAX = 1000.0

# --- ctypes bindings (mirror fc_types.h / fc_position.h / fc_attitude.h / fc_mixer.h)
class EstimatorState(ctypes.Structure):
    _fields_ = [
        ('q_w', ctypes.c_float), ('q_x', ctypes.c_float), ('q_y', ctypes.c_float), ('q_z', ctypes.c_float),
        ('roll_rad', ctypes.c_float), ('pitch_rad', ctypes.c_float), ('yaw_rad', ctypes.c_float),
        ('gyro_rad_s', ctypes.c_float * 3),
        ('accel_mps2', ctypes.c_float * 3),
        ('sample_age_us', ctypes.c_uint32), ('flags', ctypes.c_uint32),
        ('pos_ned', ctypes.c_float * 3), ('vel_ned', ctypes.c_float * 3),
        ('pos_valid', ctypes.c_uint32),
        ('rest_count', ctypes.c_uint32),
        ('at_rest', ctypes.c_uint8),
    ]

# fc_vmpc_t (fc_vmpc.h): horizontal velocity MPC
class Vmpc(ctypes.Structure):
    _fields_ = [
        ('kp', ctypes.c_float), ('tau', ctypes.c_float),
        ('h', ctypes.c_float * 225), ('s', ctypes.c_float * 15), ('step', ctypes.c_float),
        ('u', ctypes.c_float * 30), ('a', ctypes.c_float * 2),
        ('a_ref', ctypes.c_float * 2), ('j_ref', ctypes.c_float * 2), ('init', ctypes.c_uint32),
    ]

# fc_adapt_t (fc_adapt.h): DOB / INDI / RLS / gain schedule / coriolis
class Adapt(ctypes.Structure):
    _fields_ = [
        ('g0', ctypes.c_float * 3), ('j', ctypes.c_float * 3),
        ('motor_tau_s', ctypes.c_float), ('lpf_hz', ctypes.c_float),
        ('gs_slope', ctypes.c_float), ('dob_hz', ctypes.c_float), ('dob_lim', ctypes.c_float),
        ('dob_en', ctypes.c_uint32), ('rls_en', ctypes.c_uint32), ('indi_en', ctypes.c_uint32),
        ('coriolis_en', ctypes.c_uint32),
        ('u_act', ctypes.c_float * 3), ('w_f', ctypes.c_float * 3), ('wd_f', ctypes.c_float * 3),
        ('u_f1', ctypes.c_float * 3), ('u_f', ctypes.c_float * 3),
        ('c_f1', ctypes.c_float * 3), ('c_f', ctypes.c_float * 3),
        ('wd_slow', ctypes.c_float * 3), ('um_slow', ctypes.c_float * 3),
        ('k_rls', ctypes.c_float * 3), ('p', ctypes.c_float * 3), ('k', ctypes.c_float * 3),
        ('d', ctypes.c_float * 3), ('rls_valid', ctypes.c_uint32 * 3), ('init', ctypes.c_uint32),
    ]

class PositionConfig(ctypes.Structure):
    _fields_ = [
        ('gain_pos', ctypes.c_float * 3),
        ('gain_vel_p', ctypes.c_float * 3),
        ('gain_vel_i', ctypes.c_float * 3),
        ('gain_vel_d', ctypes.c_float * 3),
        ('lim_vel_h', ctypes.c_float), ('lim_vel_up', ctypes.c_float), ('lim_vel_down', ctypes.c_float),
        ('lim_thr_min', ctypes.c_float), ('lim_thr_max', ctypes.c_float), ('lim_thr_xy_margin', ctypes.c_float),
        ('lim_tilt', ctypes.c_float), ('lim_acc_h', ctypes.c_float), ('hover_thrust', ctypes.c_float), ('gravity', ctypes.c_float),
        ('decouple_alt', ctypes.c_uint32), ('z_up', ctypes.c_uint32),
        ('vel_int', ctypes.c_float * 3), ('thr_sp_prev', ctypes.c_float * 3),
        ('vel_prev', ctypes.c_float * 3), ('vel_dot', ctypes.c_float * 3),
        ('vel_dot_cutoff', ctypes.c_float), ('vel_dot_valid', ctypes.c_uint32),
        ('initialized', ctypes.c_uint32),
        ('drag_lin', ctypes.c_float), ('drag_quad', ctypes.c_float), ('tilt_tau_s', ctypes.c_float),
        ('vmpc', Vmpc),
    ]

class PositionSetpoint(ctypes.Structure):
    _fields_ = [
        ('position_ned', ctypes.c_float * 3),
        ('velocity_ned', ctypes.c_float * 3),
        ('acceleration_ned', ctypes.c_float * 3),
        ('yaw_ned', ctypes.c_float), ('yawspeed', ctypes.c_float),
    ]

class PositionOut(ctypes.Structure):
    _fields_ = [
        ('acc_sp_ned', ctypes.c_float * 3),
        ('thrust_ned', ctypes.c_float * 3),
        ('attitude_sp', ctypes.c_float * 4),
        ('yaw_rate_sp', ctypes.c_float),
        ('valid', ctypes.c_uint32),
    ]

class AttitudeConfig(ctypes.Structure):
    _fields_ = [
        ('gain_att', ctypes.c_float * 3),
        ('yaw_w', ctypes.c_float),
        ('lim_rate', ctypes.c_float * 3),
        ('initialized', ctypes.c_uint32),
    ]

class RateConfig(ctypes.Structure):
    _fields_ = [
        ('gain_rate_k', ctypes.c_float * 3),
        ('gain_rate_p', ctypes.c_float * 3),
        ('gain_rate_i', ctypes.c_float * 3),
        ('gain_rate_d', ctypes.c_float * 3),
        ('gain_rate_ff', ctypes.c_float * 3),
        ('lim_rate_int', ctypes.c_float * 3),
        ('yaw_tq_cutoff', ctypes.c_float),
        ('rate_int', ctypes.c_float * 3),
        ('gyro_prev', ctypes.c_float * 3),
        ('gyro_dt', ctypes.c_float),
        ('yaw_tq_lpf', ctypes.c_float),
        ('yaw_lpf_enabled', ctypes.c_uint32), ('initialized', ctypes.c_uint32),
    ]

class MixerConfig(ctypes.Structure):
    _fields_ = [
        # Phase F: PX4 control_allocator (CA_* geometry, 4001_quad_x defaults)
        ('ca_rotor_count', ctypes.c_uint32),
        ('ca_rotor_px', ctypes.c_float * 4),
        ('ca_rotor_py', ctypes.c_float * 4),
        ('ca_rotor_pz', ctypes.c_float * 4),
        ('ca_rotor_km', ctypes.c_float * 4),
        ('ca_rotor_ct', ctypes.c_float * 4),
        ('max_slew_norm', ctypes.c_float),
        ('previous_normalized', ctypes.c_float * 4),
        ('initialized', ctypes.c_uint32),
        ('achieved_torque', ctypes.c_float * 3),
    ]

class TorqueCmd(ctypes.Structure):
    _fields_ = [('roll_torque', ctypes.c_float), ('pitch_torque', ctypes.c_float), ('yaw_torque', ctypes.c_float)]

# fc_guard_config_t / _state_t / _out_t (fc_guard.h)
# A.1/A.3: roll + pitch checked separately (FD_FAIL_R/P) with a sustained
# trigger time (FD_FAIL_*_TTRI) before STAB/RECOVER trip.
class GuardConfig(ctypes.Structure):
    _fields_ = [
        ('stab_roll_enter_rad', ctypes.c_float), ('stab_pitch_enter_rad', ctypes.c_float),
        ('stab_rate_enter_rad_s', ctypes.c_float), ('stab_enter_t_s', ctypes.c_float),
        ('stab_roll_exit_rad', ctypes.c_float), ('stab_pitch_exit_rad', ctypes.c_float),
        ('stab_rate_exit_rad_s', ctypes.c_float), ('stab_hold_s', ctypes.c_float),
        ('stab_gain', ctypes.c_float), ('stab_damp', ctypes.c_float),
        ('stab_rate_lim', ctypes.c_float), ('stab_rate_int_lim', ctypes.c_float),
        ('stab_thrust_hold', ctypes.c_float),
        ('rec_roll_enter_rad', ctypes.c_float), ('rec_pitch_enter_rad', ctypes.c_float),
        ('rec_air_m', ctypes.c_float), ('rec_enter_t_s', ctypes.c_float),
        ('rec_roll_exit_rad', ctypes.c_float), ('rec_pitch_exit_rad', ctypes.c_float),
        ('rec_gain', ctypes.c_float), ('rec_rate_lim', ctypes.c_float),
        ('rec_rate_int_lim', ctypes.c_float), ('rec_thrust_hold', ctypes.c_float),
        ('rec_timeout_s', ctypes.c_float),
        ('initialized', ctypes.c_uint32),
    ]

class GuardState(ctypes.Structure):
    _fields_ = [
        ('mode', ctypes.c_uint32),
        ('stable_since', ctypes.c_float), ('rec_since', ctypes.c_float),
        ('stab_enter_since', ctypes.c_float), ('rec_enter_since', ctypes.c_float),
        ('base_lim_rate', ctypes.c_float * 3),
        ('base_gain_rate_p', ctypes.c_float * 3),
        ('base_gain_rate_d', ctypes.c_float * 3),
        ('base_lim_rate_int', ctypes.c_float * 3),
        ('overridden', ctypes.c_uint32), ('initialized', ctypes.c_uint32),
    ]

class GuardOut(ctypes.Structure):
    _fields_ = [
        ('mode', ctypes.c_uint32), ('mode_changed', ctypes.c_uint32),
        ('teleport_now', ctypes.c_uint32), ('thrust_hold', ctypes.c_float),
        ('valid', ctypes.c_uint32),
    ]

# fc_land_config_t / _state_t / _out_t (fc_land.h)
class LandConfig(ctypes.Structure):
    _fields_ = [
        ('z_vel_max', ctypes.c_float), ('xy_vel_max', ctypes.c_float),
        ('rot_max_rad_s', ctypes.c_float), ('alt_gnd_m', ctypes.c_float),
        ('thr_min', ctypes.c_float), ('thr_hover', ctypes.c_float),
        ('gc_frac_hi', ctypes.c_float), ('ml_frac_lo', ctypes.c_float),
        ('freefall_accel', ctypes.c_float),
        ('t_ground_s', ctypes.c_float), ('t_maybe_s', ctypes.c_float),
        ('t_landed_s', ctypes.c_float), ('t_freefall_s', ctypes.c_float),
        ('initialized', ctypes.c_uint32),
    ]

class LandState(ctypes.Structure):
    _fields_ = [
        ('freefall_pending', ctypes.c_uint32), ('ground_contact', ctypes.c_uint32),
        ('maybe_landed', ctypes.c_uint32), ('landed', ctypes.c_uint32),
        ('t_freefall', ctypes.c_float), ('t_ground', ctypes.c_float),
        ('t_maybe', ctypes.c_float), ('t_landed', ctypes.c_float),
        ('initialized', ctypes.c_uint32),
    ]

class LandOut(ctypes.Structure):
    _fields_ = [
        ('ground_contact', ctypes.c_uint32), ('maybe_landed', ctypes.c_uint32),
        ('landed', ctypes.c_uint32), ('freefall', ctypes.c_uint32),
    ]

class MotorOutput(ctypes.Structure):
    _fields_ = [
        ('normalized', ctypes.c_float * 4),
        ('pwm', ctypes.c_uint8 * 4),
        ('valid', ctypes.c_bool), ('armed', ctypes.c_bool),
        ('timestamp_ms', ctypes.c_uint32),
    ]

# fc_estimator_config_t (fc_estimator.h)
class EstimatorConfig(ctypes.Structure):
    _fields_ = [
        ('gravity_mps2', ctypes.c_float),
        ('accel_correction_gain', ctypes.c_float),
        ('mag_correction_gain', ctypes.c_float),
        ('pitch_sign', ctypes.c_float),
        ('accel_gate_frac', ctypes.c_float),
        ('calibration_samples', ctypes.c_uint32),
        ('calibration_count', ctypes.c_uint32),
        ('gyro_bias_rad_s', ctypes.c_float * 3),
        ('gyro_sum_rad_s', ctypes.c_float * 3),
        ('previous_timestamp_us', ctypes.c_uint64),
        ('initialized', ctypes.c_bool),
        ('gyro_bias_tau_s', ctypes.c_float),
        ('rest_gyro_rad_s', ctypes.c_float),
        ('rest_accel_frac', ctypes.c_float),
        ('rest_speed_m_s', ctypes.c_float),
        ('rest_hold_samples', ctypes.c_uint32),
        ('tilt_gate_rad', ctypes.c_float),
        ('in_air', ctypes.c_uint32),
    ]

# fc_imu_sample_t (fc_types.h)
class ImuSample(ctypes.Structure):
    _fields_ = [
        ('timestamp_us', ctypes.c_uint64),
        ('sequence', ctypes.c_uint32),
        ('accel_mps2', ctypes.c_float * 3),
        ('gyro_rad_s', ctypes.c_float * 3),
        ('mag_ut', ctypes.c_float * 3),
        ('mag_valid', ctypes.c_uint32),
        ('status', ctypes.c_uint32),
    ]

# fc_mission_config_t / fc_mission_item_t / fc_mission_t (fc_mission.h)
class MissionConfig(ctypes.Structure):
    _fields_ = [
        ('loiter_omega', ctypes.c_float),
        ('loiter_ramp_s', ctypes.c_float),
        ('accept_xy', ctypes.c_float),
        ('alt_accept', ctypes.c_float),
        ('climb_rate', ctypes.c_float),
        ('descend_rate', ctypes.c_float),
        ('land_alt', ctypes.c_float),
        ('cruise_speed', ctypes.c_float),
        ('acc_xy', ctypes.c_float),
        ('load_ratio', ctypes.c_float),
    ]


class MissionItem(ctypes.Structure):
    _fields_ = [
        ('cmd', ctypes.c_uint32),
        ('p1', ctypes.c_float), ('p2', ctypes.c_float), ('p3', ctypes.c_float), ('p4', ctypes.c_float),
        ('x', ctypes.c_float), ('y', ctypes.c_float), ('z', ctypes.c_float),
        ('flags', ctypes.c_uint32), ('cut', ctypes.c_float),
    ]


class Mission(ctypes.Structure):
    _fields_ = [
        ('items', MissionItem * FC_MISSION_MAX_ITEMS),
        ('count', ctypes.c_uint32),
        ('index', ctypes.c_uint32),
        ('active', ctypes.c_uint32),
        ('mission_t', ctypes.c_float),
        ('leg_t', ctypes.c_float),
        ('hold_t', ctypes.c_float),
        ('ref_alt', ctypes.c_float),
        ('tgt_x', ctypes.c_float),
        ('tgt_y', ctypes.c_float),
        ('phi0', ctypes.c_float),
        ('laps_full', ctypes.c_float),
        ('ref_alt_prev', ctypes.c_float),
        ('ref_x', ctypes.c_float), ('ref_y', ctypes.c_float), ('ref_v', ctypes.c_float),
        ('loiter_stage', ctypes.c_uint32), ('loiter_dir', ctypes.c_float),
        ('loiter_phase', ctypes.c_float), ('loiter_t', ctypes.c_float),
        ('loiter_om', ctypes.c_float), ('loiter_ramp', ctypes.c_float),
        ('paused', ctypes.c_uint32), ('revision', ctypes.c_uint32),
        ('leg_start_x', ctypes.c_float), ('leg_start_y', ctypes.c_float),
        ('blending', ctypes.c_uint32), ('blend_t', ctypes.c_float),
        ('blend_p0', ctypes.c_float * 2), ('blend_p2', ctypes.c_float * 2),
        ('sm_init', ctypes.c_uint32), ('sm_p', ctypes.c_float * 2),
        ('sm_v', ctypes.c_float * 2), ('sm_a', ctypes.c_float * 2),
        ('speed_cap', ctypes.c_float),
    ]


_LIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'build', 'px4_ctl.so')
if not os.path.exists(_LIB_PATH):
    sys.exit('missing ' + _LIB_PATH + ' (run controller/build with gcc first)')
_lib = ctypes.CDLL(_LIB_PATH)

_lib.FC_Position_ConfigDefault.argtypes = [ctypes.POINTER(PositionConfig)]
_lib.FC_Position_ConfigDefault.restype = None
_lib.FC_Position_Update.argtypes = [ctypes.POINTER(PositionConfig), ctypes.POINTER(EstimatorState),
                                    ctypes.POINTER(PositionSetpoint), ctypes.c_float, ctypes.POINTER(PositionOut)]
_lib.FC_Position_Update.restype = ctypes.c_bool
_lib.FC_Mission_ConfigDefault.argtypes = [ctypes.POINTER(MissionConfig)]
_lib.FC_Mission_ConfigDefault.restype = None
_lib.FC_Mission_Init.argtypes = [ctypes.POINTER(Mission)]
_lib.FC_Mission_Init.restype = None
_lib.FC_Mission_Append.argtypes = [ctypes.POINTER(Mission), ctypes.c_uint32,
                                   ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
                                   ctypes.c_float, ctypes.c_float, ctypes.c_float]
_lib.FC_Mission_Append.restype = ctypes.c_bool
_lib.FC_Mission_Start.argtypes = [ctypes.POINTER(Mission), ctypes.POINTER(EstimatorState)]
_lib.FC_Mission_Start.restype = ctypes.c_bool
_lib.FC_Mission_Pause.argtypes = [ctypes.POINTER(Mission), ctypes.c_bool]
_lib.FC_Mission_Pause.restype = None
_lib.FC_Mission_RestartLeg.argtypes = [ctypes.POINTER(Mission)]
_lib.FC_Mission_RestartLeg.restype = None
_lib.FC_Mission_Active.argtypes = [ctypes.POINTER(Mission)]
_lib.FC_Mission_Active.restype = ctypes.c_uint32
_lib.FC_Mission_Index.argtypes = [ctypes.POINTER(Mission)]
_lib.FC_Mission_Index.restype = ctypes.c_uint32
_lib.FC_Mission_Update.argtypes = [ctypes.POINTER(MissionConfig), ctypes.POINTER(Mission),
                                   ctypes.POINTER(EstimatorState), ctypes.c_float,
                                   ctypes.POINTER(PositionSetpoint)]
_lib.FC_Mission_Update.restype = ctypes.c_bool


# fc_avoid_t (fc_avoid.h); planner = fc_planner.h
class AvoidState(ctypes.Structure):
    _fields_ = [
        ('horizon_m', ctypes.c_float), ('check_period_s', ctypes.c_float),
        ('timer_s', ctypes.c_float), ('status', ctypes.c_uint32),
        ('replans', ctypes.c_uint32), ('waiting', ctypes.c_uint32),
        ('push_ned', ctypes.c_float * 2), ('clearance_m', ctypes.c_float),
        ('narrow', ctypes.c_uint32), ('nominal_inflate_m', ctypes.c_float),
        ('mpc', ctypes.c_uint32), ('mpc_plans', ctypes.c_uint32), ('mpc_clear_m', ctypes.c_float),
        ('push_v_ned', ctypes.c_float * 2), ('explores', ctypes.c_uint32),
        ('rrt', ctypes.c_uint32), ('rrt_plans', ctypes.c_uint32), ('rrt_routes', ctypes.c_uint32),
        ('rrt_clear_m', ctypes.c_float),
        ('level_probes', ctypes.c_uint32), ('level_rejects', ctypes.c_uint32), ('level_k', ctypes.c_uint32),
        ('level_base_alt', ctypes.c_float), ('level_alt', ctypes.c_float),
        ('level_goal_ne', ctypes.c_float * 2), ('map_alt', ctypes.c_float), ('map_pending', ctypes.c_uint32),
        ('cp_limited', ctypes.c_uint32), ('cp_v_allow', ctypes.c_float),
        ('floor_alt', ctypes.c_float), ('floor_hold_s', ctypes.c_float),
        ('stuck_s', ctypes.c_float), ('stuck_replans', ctypes.c_uint32),
    ]


AVOID_OK, AVOID_REPLANNED, AVOID_BLOCKED, AVOID_WAITING = 0, 1, 2, 3
FC_MISSION_ITEM_PAUSE_AFTER = 2
PX4_MODE_TAKEOFF = (4 << 16) | (2 << 24)
_lib.FC_Planner_Init.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float]
_lib.FC_Planner_Init.restype = None
_lib.FC_Planner_AddScan.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.c_uint32] + [ctypes.c_float] * 6
_lib.FC_Planner_AddScan.restype = None
_lib.FC_Planner_OccupiedCount.restype = ctypes.c_uint32
_lib.FC_Planner_Seed.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.c_uint32]
_lib.FC_Planner_Seed.restype = None
_lib.FC_Planner_GetOccupied.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.c_uint32]
_lib.FC_Planner_GetOccupied.restype = ctypes.c_uint32
VIZ_MAX_CELLS = 3000
_lib.FC_Avoid_Init.argtypes = [ctypes.POINTER(AvoidState), ctypes.c_float]
_lib.FC_Avoid_Init.restype = None
_lib.FC_Avoid_Update.argtypes = [ctypes.POINTER(AvoidState), ctypes.POINTER(Mission),
                                 ctypes.POINTER(EstimatorState), ctypes.c_float]
_lib.FC_Avoid_Update.restype = ctypes.c_uint32
_lib.FC_Avoid_Decision.argtypes = [ctypes.POINTER(AvoidState), ctypes.POINTER(Mission),
                                   ctypes.POINTER(EstimatorState), ctypes.c_uint32]
_lib.FC_Avoid_Decision.restype = ctypes.c_bool
_lib.FC_Avoid_Repulse.argtypes = [ctypes.POINTER(AvoidState), ctypes.POINTER(EstimatorState),
                                  ctypes.POINTER(PositionSetpoint), ctypes.c_float]
_lib.FC_Avoid_Repulse.restype = None
_lib.FC_Avoid_Constrain.argtypes = [ctypes.POINTER(AvoidState), ctypes.POINTER(EstimatorState),
                                    ctypes.POINTER(PositionSetpoint), ctypes.c_float]
_lib.FC_Avoid_Constrain.restype = None
_lib.FC_Avoid_ConstrainDown.argtypes = [ctypes.POINTER(AvoidState), ctypes.POINTER(EstimatorState),
                                        ctypes.POINTER(PositionSetpoint), ctypes.c_float, ctypes.c_float]
_lib.FC_Avoid_ConstrainDown.restype = None


class SlamState(ctypes.Structure):
    _fields_ = [(k, ctypes.c_float) for k in ('n', 'e', 'yaw', 'pn', 'pe', 'vn', 've', 'yaw_est_prev',
                                               'since_match_s', 'since_scan_s', 'score', 'jump_m')] + \
               [(k, ctypes.c_uint32) for k in ('scans', 'matched', 'rejected', 'inited')]


_lib.FC_Slam_Init.argtypes = [ctypes.POINTER(SlamState), ctypes.c_float, ctypes.c_float, ctypes.c_float]
_lib.FC_Slam_Init.restype = None
_lib.FC_Slam_Propagate.argtypes = [ctypes.POINTER(SlamState), ctypes.POINTER(ctypes.c_float), ctypes.c_float]
_lib.FC_Slam_AccelNed.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float,
                                  ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float)]
_lib.FC_Slam_AccelNed.restype = None
_lib.FC_Slam_Propagate.restype = None
_lib.FC_Slam_AddScan.argtypes = [ctypes.POINTER(SlamState), ctypes.POINTER(ctypes.c_float), ctypes.c_uint32,
                                 ctypes.c_float, ctypes.c_float, ctypes.c_float,
                                 ctypes.c_float, ctypes.c_float, ctypes.c_float]
_lib.FC_Slam_AddScan.restype = ctypes.c_bool
_lib.FC_Slam_Valid.argtypes = [ctypes.POINTER(SlamState)]
_lib.FC_Slam_Valid.restype = ctypes.c_bool
_lib.FC_Slam_Occupied.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.c_uint32]
_lib.FC_Slam_Occupied.restype = ctypes.c_uint32
SLAM_VIZ_MAX = 8000

# Obstacle avoidance in the SIL: lidar (lidar_sim.py: Gazebo gpu_lidar or ray-cast) -> onboard map
AVOID = os.environ.get('GZ_AVOID', '1') == '1'
LIDAR = None
RANGE_DOWN = None
# Lidar SLAM (fc_slam.c): GZ_SLAM=1 -> the estimator gets north/east and the
# horizontal velocity from scan matching instead of the Gazebo pose (no GPS);
# altitude still comes from the pose (barometer). The error against the
# Gazebo pose is printed and logged ('slam' events) to judge it.
SLAM_ON = os.environ.get('GZ_SLAM', '0') == '1'
SLAM_LIDAR = None
SLAM_BEAMS = 360
SLAM_RESET = [True]       # (re)start the map on the pad
SLAM_FEED = os.environ.get('GZ_SLAM_FEED', '1') == '1'   # 0: SLAM runs alongside, not used
SLAM_REC = open(os.environ['GZ_SLAM_REC'], 'w') if os.environ.get('GZ_SLAM_REC') else None
LIDAR_BEAMS = 72
LIDAR_RANGE = float(os.environ.get('GZ_LIDAR_RANGE', '15.0'))
# maps kept between flights of the same mission; GZ_MAP_DIR='' turns it off
MAP_DIR = os.environ.get('GZ_MAP_DIR', os.path.join(LOG_DIR, 'maps'))
AVOID_INFLATE = float(os.environ.get('GZ_AVOID_INFLATE', '1.5'))
QGC_ROUTE_MIN_S = 1.0
if AVOID:
    from lidar_sim import GzLidar, GzRange, LidarSim
    from viz_markers import MarkerViz
    from map_memory import MAX_ERR_M, MAX_OVER_M, MIN_CLEAR_M, MapMemory
VIZ = None          # avoidance drawn in the Gazebo GUI (GZ_VIZ=0 to turn off)
DECISION_NAME = {1: 'bay tiep', 2: 'ha canh tai cho', 3: 've diem dau chang', 4: 've Home'}


def load_navigator(mission, items):
    """Replace the C navigator's mission (like a MAVLink upload). Returns items accepted."""
    _lib.FC_Mission_Init(ctypes.byref(mission))
    return sum(1 for it in items
               if _lib.FC_Mission_Append(ctypes.byref(mission), ctypes.c_uint32(it[0]),
                                         *(ctypes.c_float(v) for v in it[1:8])))


def planner_occupied(buf):
    k = int(_lib.FC_Planner_GetOccupied(buf, VIZ_MAX_CELLS))
    return [(buf[2 * i], buf[2 * i + 1]) for i in range(k)]


def planner_seed(cells):
    flat = [v for c in cells for v in c]
    _lib.FC_Planner_Seed((ctypes.c_float * max(len(flat), 1))(*flat), len(flat) // 2)


def recall_map(memory, avoid, items):
    """Mission flown before: its map is used, and whole legs are checked, not 15 m."""
    known = memory.load(items) if memory is not None else 0
    avoid.horizon_m = 0.0 if known else LIDAR_RANGE
    if known:
        print(f'-> da bay mission nay: nap {known} o vat can da biet', flush=True)


def c_mission_items(mission):
    """Mission as the C navigator holds it now (after any onboard re-plan)."""
    return [(int(it.cmd), it.p1, it.p2, it.p3, it.p4, it.x, it.y, it.z, int(it.flags))
            for it in mission.items[:int(mission.count)]]
_lib.FC_Attitude_ConfigDefault.argtypes = [ctypes.POINTER(AttitudeConfig)]
_lib.FC_Attitude_ConfigDefault.restype = None
_lib.FC_Attitude_Update.argtypes = [ctypes.POINTER(AttitudeConfig), ctypes.POINTER(EstimatorState),
                                    ctypes.POINTER(ctypes.c_float), ctypes.c_float,
                                    ctypes.POINTER(ctypes.c_float)]
_lib.FC_Attitude_Update.restype = ctypes.c_bool
_lib.FC_RateControl_ConfigDefault.argtypes = [ctypes.POINTER(RateConfig)]
_lib.FC_RateControl_ConfigDefault.restype = None
_lib.FC_RateControl_Reset.argtypes = [ctypes.POINTER(RateConfig)]
_lib.FC_RateControl_Reset.restype = None
_lib.FC_RateControl_Update.argtypes = [ctypes.POINTER(RateConfig), ctypes.POINTER(ctypes.c_float),
                                       ctypes.POINTER(ctypes.c_float), ctypes.c_float,
                                       ctypes.c_bool, ctypes.POINTER(ctypes.c_float)]
_lib.FC_RateControl_Update.restype = ctypes.c_bool
_lib.FC_Mixer_ConfigDefault.argtypes = [ctypes.POINTER(MixerConfig)]
_lib.FC_Mixer_ConfigDefault.restype = None
_lib.FC_Mixer_Compute.argtypes = [ctypes.POINTER(MixerConfig), ctypes.POINTER(TorqueCmd),
                                  ctypes.c_float, ctypes.c_bool, ctypes.POINTER(MotorOutput)]
_lib.FC_Mixer_Compute.restype = ctypes.c_bool
_lib.FC_Estimator_ConfigDefault.argtypes = [ctypes.POINTER(EstimatorConfig)]
_lib.FC_Estimator_ConfigDefault.restype = None
_lib.FC_Estimator_Init.argtypes = [ctypes.POINTER(EstimatorConfig), ctypes.POINTER(EstimatorState)]
_lib.FC_Estimator_Init.restype = None
_lib.FC_Estimator_Update.argtypes = [ctypes.POINTER(EstimatorConfig), ctypes.POINTER(EstimatorState),
                                     ctypes.POINTER(ImuSample)]
_lib.FC_Estimator_Update.restype = ctypes.c_bool
_lib.FC_Estimator_FeedPosition.argtypes = [
    ctypes.POINTER(EstimatorState),
    ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float)]
_lib.FC_Estimator_FeedPosition.restype = None
_lib.FC_Guard_ConfigDefault.argtypes = [ctypes.POINTER(GuardConfig)]
_lib.FC_Guard_ConfigDefault.restype = None
_lib.FC_Guard_Init.argtypes = [ctypes.POINTER(GuardConfig), ctypes.POINTER(GuardState),
                               ctypes.POINTER(AttitudeConfig), ctypes.POINTER(RateConfig)]
_lib.FC_Guard_Init.restype = None
_lib.FC_Guard_Update.argtypes = [ctypes.POINTER(GuardConfig), ctypes.POINTER(GuardState),
                                 ctypes.POINTER(AttitudeConfig), ctypes.POINTER(RateConfig),
                                 ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
                                 ctypes.c_float, ctypes.POINTER(GuardOut)]
_lib.FC_Guard_Update.restype = ctypes.c_bool
_lib.FC_Guard_Reset.argtypes = [ctypes.POINTER(GuardConfig), ctypes.POINTER(GuardState),
                                ctypes.POINTER(AttitudeConfig), ctypes.POINTER(RateConfig)]
_lib.FC_Guard_Reset.restype = None
_lib.FC_Land_ConfigDefault.argtypes = [ctypes.POINTER(LandConfig)]
_lib.FC_Land_ConfigDefault.restype = None
_lib.FC_Land_Init.argtypes = [ctypes.POINTER(LandConfig), ctypes.POINTER(LandState)]
_lib.FC_Land_Init.restype = None
_lib.FC_Land_Update.argtypes = [ctypes.POINTER(LandConfig), ctypes.POINTER(LandState),
                                ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
                                ctypes.c_float, ctypes.c_float, ctypes.c_float,
                                ctypes.POINTER(LandOut)]
_lib.FC_Land_Update.restype = ctypes.c_bool

pos_cfg = PositionConfig()
att_cfg = AttitudeConfig()
rate_cfg = RateConfig()
mix_cfg = MixerConfig()
est_cfg = EstimatorConfig()
_lib.FC_Position_ConfigDefault(ctypes.byref(pos_cfg))
# HOVER0: the controller's nominal hover thrust (empty vehicle, mass MG/g).
# MOTOR_N_HOVER: the collective that really holds the sim vehicle; set it above
# HOVER0 to fly a heavier one, e.g. GZ_MOTOR_N_HOVER=0.6 = 20 % payload.
HOVER0 = pos_cfg.hover_thrust
MOTOR_N_HOVER = float(os.environ.get('GZ_MOTOR_N_HOVER', HOVER0))
_lib.FC_Attitude_ConfigDefault(ctypes.byref(att_cfg))
_lib.FC_RateControl_ConfigDefault(ctypes.byref(rate_cfg))
_lib.FC_Mixer_ConfigDefault(ctypes.byref(mix_cfg))
_lib.FC_Estimator_ConfigDefault(ctypes.byref(est_cfg))
# PX4-style: feed NED (pos/vel + setpoint z negative). ConfigDefault already sets z_up=0.
pos_cfg.gain_pos[2] = 0.9
pos_cfg.gain_vel_p[2] = 3.0
pos_cfg.gain_vel_i[2] = 0.0
pos_cfg.gain_vel_d[2] = 1.0
pos_cfg.vel_dot_cutoff = 1.2
pos_cfg.lim_vel_up = 0.3
pos_cfg.lim_vel_down = 0.3
pos_cfg.lim_acc_h = ACC_H
rate_cfg.gain_rate_p[0] = 0.24
rate_cfg.gain_rate_p[1] = 0.24
rate_cfg.gain_rate_i[0] = 0.04
rate_cfg.gain_rate_i[1] = 0.04
rate_cfg.gain_rate_d[0] = 0.0
rate_cfg.gain_rate_d[1] = 0.0
att_cfg.lim_rate[0] = 2.0
att_cfg.lim_rate[1] = 2.0
rate_cfg.lim_rate_int[0] = 0.16
rate_cfg.lim_rate_int[1] = 0.16
# Phase F: the mixer now normalizes torque -1..1 per PX4 control_allocator
# (unit torque swings a motor by ~0.707 for roll/pitch, ~1.0 for yaw), so the
# old roll/pitch_scale=0.284 / yaw_scale=0.25 authority moved into gain_rate_k:
#    k_roll/pitch = 0.284/0.707 = 0.402,  k_yaw = 0.25/1.0 = 0.25.
# The integral clamps are scaled the same way to keep the validated authority.
rate_cfg.gain_rate_k[0] = 0.402
rate_cfg.gain_rate_k[1] = 0.402
rate_cfg.gain_rate_k[2] = 0.25
rate_cfg.lim_rate_int[0] = 0.064
rate_cfg.lim_rate_int[1] = 0.064
rate_cfg.lim_rate_int[2] = 0.04

# --- load-adaptive control (fc_adapt.c, fc_vmpc.c) -----------------------
# GZ_CTRL: comma list of what runs on top of the PID, e.g. GZ_CTRL=dob,drag or GZ_CTRL=none.
# Default: everything except indi. The firmware has them off (fc_param.c) until g0 is measured.
#   mpc drag dob indi rls coriolis gs batt     (indi replaces dob)
# Always on: hover thrust estimator (GZ_HOVER_EST=0 turns it off), priority allocation.
CTRL_ALL = ('mpc', 'drag', 'dob', 'indi', 'rls', 'coriolis', 'gs', 'batt')
CTRL = [c for c in os.environ.get('GZ_CTRL', 'mpc,drag,dob,rls,coriolis,gs,batt').split(',') if c and c != 'none']
if set(CTRL) - set(CTRL_ALL):
    sys.exit('GZ_CTRL: unknown %s, use %s' % (sorted(set(CTRL) - set(CTRL_ALL)), ','.join(CTRL_ALL)))
_lib.FC_Adapt_ConfigDefault.argtypes = [ctypes.POINTER(Adapt)]
_lib.FC_Adapt_ConfigDefault.restype = None
_lib.FC_Adapt_Update.argtypes = [ctypes.POINTER(Adapt)] + [ctypes.POINTER(ctypes.c_float)] * 3 + \
    [ctypes.c_float, ctypes.c_float, ctypes.c_bool, ctypes.POINTER(ctypes.c_float)]
_lib.FC_Adapt_Update.restype = None
_lib.FC_Adapt_TakeIntegrator.argtypes = [ctypes.POINTER(Adapt), ctypes.POINTER(ctypes.c_float)]
_lib.FC_Adapt_TakeIntegrator.restype = ctypes.c_bool
_lib.FC_Battery_Scale.argtypes = [ctypes.POINTER(ctypes.c_float)] + [ctypes.c_float] * 3
_lib.FC_Battery_Scale.restype = ctypes.c_float
adapt = Adapt()
_lib.FC_Adapt_ConfigDefault(ctypes.byref(adapt))
# x500: 4 * 0.7071 * 10.1 N * 0.174 m / 0.0236 kg m^2 and 4 * 10.1 N * 0.016 m / 0.0439 kg m^2
adapt.g0[0] = adapt.g0[1] = float(os.environ.get('GZ_G0_RP', '211'))
adapt.g0[2] = float(os.environ.get('GZ_G0_YAW', '14.8'))
adapt.j[0] = adapt.j[1] = 0.0236
adapt.j[2] = 0.0439
adapt.motor_tau_s = float(os.environ.get('GZ_MOT_TAU', '0.025'))
adapt.lpf_hz = float(os.environ.get('GZ_AD_LPF', '8'))     # this loop runs at ~100 Hz, not 500
adapt.dob_en = 'dob' in CTRL
adapt.indi_en = 'indi' in CTRL
adapt.rls_en = 'rls' in CTRL
adapt.coriolis_en = 'coriolis' in CTRL
adapt.gs_slope = float(os.environ.get('GZ_GS_SLOPE', '1.0')) if 'gs' in CTRL else 0.0
if 'drag' in CTRL:
    pos_cfg.drag_lin = float(os.environ.get('GZ_DRAG_LIN', '0.105'))
    pos_cfg.drag_quad = float(os.environ.get('GZ_DRAG_QUAD', '0'))
if 'mpc' in CTRL:
    pos_cfg.tilt_tau_s = float(os.environ.get('GZ_TILT_TAU', '0.25'))
# GZ_BATT=1: the simulated battery sags with load and drains; thrust goes with V^2
BATT_SIM = os.environ.get('GZ_BATT', '0') == '1'
BATT_V_NOM = 16.0
BATT_DRAIN = float(os.environ.get('GZ_BATT_DRAIN', '0.015'))   # V/s
batt = {'v': BATT_V_NOM, 't0': None}

# --- C land detector + attitude guard (Phase E) --------------------------
# FC_Guard_Init snapshots the base att/rate gains above; from now on the C
# guard owns every STAB/RECOVER gain override and restore.
guard_cfg = GuardConfig()
guard_state = GuardState()
# FC RF telemetry on a pty for drone-rf-tuner (see rftlm_link.py); GZ_RFTLM=0 turns it off
RFTLM = None
if os.environ.get('GZ_RFTLM', '1') == '1':
    from rftlm_link import RftlmLink
    RFTLM = RftlmLink(rate_cfg, float(os.environ.get('GZ_RFTLM_HZ', '100')))   # SIL loop rate
    print('-> rf_tuner link: %s -> %s' % (RFTLM.path, RFTLM.tty), flush=True)
last_rate_sp = [0.0, 0.0, 0.0]   # rate setpoint of the last control step, for the telemetry
last_sp = {'att': (0.0, 0.0, 0.0), 'pos': (0.0, 0.0, 0.0), 'vel': (0.0, 0.0, 0.0), 'mode': 0, 'guard': 0}


def quat_to_euler_deg(q):
    """[w, x, y, z] -> roll, pitch, yaw (ZYX) in degrees."""
    w, x, y, zq = q
    return (math.degrees(math.atan2(2 * (w * x + y * zq), 1 - 2 * (x * x + y * y))),
            math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - zq * x))))),
            math.degrees(math.atan2(2 * (w * zq + x * y), 1 - 2 * (y * y + zq * zq))))
guard_out = GuardOut()
land_cfg = LandConfig()

# fc_hover_t (fc_hover.h): hover thrust (mass) estimator
class HoverState(ctypes.Structure):
    _fields_ = [
        ('hover', ctypes.c_float), ('var', ctypes.c_float), ('hover0', ctypes.c_float),
        ('acc_f', ctypes.c_float), ('thr_f', ctypes.c_float), ('vz_prev', ctypes.c_float),
        ('innov', ctypes.c_float), ('init', ctypes.c_uint), ('valid', ctypes.c_uint),
    ]


_lib.FC_Hover_Init.argtypes = [ctypes.POINTER(HoverState), ctypes.c_float]
_lib.FC_Hover_Init.restype = None
_lib.FC_Hover_Update.argtypes = [ctypes.POINTER(HoverState), ctypes.c_float, ctypes.c_float,
                                 ctypes.c_float, ctypes.c_bool]
_lib.FC_Hover_Update.restype = None
_lib.FC_Hover_TakeoffSearch.argtypes = [ctypes.POINTER(HoverState), ctypes.c_float]
_lib.FC_Hover_TakeoffSearch.restype = None
_lib.FC_Hover_Thrust.argtypes = [ctypes.POINTER(HoverState)]
_lib.FC_Hover_Thrust.restype = ctypes.c_float
HOVER_EST = os.environ.get('GZ_HOVER_EST', '1') == '1'   # GZ_HOVER_EST=0: fixed hover thrust
land_state = LandState()
land_out = LandOut()
_lib.FC_Guard_ConfigDefault(ctypes.byref(guard_cfg))
_lib.FC_Guard_Init(ctypes.byref(guard_cfg), ctypes.byref(guard_state),
                    ctypes.byref(att_cfg), ctypes.byref(rate_cfg))
_lib.FC_Land_ConfigDefault(ctypes.byref(land_cfg))
_lib.FC_Land_Init(ctypes.byref(land_cfg), ctypes.byref(land_state))

# --- state (GIL-locked floats only) ---------------------------------------
st = {'z': None, 'x': None, 'y': None,
      'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0, 'has_q': False,
      'gx': 0.0, 'gy': 0.0, 'gz': 0.0,
      'ax': 0.0, 'ay': 0.0, 'az': 0.0,
      'mx': 0.0, 'my': 0.0, 'mz': 0.0, 'has_mag': False,
      'vx': 0.0, 'vy': 0.0, 'vz': 0.0, 't_pose': None, 'pose_wall': 0.0}

# Velocity is differentiated per pose message over the SIM time stamp. A finite
# difference in the control loop aliases against the ~60 Hz pose stream (it
# alternates between 0 and twice the true value) and corrupts the estimator.
VEL_LPF = float(os.environ.get('GZ_VEL_LPF', '0.5'))


def on_pose(msg):
    for p in msg.pose:
        if p.name == MODEL:
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            if st['t_pose'] is not None and st['x'] is not None:
                dt = t - st['t_pose']
                if 1e-4 < dt < 0.5:
                    for k, v in (('vx', p.position.x - st['x']), ('vy', p.position.y - st['y']),
                                 ('vz', p.position.z - st['z'])):
                        st[k] += VEL_LPF * (v / dt - st[k])
                elif dt >= 0.5 or dt < 0:   # reset / teleport: restart the derivative
                    st['vx'] = st['vy'] = st['vz'] = 0.0
            if st['t_pose'] is None or t != st['t_pose']:
                st['t_pose'] = t
                st['pose_wall'] = time.monotonic()
                st['clk'] = (t, st['pose_wall'])     # one object: read whole by sim_now()
                st['x'] = p.position.x
                st['y'] = p.position.y
                st['z'] = p.position.z
            st['qx'], st['qy'], st['qz'], st['qw'] = (
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
            st['has_q'] = True
            return


_clk = {'last': 0.0, 'off': 0.0}


def sim_now():
    """Gazebo time for the control loop, carried on by the PC clock between poses.

    On a busy PC the simulation runs slower than the PC clock; control computed on
    PC time then brakes late (flights hit the pole at 0.85x). Never goes back."""
    if 'clk' in st:
        t_sim, wall = st['clk']
        t = t_sim + min(time.monotonic() - wall, 0.02) + _clk['off']
        if t < _clk['last'] - 1.0:                   # the world was reset
            _clk['off'] += _clk['last'] - t
            t = _clk['last']
        _clk['last'] = max(_clk['last'] + 5.0e-4, t)   # the estimator needs dt > 0.2 ms
    return _clk['last']


GYRO_LPF = float(os.environ.get('GZ_GYRO_LPF', '0.3'))  # EMA alpha for sim gyro noise
ACCEL_LPF = float(os.environ.get('GZ_ACCEL_LPF', '0.3'))
MAG_LPF = float(os.environ.get('GZ_MAG_LPF', '0.3'))
GYRO_MAX = float(os.environ.get('GZ_GYRO_MAX', '40.0'))  # rad/s sanity gate (mirrors firmware validation)
ACCEL_MAX = float(os.environ.get('GZ_ACCEL_MAX', '80.0'))  # m/s^2 sanity gate
_gp = [0.0, 0.0, 0.0]
_ap = [0.0, 0.0, 0.0]
_mp = [0.0, 0.0, 0.0]


def gyro_valid(x, y, z):
    return (abs(x) <= GYRO_MAX and abs(y) <= GYRO_MAX and abs(z) <= GYRO_MAX
            and math.isfinite(x) and math.isfinite(y) and math.isfinite(z))


def accel_valid(x, y, z):
    return (abs(x) <= ACCEL_MAX and abs(y) <= ACCEL_MAX and abs(z) <= ACCEL_MAX
            and math.isfinite(x) and math.isfinite(y) and math.isfinite(z))


def on_imu(msg):
    x, y, z = msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z
    if not gyro_valid(x, y, z):
        return  # drop out-of-range / NaN sample like firmware does
    _gp[0] += GYRO_LPF * (x - _gp[0])
    _gp[1] += GYRO_LPF * (y - _gp[1])
    _gp[2] += GYRO_LPF * (z - _gp[2])
    st['gx'], st['gy'], st['gz'] = _gp[0], _gp[1], _gp[2]

    ax = msg.linear_acceleration.x
    ay = msg.linear_acceleration.y
    az = msg.linear_acceleration.z
    if not accel_valid(ax, ay, az):
        return
    _ap[0] += ACCEL_LPF * (ax - _ap[0])
    _ap[1] += ACCEL_LPF * (ay - _ap[1])
    _ap[2] += ACCEL_LPF * (az - _ap[2])
    st['ax'], st['ay'], st['az'] = _ap[0], _ap[1], _ap[2]


def on_mag(msg):
    f = msg.field_tesla
    mx = f.x * 1.0e6
    my = f.y * 1.0e6
    mz = f.z * 1.0e6
    if not math.isfinite(mx) or not math.isfinite(my) or not math.isfinite(mz):
        return
    _mp[0] += MAG_LPF * (mx - _mp[0])
    _mp[1] += MAG_LPF * (my - _mp[1])
    _mp[2] += MAG_LPF * (mz - _mp[2])
    st['mx'], st['my'], st['mz'] = _mp[0], _mp[1], _mp[2]
    st['has_mag'] = True


node = _tr.Node()
node.subscribe(_pose_pb.Pose_V, POSE, on_pose)
node.subscribe(_imu_pb.IMU, IMU, on_imu)
node.subscribe(_mag_pb.Magnetometer, MAG, on_mag)
_opts = _tr.AdvertiseMessageOptions()
motor_pub = node.advertise(MOTOR, _act_pb.Actuators, _opts)
_m = _act_pb.Actuators()
_m.velocity.extend([0.0, 0.0, 0.0, 0.0, 0.0])


def publish(w0, w1, w2, w3):
    _m.velocity[:] = [w0, w1, w2, w3, 0.0]
    motor_pub.publish(_m)


def set_pose(x, y, z):
    subprocess.run(['gz', 'service', '-s', '/world/quadcopter_world/set_pose',
                    '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '6000',
                    '--req', f'name: "{MODEL}" position {{ x: {x} y: {y} z: {z} }} '
                             'orientation { x: 0 y: 0 z: 0 w: 1 }'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def alloc_loss(vals):
    # total thrust F = 4*K*w_hover^2; normalized=hover_thrust -> hover.
    # w(n) = sqrt(n / hover_thrust) * w_hover
    hover_w = math.sqrt(MG / (4.0 * K))
    out = []
    for n in vals:
        # the motor model is the plant: fixed, not the controller's (learned) hover thrust
        w = hover_w * math.sqrt(max(0.0, n) / MOTOR_N_HOVER) * batt['v'] / BATT_V_NOM
        out.append(max(0.0, min(WMAX, w)))
    return out


def vel_history():
    if not hasattr(vel_history, 'prev'):
        vel_history.prev = (None, None, None, None)
    return vel_history.prev


RECOVER_TILT = float(os.environ.get('GZ_REC_TILT', '100.0'))
EXIT_TILT = float(os.environ.get('GZ_REC_EXIT', '40.0'))
RECOVER_AIR = float(os.environ.get('GZ_REC_AIR', '0.4'))
GROUND_REC_TQ = float(os.environ.get('GZ_REC_GAIN', '3.0'))
REC_RATE = float(os.environ.get('GZ_REC_RATE', '6.28'))
# Airwobble stabilization: tripped as soon as the airframe starts to lean
# (roll OR pitch OR body angular rate, sustained for a trigger time like
# PX4 FD_FAIL_*_TTRI), holds it level and stops mission flight.
STAB_TILT = float(os.environ.get('GZ_STAB_TILT', '25.0'))     # deg, enter
STAB_TILT_EXIT = float(os.environ.get('GZ_STAB_EXIT', '10.0'))  # deg, resume
STAB_RATE = float(os.environ.get('GZ_STAB_RATE', '2.0'))      # rad/s, enter
STAB_TTRI = float(os.environ.get('GZ_STAB_TTRI', '0.3'))      # s sustained to trip
STAB_HOLD = float(os.environ.get('GZ_STAB_HOLD', '1.5'))      # s stable to resume
STAB_GAIN = float(os.environ.get('GZ_STAB_GAIN', '1.6'))      # rate P boost
STAB_DAMP = float(os.environ.get('GZ_STAB_DAMP', '0.01'))     # rate D added
STAB_RATE_LIM = float(os.environ.get('GZ_STAB_RATELIM', '3.0'))  # rad/s
# Teleport-to-takeoff fallback: if recovery cannot right the drone this long,
# put it back at the original takeoff pose and restart the mission cleanly.
RECOVER_TMOUT = float(os.environ.get('GZ_REC_TMOUT', '8.0'))     # s stuck before teleport
RECOVER_TTRI = float(os.environ.get('GZ_REC_TTRI', '0.3'))       # s sustained to trip
TELEPORT_HALT = float(os.environ.get('GZ_TELE_HALT', '2.0'))     # s motor-off at teleport

HOME_X = 0.0
HOME_Y = 0.0
HOME_Z = 0.0
TELE_LOG = []  # (time, reason) of every teleport event for the acceptance record

_GUARD_NORMAL = 0
_GUARD_STAB = 1
_GUARD_RECOVER = 2

_D2R = math.pi / 180.0
# Feed the env-tunable thresholds into the C guard config (defaults match fc_guard.c).
guard_cfg.stab_roll_enter_rad = STAB_TILT * _D2R
guard_cfg.stab_pitch_enter_rad = STAB_TILT * _D2R
guard_cfg.stab_rate_enter_rad_s = STAB_RATE
guard_cfg.stab_enter_t_s = STAB_TTRI
guard_cfg.stab_roll_exit_rad = STAB_TILT_EXIT * _D2R
guard_cfg.stab_pitch_exit_rad = STAB_TILT_EXIT * _D2R
guard_cfg.stab_rate_exit_rad_s = STAB_RATE
guard_cfg.stab_hold_s = STAB_HOLD
guard_cfg.stab_gain = STAB_GAIN
guard_cfg.stab_damp = STAB_DAMP
guard_cfg.stab_rate_lim = STAB_RATE_LIM
guard_cfg.rec_roll_enter_rad = RECOVER_TILT * _D2R
guard_cfg.rec_pitch_enter_rad = RECOVER_TILT * _D2R
guard_cfg.rec_air_m = RECOVER_AIR
guard_cfg.rec_enter_t_s = RECOVER_TTRI
guard_cfg.rec_roll_exit_rad = EXIT_TILT * _D2R
guard_cfg.rec_pitch_exit_rad = EXIT_TILT * _D2R
guard_cfg.rec_gain = GROUND_REC_TQ
guard_cfg.rec_rate_lim = REC_RATE
guard_cfg.rec_timeout_s = RECOVER_TMOUT


def tilt_deg():
    qx, qy = st['qx'], st['qy']
    cos = max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))
    return math.degrees(math.acos(cos))


def guard_mode_name(mode):
    return {_GUARD_NORMAL: 'NORM', _GUARD_STAB: 'STAB', _GUARD_RECOVER: 'RECOV'}.get(mode, '??')


def teleport_to_takeoff(reason, est_cfg, state):
    print(f'=> TELEPORT ve vi tri cat canh ({HOME_X:.1f},{HOME_Y:.1f},{HOME_Z:.2f}) do: {reason}', flush=True)
    publish(0.0, 0.0, 0.0, 0.0)
    time.sleep(0.2)
    set_pose(HOME_X, HOME_Y, HOME_Z)
    time.sleep(TELEPORT_HALT)
    SLAM_RESET[0] = True              # a new map from the pad
    # restart estimator calibration so attitude re-fuses from the level pose
    _lib.FC_Estimator_Init(ctypes.byref(est_cfg), ctypes.byref(state))
    # restore base gains + re-snapshot, and clear the land detector hysteresis
    _lib.FC_Guard_Reset(ctypes.byref(guard_cfg), ctypes.byref(guard_state),
                        ctypes.byref(att_cfg), ctypes.byref(rate_cfg))
    _lib.FC_Land_Init(ctypes.byref(land_cfg), ctypes.byref(land_state))
    state.pos_valid = 1
    print('-> da reset: doi estimator calibrate lai truoc khi cat canh', flush=True)


def main():
    global HOME_X, HOME_Y, HOME_Z, LIDAR, VIZ, SLAM_LIDAR
    if os.environ.get('GZ_TELEPORT', '0') == '1':
        set_pose(0.0, 0.0, STAR)  # optional: spawn at STAR altitude
    else:
        # Always start from a known pad pose. Without this the vehicle keeps
        # whatever attitude the previous run left it in, and a run that ended in
        # a guard recovery begins tilted over. The estimator then aligns to that
        # tilt, the controller drives it further, and it tumbles on takeoff --
        # which looks like an estimator fault but is only a dirty initial state.
        set_pose(HOME_X, HOME_Y, HOME_Z)
        time.sleep(1.5)
    print(f'PLAN: clim={CLIMB:+} m/s to {ALT:+.2f} m, giu {DUR}s, land={LAND_RATE} m/s', flush=True)

    state = EstimatorState()
    sp = PositionSetpoint()
    out = PositionOut()
    torque = TorqueCmd()
    motor = MotorOutput()
    sample = ImuSample()
    est_cfg2 = EstimatorConfig()
    _lib.FC_Estimator_ConfigDefault(ctypes.byref(est_cfg2))
    _lib.FC_Estimator_Init(ctypes.byref(est_cfg2), ctypes.byref(state))
    state.pos_valid = 1
    est_ready = False
    slam = SlamState()
    slam_buf = (ctypes.c_float * SLAM_BEAMS)()
    slam_acc = (ctypes.c_float * 2)()
    slam_occ = (ctypes.c_float * (2 * SLAM_VIZ_MAX))()
    slam_path, true_path = [], []
    slam_viz_next = 0.0
    slam_scan_next = 0.0
    slam_log_next = 0.0
    slam_was_valid = True
    if SLAM_ON:
        from lidar_sim import GzLidar as _GzLidar
        SLAM_LIDAR = _GzLidar(beams=SLAM_BEAMS, max_range=LIDAR_RANGE)
        print('-> SLAM lidar: dinh vi N/E bang scan matching (khong dung vi tri Gazebo)'
              if SLAM_LIDAR.wait(3.0) else '-> SLAM: KHONG co lidar, dung vi tri Gazebo', flush=True)
    guard_mode = _GUARD_NORMAL

    # --- firmware navigator (fc_mission.c) ---------------------------------
    # The Python side only SHIPS the mission to the C navigator (like a GCS
    # uploading MISSION_ITEMs); all path planning/trajectory computation stays
    # in the flight controller.
    msn_cfg = MissionConfig()
    _lib.FC_Mission_ConfigDefault(ctypes.byref(msn_cfg))
    msn_cfg.loiter_omega = LOIT_OMEGA
    msn_cfg.loiter_ramp_s = LOIT_RAMP
    msn_cfg.accept_xy = XY_ACC_R
    msn_cfg.climb_rate = CLIMB_R
    msn_cfg.descend_rate = DESC_R
    msn_cfg.cruise_speed = CRUISE
    msn_cfg.acc_xy = ACC_XY
    if QGC_LINK is not None:
        QGC_LINK.set_parameters({
            'GZ_SIM_ENABLED': 1.0,
            'IMU_SIM': 1.0,
            'GPS_SIM': 1.0,
            'MAG_SIM': 1.0,
            'FC_ACC_XY_MAX': float(pos_cfg.lim_acc_h),
            'FC_POS_XY_P': float(pos_cfg.gain_pos[0]),
            'FC_POS_Z_P': float(pos_cfg.gain_pos[2]),
            'FC_LOITER_RATE': float(msn_cfg.loiter_omega),
            'FC_CLIMB_RATE': float(msn_cfg.climb_rate),
            'FC_DESC_RATE': float(msn_cfg.descend_rate),
            'FC_XY_CRUISE': float(msn_cfg.cruise_speed),
        })
        QGC_LINK.reload_stored_mission()
    mission = Mission()
    _lib.FC_Mission_Init(ctypes.byref(mission))

    # --- onboard obstacle map + re-planning (fc_planner.c / fc_avoid.c) ----
    avoid = AvoidState()
    if AVOID:
        _lib.FC_Planner_Init(ctypes.c_float(0.0), ctypes.c_float(0.0), ctypes.c_float(AVOID_INFLATE))
        _lib.FC_Avoid_Init(ctypes.byref(avoid), ctypes.c_float(LIDAR_RANGE))
        if LIDAR is None:
            # Gazebo's own lidar when the drone carries one (x500_nav), else ray-cast
            LIDAR = GzLidar(beams=LIDAR_BEAMS, max_range=LIDAR_RANGE)
            if LIDAR.wait(3.0):
                print('-> lidar: Gazebo gpu_lidar /x500/lidar/scan', flush=True)
            else:
                LIDAR = LidarSim(max_range=LIDAR_RANGE)
                print('-> lidar: ray-cast tren hinh hoc world (model khong co lidar)', flush=True)
        RANGE_DOWN = GzRange()
        time.sleep(1.0)
        if RANGE_DOWN.stamp > 0.0:          # publishing (no return on the ground: too close)
            print('-> cam bien khoang cach huong xuong: /x500/range_down', flush=True)
        else:
            print('-> KHONG co cam bien huong xuong (model cu): khong thay mai nha duoi bung', flush=True)
    scan_next = 0.0
    snap_next = 0.0
    viz_next = 0.0
    push_next = 0.0
    occ_buf = (ctypes.c_float * (2 * VIZ_MAX_CELLS))()
    if AVOID and VIZ is None and os.environ.get('GZ_VIZ', '1') == '1':
        VIZ = MarkerViz()
    memory = MapMemory(MAP_DIR) if AVOID else None
    memory_next = 0.0
    acc_xy_max = ACC_XY
    learn = None             # [lowest lidar range, largest setpoint error, climb time, climb overshoot] while learning
    map_alt = None           # the 2-D obstacle map is valid for one flight level
    last_revision = 0
    _explores_seen = 0
    _levels_seen = 0
    qgc_route = None          # re-planned route not yet sent to QGC
    qgc_route_t = 0.0
    last_avoid = AVOID_OK
    scan_buf = (ctypes.c_float * LIDAR_BEAMS)()

    mission_items = [] if QGC_LINK is not None else load_mission()
    sent = load_navigator(mission, mission_items)
    if mission_items:
        recall_map(memory, avoid, mission_items)
    if QGC_LINK is not None:
        print('-> dang cho QGC upload mission qua MAVLink UDP', flush=True)
    else:
        print(f'-> da gui {sent}/{len(mission_items)} lenh vao navigator (C firmware)', flush=True)
    mission_started = False
    guided = False           # flying a QGC Takeoff / Hold, not a mission
    repositioning = False    # flying to a QGC "Go here" target, Hold on arrival
    user_paused = False      # QGC Pause / Hold: navigator paused, Mission resumes it
    qgc_plan = []            # last mission uploaded by QGC
    prev_idx = 0
    t_at_tgt = None
    t_prev = None
    hover = HoverState()
    _lib.FC_Hover_Init(ctypes.byref(hover), ctypes.c_float(HOVER0))
    pos_cfg.hover_thrust = HOVER0
    land_cfg.thr_hover = HOVER0
    mass_reported = False
    touch_t = None          # touchdown time: throttle ramps down, motors stop LAND_HOLD_S later
    touch_thr = None
    t_start = sim_now()
    last_print = 0.0
    fade = 1.0
    launched = False
    max_abs_roll = 0.0
    max_abs_pitch = 0.0
    max_tilt_deg = 0.0
    max_tilt_t = 0.0
    leg_stats = {}
    pid_torque = [0.0, 0.0, 0.0]
    batt_v_filt = ctypes.c_float(0.0)
    batt_scale = 1.0
    adapt_air = False
    log_next = 0.0
    stop_reason = 'timeout'
    log = FlightLog(LOG_PATH or _default_log_path(), [
        ('format', 'stm32h750-gaz-sil-csv'),
        ('time', time.strftime('%Y-%m-%dT%H:%M:%S')),
        ('mission', ' | '.join('%d(%s)' % (it[0], _MAV_NAME.get(it[0], '?'))
                               for it in mission_items)),
        ('mission_src', 'qgc' if QGC_LINK is not None else
         (os.environ.get('GZ_MISSION') or os.environ.get('GZ_MISSION_FILE') or 'default')),
        ('log_hz', LOG_HZ),
        ('thr_hover', pos_cfg.hover_thrust),
        ('acc_hor_max', ACC_H),
        ('loiter_omega', LOIT_OMEGA),
        ('loiter_ramp', LOIT_RAMP),
        ('climb_rate', CLIMB_R),
        ('descend_rate', DESC_R),
        ('accept_xy', XY_ACC_R),
        ('cruise_speed', CRUISE),
        ('ctrl', ','.join(CTRL) or 'none'),
        ('guard_stab_deg', STAB_TILT),
        ('guard_recover_deg', RECOVER_TILT),
        ('guard_stab_ttri', STAB_TTRI),
    ])
    print(f'-> flight log: {log.path}', flush=True)

    def log_event(t_now, name, detail=''):
        log.event(t_now - t_start, name, detail)

    def log_row(t_now, leg_cmd, sp_, vels, thr_, guard_, gc, ml, ld):
        log.row((
            t_now - t_start, leg_cmd, st['x'], st['y'], st['z'],
            -sp_.position_ned[0], -sp_.position_ned[1], -sp_.position_ned[2],
            -sp_.velocity_ned[0], -sp_.velocity_ned[1], -sp_.velocity_ned[2],
            vx, vy, vz,
            math.degrees(roll), math.degrees(pitch), yaw_pose_deg, math.degrees(state.yaw_rad),
            math.degrees(state.roll_rad), math.degrees(state.pitch_rad),
            st['gx'], st['gy'], st['gz'], st['ax'], st['ay'], st['az'],
            thr_, torque.roll_torque, torque.pitch_torque, torque.yaw_torque,
            vels[0], vels[1], vels[2], vels[3],
            out.acc_sp_ned[0], out.acc_sp_ned[1], out.acc_sp_ned[2],
            guard_, gc, ml, ld, int(launched),
            mission.speed_cap, avoid.cp_v_allow, pos_cfg.hover_thrust,
            *last_sp['att'], *last_rate_sp, *pid_torque, *mix_cfg.achieved_torque, *motor.normalized,
            *adapt.k, *adapt.d, batt['v'], batt_scale,
        ))

    def finish_mission(t_now):
        publish(0.0, 0.0, 0.0, 0.0)
        if QGC_LINK is not None:
            QGC_LINK.mission_finished()
        time.sleep(0.5)
        hold_s = 0.0 if t_at_tgt is None else max(0.0, t_now - t_at_tgt)
        print(f'catxinacnhan: dung tren mat dat z={st["z"]:.3f} '
              f'max_abs_roll={max_abs_roll:.2f}deg max_abs_pitch={max_abs_pitch:.2f}deg '
              f'hold={hold_s:.1f}s', flush=True)
        if TELE_LOG:
            print('teleports_xacnhan:', flush=True)
            for t0, why in TELE_LOG:
                print(f'  +{t0 - t_start:7.1f}s  {why}', flush=True)

    try:
        while True:
            now = sim_now()
            z = st['z']
            if z is None or not st['has_q']:
                time.sleep(0.02)
                continue

            # --- feed C estimator with real IMU (gyro + accel + mag) -----------
            sample.timestamp_us = int(now * 1.0e6)
            sample.sequence += 1
            sample.gyro_rad_s[0] = st['gx']
            sample.gyro_rad_s[1] = st['gy']
            sample.gyro_rad_s[2] = st['gz']
            sample.accel_mps2[0] = st['ax']
            sample.accel_mps2[1] = st['ay']
            sample.accel_mps2[2] = st['az']
            sample.mag_ut[0] = st['mx']
            sample.mag_ut[1] = st['my']
            sample.mag_ut[2] = st['mz']
            sample.mag_valid = 1 if st['has_mag'] else 0
            # motors running = in the air for the estimator: no gyro-bias learning
            est_cfg2.in_air = 1 if mission_started else 0
            est_ok = _lib.FC_Estimator_Update(ctypes.byref(est_cfg2), ctypes.byref(state), ctypes.byref(sample))
            if not est_ready:
                if not est_cfg2.initialized:
                    # still calibrating gyro bias at rest -> hold motors off
                    publish(0.0, 0.0, 0.0, 0.0)
                    time.sleep(0.01)
                    continue
                est_ready = True
                print('-> estimator C da khoi tao (gyro + accel + mag)', flush=True)
                t_start = now  # restart the takeoff-kick window now that we have a fused attitude
            elif not est_ok:
                # transient sample out of range: hold, do not disarm the mission
                publish(0.0, 0.0, 0.0, 0.0)
                time.sleep(0.005)
                continue

            if t_prev is None:
                t_prev = now
                HOME_X, HOME_Y, HOME_Z = st['x'], st['y'], z
                print(f'-> HOME = ({HOME_X:.2f},{HOME_Y:.2f},{HOME_Z:.2f}), chuan bi cat canh', flush=True)

            if RFTLM is not None:
                RFTLM.poll(now, busy=bool(guard_state.overridden))
                RFTLM.send(now, list(motor.normalized),
                           (math.degrees(state.roll_rad), math.degrees(state.pitch_rad), math.degrees(state.yaw_rad)),
                           launched, bool(motor.valid),
                           [math.degrees(g) for g in state.gyro_rad_s] + [math.degrees(r) for r in last_rate_sp] +
                           [torque.roll_torque, torque.pitch_torque, torque.yaw_torque,
                            math.sqrt(sum(f * f for f in out.thrust_ned))] +
                           list(state.pos_ned) + list(state.vel_ned), last_sp,
                           list(state.accel_mps2) + (list(sample.mag_ut) if st['has_mag'] else [0.0] * 3) +
                           [math.degrees(b) for b in est_cfg2.gyro_bias_rad_s] +
                           # the sim models no battery or GPS receiver: n/a. Truth = Gazebo pose (x, -y, -z).
                           [float('nan'), float('nan'), 255, 255, float('nan'),
                            wrap_deg(-math.atan2(2 * (st['qw'] * st['qz'] + st['qx'] * st['qy']),
                                                 1 - 2 * (st['qy'] ** 2 + st['qz'] ** 2)) - state.yaw_rad),
                            math.hypot(state.pos_ned[0] - st['x'], state.pos_ned[1] + st['y'])])

            if QGC_LINK is not None:
                # no new pose for 0.5 s: Gazebo is paused or gone -> refuse to arm
                pose_age = time.monotonic() - st['pose_wall']
                QGC_LINK.set_ready('' if pose_age < 0.5 else
                                   'Gazebo pause, khong co pose (%.0fs)' % pose_age)
                QGC_LINK.publish(state, st)
                if now >= snap_next:      # live state for the QGC MAVLink Console, 5 Hz
                    snap_next = now + 0.2
                    QGC_LINK.snapshot = {
                        'roll': state.roll_rad, 'pitch': state.pitch_rad, 'yaw': state.yaw_rad,
                        'gyro': list(state.gyro_rad_s), 'pos': list(state.pos_ned), 'vel': list(state.vel_ned),
                        'gyro_raw': [st['gx'], st['gy'], st['gz']], 'accel': [st['ax'], st['ay'], st['az']],
                        'mag': [st['mx'], st['my'], st['mz']], 'motors': list(_m.velocity[:4]),
                        'thrust': float(out.thrust_ned[2]) * -1.0,
                        'landed': bool(land_out.landed) or not mission_started,
                        'guard': guard_mode_name(guard_mode),
                        'items': c_mission_items(mission), 'index': int(mission.index),
                        'revision': int(mission.revision), 'paused': bool(mission.paused),
                        'avoid_status': ('off' if not AVOID else
                                         {AVOID_OK: 'ok', AVOID_REPLANNED: 're-planned', AVOID_BLOCKED: 'BLOCKED',
                                          AVOID_WAITING: 'waiting for GCS'}.get(int(avoid.status), '?')),
                        'replans': int(avoid.replans),
                        'mpc': int(avoid.mpc) if AVOID else 0,
                        'mpc_plans': int(avoid.mpc_plans) if AVOID else 0,
                        'rrt': int(avoid.rrt) if AVOID else 0,
                        'rrt_plans': int(avoid.rrt_plans) if AVOID else 0,
                        'rrt_routes': int(avoid.rrt_routes) if AVOID else 0,
                        'level_probes': int(avoid.level_probes) if AVOID else 0,
                        'level_alt': float(avoid.level_alt) if AVOID else float('nan'),
                        'clearance': float(avoid.clearance_m) if AVOID else -1.0,
                        'push': math.hypot(avoid.push_ned[0], avoid.push_ned[1]) if AVOID else 0.0,
                        'occupied': int(_lib.FC_Planner_OccupiedCount()) if AVOID else 0,
                    }
                for param_name, param_value in QGC_LINK.take_parameter_updates():
                    value = max(0.1, float(param_value))
                    if param_name == 'FC_ACC_XY_MAX':
                        pos_cfg.lim_acc_h = min(value, 8.0)
                    elif param_name == 'FC_POS_XY_P':
                        pos_cfg.gain_pos[0] = pos_cfg.gain_pos[1] = min(value, 4.0)
                    elif param_name == 'FC_POS_Z_P':
                        pos_cfg.gain_pos[2] = min(value, 4.0)
                    elif param_name == 'FC_LOITER_RATE':
                        msn_cfg.loiter_omega = min(value, 1.5)
                    elif param_name == 'FC_CLIMB_RATE':
                        msn_cfg.climb_rate = min(value, 0.8)
                    elif param_name == 'FC_DESC_RATE':
                        msn_cfg.descend_rate = min(value, 0.8)
                    elif param_name == 'FC_XY_CRUISE':
                        msn_cfg.cruise_speed = min(value, 8.0)

            dt = max(min(now - t_prev, 0.02), 0.000125)
            t_prev = now
            # velocity differentiated per pose message over sim time (on_pose)
            vx, vy, vz = st['vx'], st['vy'], st['vz']

            # In QGC mode, keep the sim parked until a real MAVLink mission has
            # been uploaded, armed, and explicitly started from the GCS.
            if QGC_LINK is not None:
                if mission_started and not QGC_LINK.armed_state():
                    publish(0.0, 0.0, 0.0, 0.0)
                    mission_started = False
                    log_event(now, 'qgc_disarm', 'z=%.2f' % z)
                    print('-> QGC disarm: sim motors stopped', flush=True)
                uploaded_items = QGC_LINK.take_mission()
                if uploaded_items is not None:
                    mission_items = qgc_plan = uploaded_items
                    sent = load_navigator(mission, mission_items)
                    recall_map(memory, avoid, mission_items)
                    print(f'-> QGC mission loaded in C navigator: {sent}/{len(mission_items)} items', flush=True)
                    speed = QGC_LINK.take_speed()
                    msn_cfg.cruise_speed = min(max(speed, 0.5), 8.0) if speed else CRUISE
                    print(f'-> mission cruise speed {msn_cfg.cruise_speed:.2f} m/s', flush=True)
                    log_event(now, 'qgc_mission', ' | '.join(
                        '%d(%s) N=%.1f E=%.1f alt=%.1f r=%g' % (it[0], _MAV_NAME.get(it[0], '?'),
                                                               it[5], it[6], it[7], it[3])
                        for it in mission_items))
                # QGC "Takeoff" (PX4 AUTO.TAKEOFF): climb over the pad, then Hold
                takeoff_alt = QGC_LINK.takeoff_request()
                if takeoff_alt is not None and not mission_started:
                    n0, e0 = st['x'], -st['y']
                    mission_items = [(MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 0.0, float('nan'), n0, e0, takeoff_alt),
                                     (MAV_CMD_NAV_WAYPOINT, 0.0, 0.0, 0.0, float('nan'), n0, e0, takeoff_alt)]
                    load_navigator(mission, mission_items)
                    mission.items[0].flags = FC_MISSION_ITEM_PAUSE_AFTER   # Hold after the climb
                    _lib.FC_Mission_Start(ctypes.byref(mission), ctypes.byref(state))
                    mission_started, guided, t_start = True, True, now
                    log_event(now, 'qgc_takeoff', 'alt=%.1f N=%.2f E=%.2f' % (takeoff_alt, n0, e0))
                    print(f'-> QGC Takeoff: len {takeoff_alt:.1f} m roi giu vi tri (Hold)', flush=True)
                # QGC "Pause" / Hold mode (PX4 AUTO.LOITER): stop where it is.
                # The navigator is paused, not replaced, so Mission resumes the
                # leg it was on; the avoidance does not run meanwhile (it would
                # take the pause for a stop that needs a GCS decision)
                if QGC_LINK.pause_request() and mission_started and launched:
                    # hold where it is (PX4 brakes to a stop), not at the
                    # navigator's reference, which may be behind or ahead
                    mission.ref_x = state.pos_ned[0]
                    mission.ref_y = state.pos_ned[1]
                    mission.ref_v = 0.0
                    _lib.FC_Mission_Pause(ctypes.byref(mission), True)
                    guided, repositioning, user_paused = True, False, True
                    log_event(now, 'qgc_pause', 'N=%.2f E=%.2f alt=%.1f' % (
                        state.pos_ned[0], state.pos_ned[1], -state.pos_ned[2]))
                    print('-> QGC Pause/Hold: dung tai cho (Mission de bay tiep)', flush=True)
                # QGC "Go here" (DO_REPOSITION): fly there through the avoidance
                # planner, then Hold, like PX4
                target = QGC_LINK.reposition_request()
                if target is not None and mission_started and launched:
                    tn, te, talt = target
                    if talt is None:
                        talt = -float(state.pos_ned[2])
                    mission_items = [(MAV_CMD_NAV_WAYPOINT, 0.0, 0.0, 0.0, float('nan'), tn, te, talt)] * 2
                    load_navigator(mission, mission_items)
                    mission.items[0].flags = FC_MISSION_ITEM_PAUSE_AFTER   # Hold at the target
                    _lib.FC_Mission_Start(ctypes.byref(mission), ctypes.byref(state))
                    guided, repositioning, user_paused = False, True, False
                    prev_idx = -1
                    last_revision = int(mission.revision)
                    log_event(now, 'qgc_goto', 'N=%.2f E=%.2f alt=%.1f' % (tn, te, talt))
                    print(f'-> QGC Go here: N={tn:.1f} E={te:.1f} alt={talt:.1f}, roi giu vi tri', flush=True)
                if (repositioning and mission.paused and
                        (not AVOID or int(avoid.status) not in (AVOID_BLOCKED, AVOID_WAITING))):
                    guided, repositioning = True, False    # arrived: Hold (Land / RTL / Go here)
                if guided and mission_started:
                    choice = QGC_LINK.take_decision()      # Land / RTL buttons while holding
                    hold_plan = {2: [(MAV_CMD_NAV_LAND, 0.0, 0.0, 0.0, float('nan'), st['x'], -st['y'], 0.0)],
                                 4: [(MAV_CMD_NAV_RETURN_TO_LAUNCH,) + (0.0,) * 7,
                                     (MAV_CMD_NAV_LAND,) + (0.0,) * 7]}.get(choice)
                    if hold_plan is None and user_paused and QGC_LINK.take_start_request():
                        # Mission after a Pause: carry on with the leg it was on
                        _lib.FC_Mission_Pause(ctypes.byref(mission), False)
                        _lib.FC_Mission_RestartLeg(ctypes.byref(mission))
                        guided = user_paused = False
                        prev_idx = -1
                        log_event(now, 'qgc_resume', 'item %d' % int(mission.index))
                        print('-> QGC Mission: bay tiep sau Pause', flush=True)
                    elif hold_plan is None and qgc_plan and QGC_LINK.take_start_request():
                        hold_plan = qgc_plan              # Start Mission from Hold
                    if hold_plan is not None:
                        mission_items = hold_plan
                        load_navigator(mission, mission_items)
                        _lib.FC_Mission_Start(ctypes.byref(mission), ctypes.byref(state))
                        guided = user_paused = False
                        prev_idx = -1
                        last_revision = int(mission.revision)
                        log_event(now, 'qgc_from_hold', '%d items' % len(mission_items))
                        print(f'-> tu Hold: bay {len(mission_items)} lenh moi', flush=True)
                        if hold_plan is qgc_plan:
                            QGC_LINK.set_progress(0)
                        else:
                            QGC_LINK.decision_applied(choice, True)   # reports AUTO.LAND / AUTO.RTL
                    elif mission.paused and QGC_LINK.custom_mode == PX4_MODE_TAKEOFF:
                        QGC_LINK.set_hold()               # climb finished: PX4 switches to Hold
                if not mission_started and mission_items and QGC_LINK.take_start_request():
                    guided = False
                    _lib.FC_Mission_Start(ctypes.byref(mission), ctypes.byref(state))
                    mission_started = True
                    t_start = now
                    if memory is not None and MAP_DIR:
                        tuned = memory.tuner.start()
                        memory.save()               # a trial that never lands counts as unsafe
                        acc_xy_max, msn_cfg.climb_rate = tuned['acc_xy'], tuned['climb_rate']
                        pos_cfg.lim_vel_up = msn_cfg.climb_rate     # its own limit was the one that counted
                        learn = [float('inf'), 0.0, None, 0.0]
                        log_event(now, 'learn_try', 'flight=%d acc_xy=%.2f climb=%.2f' % (
                            memory.tuner.flights + 1, acc_xy_max, msn_cfg.climb_rate))
                    QGC_LINK.set_progress(0)
                    last_revision = int(mission.revision)
                    log_event(now, 'qgc_start', 'AUTO.MISSION + armed')
                    print('-> QGC MAVLink mission started in C navigator', flush=True)
                if not mission_started:
                    publish(0.0, 0.0, 0.0, 0.0)
                    time.sleep(0.01)
                    continue
            # The direct SIL path starts its configured mission automatically.
            elif not mission_started:
                _lib.FC_Mission_Start(ctypes.byref(mission), ctypes.byref(state))
                mission_started = True
                t_start = now
                print('-> navigator (C firmware) bat dau, quy dao quy dinh boi firmware', flush=True)

            # --- obstacle sensing + onboard re-planning (fc_planner / fc_avoid) ---
            if AVOID and mission_started and launched and not guided:
                if now >= scan_next and z > 0.8:
                    scan_next = now + 0.1
                    # the firmware (fc_avoid) clears the map for a new flight
                    # level itself (band FC_AVOID_MAP_BAND_M, held cells on
                    # the way into a level); here only: scanning has started
                    if map_alt is None:
                        map_alt = z
                    yaw_enu = math.atan2(2 * (st['qw'] * st['qz'] + st['qx'] * st['qy']),
                                         1 - 2 * (st['qy'] ** 2 + st['qz'] ** 2))
                    ranges = LIDAR.scan(st['x'], st['y'], z, yaw_enu, state.roll_rad, state.pitch_rad)
                    for k, rv in enumerate(ranges):
                        scan_buf[k] = rv
                    # the sensor is body-mounted: hits are placed with the
                    # ESTIMATED pose/heading, as on the real vehicle
                    _lib.FC_Planner_AddScan(scan_buf, LIDAR_BEAMS, ctypes.c_float(0.0),
                                            ctypes.c_float(2 * math.pi / LIDAR_BEAMS),
                                            ctypes.c_float(LIDAR_RANGE),
                                            ctypes.c_float(state.pos_ned[0]), ctypes.c_float(state.pos_ned[1]),
                                            ctypes.c_float(state.yaw_rad))
                    if learn is not None and z > 1.5:
                        learn[0] = min([learn[0]] + [r for r in ranges if r > 0.0])
                    if QGC_LINK is not None:
                        QGC_LINK.send_obstacles(ranges, LIDAR_RANGE)
                if (now >= memory_next and map_alt is not None and abs(state.vel_ned[2]) < 0.2
                        and avoid.map_pending == 0 and _lib.FC_Mission_Active(ctypes.byref(mission))):
                    memory_next = now + 1.0
                    memory.step(-state.pos_ned[2], float(avoid.map_alt), state.pos_ned[0], state.pos_ned[1],
                                lambda: planner_occupied(occ_buf), planner_seed)
                av = int(_lib.FC_Avoid_Update(ctypes.byref(avoid), ctypes.byref(mission),
                                              ctypes.byref(state), ctypes.c_float(dt)))
                if QGC_LINK is not None:
                    choice = QGC_LINK.take_decision()
                    if choice is not None:
                        ok_d = bool(_lib.FC_Avoid_Decision(ctypes.byref(avoid), ctypes.byref(mission),
                                                           ctypes.byref(state), ctypes.c_uint32(choice)))
                        print(f'-> QGC chon {choice} ({DECISION_NAME.get(choice, "?")}): '
                              f'{"chap nhan" if ok_d else "tu choi"}', flush=True)
                        log_event(now, 'decision', '%d %s ok=%d N=%.2f E=%.2f' % (
                            choice, DECISION_NAME.get(choice, '?'), ok_d, st['x'], -st['y']))
                        QGC_LINK.decision_applied(choice, ok_d)
                        av = AVOID_OK
                if av in (AVOID_BLOCKED, AVOID_WAITING) and last_avoid not in (AVOID_BLOCKED, AVOID_WAITING):
                    why = 'khong tim duoc duong toi dich' if av == AVOID_BLOCKED else 'da ve diem dau chang'
                    print(f'-> DUNG GIU VI TRI: {why}, cho QGC chon (1..4)', flush=True)
                    log_event(now, 'blocked' if av == AVOID_BLOCKED else 'waiting',
                              'N=%.2f E=%.2f occ=%d' % (st['x'], -st['y'], _lib.FC_Planner_OccupiedCount()))
                    if av == AVOID_BLOCKED:
                        # the map the planner failed on, for offline replay of "no route"
                        k = int(_lib.FC_Planner_GetOccupied(occ_buf, VIZ_MAX_CELLS))
                        log_event(now, 'blocked_map', ' '.join(
                            '%.2f,%.2f' % (occ_buf[2 * i], occ_buf[2 * i + 1]) for i in range(k)))
                    if QGC_LINK is not None:
                        QGC_LINK.request_decision(av == AVOID_BLOCKED)
                last_avoid = av
                if int(mission.revision) != last_revision:
                    last_revision = int(mission.revision)
                    items_c = c_mission_items(mission)
                    mission_items = [it[:8] for it in items_c]
                    cur = int(_lib.FC_Mission_Index(ctypes.byref(mission)))
                    desc = ' | '.join('%d(%s%s) N=%.1f E=%.1f alt=%.1f r=%g' % (
                        it[0], _MAV_NAME.get(it[0], '?'), '*' if it[8] & 1 else '',
                        it[5], it[6], it[7], it[3]) for it in items_c)
                    algo = (('MPC clear=%.2f' % avoid.mpc_clear_m) if avoid.mpc else
                            ('RRT* %d-routes margin=%.1f' % (avoid.rrt_routes, avoid.rrt_clear_m)) if avoid.rrt else
                            ('level %.1f m #%d%s' % (avoid.level_alt, avoid.level_probes,
                                                     (' (%d rejected)' % avoid.level_rejects) if avoid.level_rejects else ''))
                            if avoid.level_probes > _levels_seen else
                            ('explore #%d' % avoid.explores) if avoid.explores > _explores_seen else 'HybridA*')
                    _explores_seen = int(avoid.explores)
                    _levels_seen = int(avoid.level_probes)
                    print(f'-> QUY DAO MOI [{algo}] (rev {last_revision}, lenh hien tai #{cur}): {desc}', flush=True)
                    log_event(now, 'replan', 'algo=%s cur=%d | %s' % (algo.replace(' ', '_'), cur, desc))
                    qgc_route = items_c
                    prev_idx = -1   # force the leg/progress report below
                # the navigator follows every re-plan at once; QGC gets the
                # latest route at most once per QGC_ROUTE_MIN_S (no map flicker)
                if qgc_route is not None and QGC_LINK is not None and now - qgc_route_t >= QGC_ROUTE_MIN_S:
                    QGC_LINK.mission_from_c(qgc_route, int(_lib.FC_Mission_Index(ctypes.byref(mission))))
                    qgc_route, qgc_route_t = None, now

            # current mission leg (from the C navigator) for reporting/disarming
            idx = int(_lib.FC_Mission_Index(ctypes.byref(mission)))
            if idx != prev_idx:
                prev_idx = idx
                if QGC_LINK is not None and not guided:   # progress of the QGC plan only
                    QGC_LINK.set_progress(idx)
                if learn is not None and learn[2] is None and idx > 0:
                    learn[2] = now - t_start
                log_event(now, 'leg', 'idx=%d N=%.2f E=%.2f alt=%.2f' % (idx, st['x'], -st['y'], z))
                if idx < len(mission_items):
                    cur_name = _MAV_NAME.get(mission_items[idx][0], str(mission_items[idx][0]))
                    print(f'-> [{cur_name}] bat dau (lenh #{idx + 1}/{len(mission_items)})', flush=True)
                    if mission_items[idx][0] in (MAV_CMD_NAV_WAYPOINT, MAV_CMD_NAV_LOITER_TURNS, MAV_CMD_NAV_LOITER_TIME):
                        t_at_tgt = now
                elif idx >= len(mission_items) and not _lib.FC_Mission_Active(ctypes.byref(mission)):
                    print('-> mission hoan tat, cho dat xuong', flush=True)
            cur_cmd = mission_items[idx][0] if 0 <= idx < len(mission_items) else None
            leg_cmd = cur_cmd if cur_cmd is not None else -1
            leg_name = _MAV_NAME.get(cur_cmd, 'DONE') if cur_cmd is not None else 'DONE'

            # after the LAND leg: keep descending on the motors until the vehicle
            # is on the ground (it used to cut them at z <= 0.12 m, 13 cm up at
            # 0.3 m/s: a free fall onto the pad); see the touchdown ramp below
            if (mission_started and touch_t is None and not _lib.FC_Mission_Active(ctypes.byref(mission))
                    and (z <= LAND_TOUCH_Z or land_out.landed)):
                touch_t = now
                print('cham dat -> giam ga dan, dung dong co sau %.0fs' % LAND_HOLD_S, flush=True)
                log_event(now, 'touchdown', 'z=%.3f vz=%.2f' % (z, vz))
                if memory is not None:
                    if learn is not None:
                        unsafe = ((['acc_xy'] if learn[0] < MIN_CLEAR_M or learn[1] > MAX_ERR_M else []) +
                                  (['climb_rate'] if learn[3] > MAX_OVER_M else []))
                        climb_s = learn[2] or 0.0
                        memory.tuner.result({'climb_rate': climb_s, 'acc_xy': now - t_start - climb_s}, unsafe)
                        msg = '%.1f s (leo %.1f s), gan nhat %.2f m, lech %.2f m, vot len %.2f m%s | tot nhat: %s' % (
                            now - t_start, climb_s, learn[0], learn[1], learn[3], ' KHONG AN TOAN: ' + '+'.join(unsafe) if unsafe else '',
                            ' '.join('%s=%.2f' % (k, q['best']) for k, q in memory.tuner.p.items()))
                        print('-> hoc: ' + msg, flush=True)
                        log_event(now, 'learn_result', msg)
                        learn = None
                    memory.save()
            if touch_t is not None and now - touch_t >= LAND_HOLD_S:
                print('da dung yen tren mat dat %.0fs -> dung dong co' % LAND_HOLD_S, flush=True)
                stop_reason = 'landed_navigator_parked'
                log_event(now, stop_reason, 'z=%.3f' % z)
                finish_mission(now)
                break

            # Takeoff kick: use the validated equal-thrust launch while near the ground.
            # Gentle + short + only when the drone sits level, so an imperfect spawn
            # (sim is nondeterministic run to run) cannot tip the frame into a flip.
            roll = math.atan2(2 * (st['qw'] * st['qx'] + st['qy'] * st['qz']),
                              1 - 2 * (st['qx'] ** 2 + st['qy'] ** 2))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (st['qw'] * st['qy'] - st['qx'] * st['qz']))))
            qw_, qx_, qy_, qz_ = st['qw'], st['qx'], st['qy'], st['qz']
            yaw_pose_deg = wrap_deg(math.atan2(2 * (qw_ * qz_ + qx_ * qy_),
                                               1 - 2 * (qy_ * qy_ + qz_ * qz_)))
            kick = 860.0
            if (idx == 0 and cur_cmd == MAV_CMD_NAV_TAKEOFF and z < 0.30 and
                    (now - t_start) < 0.40 and abs(roll) < 0.10 and abs(pitch) < 0.10):
                # Feedback takeoff: no blind kick. Ramp thrust gently and hand over
                # to the feedback controller the moment the frame starts moving up
                # or begins to tilt, so an imperfect spawn cannot tip into a flip.
                kick += 30.0
                if kick > 905.0 or (now - t_start) > 0.40:
                    launched = True
                else:
                    publish(kick, kick, kick, kick)
                    log_event(now, 'takeoff_kick', 'w=%.0f' % kick)
                    if now >= log_next:
                        log_next = now + 1.0 / max(LOG_HZ, 0.1)
                        log_row(now, leg_cmd, sp, (kick, kick, kick, kick),
                                0.0, guard_mode, 0, 0, 0)
                    continue
            launched = True

            # --- attitude instability watchdog (C guard: STAB / RECOVER / teleport)
            # Every STAB/RECOVER gain override + restore now lives in fc_guard.c; the
            # Python side feeds |roll| and |pitch| separately (A.1, FD_FAIL_R/P style)
            # + body rate + altitude, then acts on the returned mode / hold-thrust /
            # teleport request.
            pose_tilt = tilt_deg()
            body_rate = math.sqrt(st['gx'] ** 2 + st['gy'] ** 2 + st['gz'] ** 2)
            ok_g = _lib.FC_Guard_Update(ctypes.byref(guard_cfg), ctypes.byref(guard_state),
                                        ctypes.byref(att_cfg), ctypes.byref(rate_cfg),
                                        ctypes.c_float(roll), ctypes.c_float(pitch),
                                        ctypes.c_float(body_rate), ctypes.c_float(z),
                                        ctypes.c_float(dt), ctypes.byref(guard_out))
            if not ok_g or guard_out.valid == 0:
                print('! guard update invalid, disarming', flush=True)
                publish(0.0, 0.0, 0.0, 0.0)
                break
            guard_mode = guard_out.mode
            if guard_out.mode_changed:
                print(f'[{guard_mode_name(guard_mode)}] bat dau: tilt={pose_tilt:.1f}deg '
                      f'roll={math.degrees(roll):.1f} pitch={math.degrees(pitch):.1f} '
                      f'rate={body_rate:.2f}rad/s', flush=True)
                log_event(now, 'guard_' + guard_mode_name(guard_mode).lower(),
                          'tilt=%.1f roll=%.1f pitch=%.1f rate=%.2f'
                          % (pose_tilt, math.degrees(roll), math.degrees(pitch), body_rate))
            if guard_out.teleport_now:
                # stuck: cannot right itself, bring the drone back to the takeoff pad
                log_event(now, 'teleport', 'recovery_timeout')
                teleport_to_takeoff('khong tu dung thang duoc (C guard timeout)', est_cfg2, state)
                TELE_LOG.append((now, 'recovery_timeout'))
                t_prev = None
                _lib.FC_Mission_Start(ctypes.byref(mission), ctypes.byref(state))
                prev_idx = int(_lib.FC_Mission_Index(ctypes.byref(mission)))
                t_at_tgt = None
                t_start = now
                fade = 1.0
                launched = False
                continue

            # --- estimator ground-truth pose feed (NED frame) ------------------
            # Attitude comes from the C estimator (gyro+accel+mag fusion), NOT the
            # pose ground-truth. Position/velocity are still taken from the sim pose
            # (Gazebo +z up = NED -z) and converted to NED for the position loop.
            pos_in = (ctypes.c_float * 3)(st['x'], -st['y'], -z)
            vel_in = (ctypes.c_float * 3)(vx, -vy, -vz)
            if SLAM_ON and SLAM_LIDAR is not None and SLAM_LIDAR.latest is not None:
                if SLAM_RESET[0] and est_ready:
                    # the map frame: here (the pad) and the estimator's north
                    _lib.FC_Slam_Init(ctypes.byref(slam), ctypes.c_float(st['x']), ctypes.c_float(-st['y']),
                                      ctypes.c_float(state.yaw_rad))
                    SLAM_RESET[0] = False
                if slam.inited:
                    _lib.FC_Slam_AccelNed(ctypes.c_float(state.roll_rad), ctypes.c_float(state.pitch_rad),
                                          ctypes.c_float(state.yaw_rad), sample.accel_mps2, slam_acc)
                    _lib.FC_Slam_Propagate(ctypes.byref(slam), slam_acc, ctypes.c_float(dt))
                    if SLAM_REC is not None:
                        SLAM_REC.write('A %.4f %.4f %.4f %.4f %.4f\n' % (now, slam_acc[0], slam_acc[1], vx, -vy))
                    if now >= slam_scan_next:
                        # from the pad on: the map starts where the drone
                        # stands, and the slide of the takeoff kick is seen
                        # (scanning from 0.4 m missed a 3 m slide). The ground
                        # filter takes the lidar's height (0.30 m above the base)
                        slam_scan_next = now + 0.1
                        for k, rv in enumerate(SLAM_LIDAR.scan(st['x'], st['y'], z + 0.30, 0.0,
                                                               state.roll_rad, state.pitch_rad)):
                            slam_buf[k] = rv
                        if SLAM_REC is not None:
                            # replay data: time, Gazebo pose (NED), estimator attitude, ranges
                            yaw_true = math.atan2(2 * (st['qw'] * st['qz'] + st['qx'] * st['qy']),
                                                  1 - 2 * (st['qy'] ** 2 + st['qz'] ** 2))
                            SLAM_REC.write(' '.join('%.4f' % v for v in
                                           [now, st['x'], -st['y'], z, -yaw_true, state.yaw_rad,
                                            state.roll_rad, state.pitch_rad] + list(slam_buf)) + '\n')
                        _lib.FC_Slam_AddScan(ctypes.byref(slam), slam_buf, SLAM_BEAMS, ctypes.c_float(0.0),
                                             ctypes.c_float(2 * math.pi / SLAM_BEAMS), ctypes.c_float(LIDAR_RANGE),
                                             ctypes.c_float(state.yaw_rad), ctypes.c_float(state.roll_rad),
                                             ctypes.c_float(state.pitch_rad))
                    # no GPS: north/east and their velocity from the lidar
                    if SLAM_FEED:
                        pos_in[0], pos_in[1] = slam.pn, slam.pe
                        vel_in[0], vel_in[1] = slam.vn, slam.ve
                    valid = bool(_lib.FC_Slam_Valid(ctypes.byref(slam)))
                    if valid != slam_was_valid:
                        print('[SLAM] ' + ('dinh vi lai duoc' if valid else 'MAT DINH VI (khong khop duoc lidar)'),
                              flush=True)
                        log_event(now, 'slam_' + ('ok' if valid else 'lost'), '')
                        slam_was_valid = valid
                    if VIZ is not None and z > 0.4:
                        if not slam_path or math.hypot(slam.pn - slam_path[-1][0], slam.pe - slam_path[-1][1]) > 0.2:
                            slam_path.append((slam.pn, slam.pe, -z))
                            true_path.append((st['x'], -st['y'], -z))
                            del slam_path[:-3000], true_path[:-3000]
                        if now >= slam_viz_next:
                            slam_viz_next = now + 1.0
                            k = _lib.FC_Slam_Occupied(slam_occ, SLAM_VIZ_MAX)
                            VIZ.slam([(slam_occ[2 * i], slam_occ[2 * i + 1]) for i in range(k)], z,
                                     slam_path, true_path)
                    if now >= slam_log_next:
                        slam_log_next = now + 1.0
                        err = math.hypot(slam.pn - st['x'], slam.pe + st['y'])
                        log_event(now, 'slam', 'err=%.3f score=%.2f matched=%d rejected=%d'
                                  % (err, slam.score, slam.matched, slam.rejected))
            _lib.FC_Estimator_FeedPosition(ctypes.byref(state), pos_in, vel_in)

            # --- position loop --------------------------------------------------
            if guard_mode != _GUARD_NORMAL:
                # Level-hold override commanded by the C guard: drone upright, held in
                # place at the guard's hold thrust. All gain overrides are already
                # applied/restored by fc_guard.c inside att_cfg/rate_cfg.
                att_sp = (ctypes.c_float * 4)(1.0, 0.0, 0.0, 0.0)
                rate_sp = (ctypes.c_float * 3)(0.0, 0.0, 0.0)
                torque_axis = (ctypes.c_float * 3)(0.0, 0.0, 0.0)
                if not _lib.FC_Attitude_Update(ctypes.byref(att_cfg), ctypes.byref(state), att_sp,
                                               ctypes.c_float(0.0), rate_sp):
                    print('! attitude update invalid during hold, disarming', flush=True)
                    publish(0.0, 0.0, 0.0, 0.0)
                    break
                if not _lib.FC_RateControl_Update(ctypes.byref(rate_cfg), rate_sp, state.gyro_rad_s,
                                                  ctypes.c_float(dt), ctypes.c_bool(False), torque_axis):
                    print('! rate update invalid during hold, disarming', flush=True)
                    publish(0.0, 0.0, 0.0, 0.0)
                    break
                _lib.FC_Adapt_Update(ctypes.byref(adapt), (ctypes.c_float * 3)(*torque_axis), state.gyro_rad_s,
                                     mix_cfg.achieved_torque, 1.0, dt, False, torque_axis)
                torque.roll_torque = torque_axis[0]
                torque.pitch_torque = torque_axis[1]
                torque.yaw_torque = torque_axis[2]
                thr = max(0.0, min(1.0, guard_out.thrust_hold))
                if not _lib.FC_Mixer_Compute(ctypes.byref(mix_cfg), ctypes.byref(torque), ctypes.c_float(thr),
                                             ctypes.c_bool(True), ctypes.byref(motor)):
                    print('! mixer invalid during hold, disarming', flush=True)
                    publish(0.0, 0.0, 0.0, 0.0)
                    break
                vels = alloc_loss(list(motor.normalized))
                publish(*vels)
                tag = guard_mode_name(guard_mode)
                print(f'[{tag}] tilt={pose_tilt:5.1f} r={body_rate:4.2f} z={z:+.2f} '
                      f'tq={torque.roll_torque:+.2f},{torque.pitch_torque:+.2f},{torque.yaw_torque:+.2f} '
                      f'w={(vels[0]+vels[1]+vels[2]+vels[3])/4:6.0f}', flush=True)
                if now >= log_next:
                    log_next = now + 1.0 / max(LOG_HZ, 0.1)
                    log_row(now, leg_cmd, sp, vels, thr, guard_mode, 0, 0, 0)
                time.sleep(0.01)
                continue

            # --- trajectory setpoint from the C mission navigator -------------------
            # The firmware plans the whole flight (climb profile, loiter spiral with
            # analytic velocity/accel feed-forward, RTL, descent) and streams a
            # vehicle_trajectory_setpoint; Python simply tracks it.
            msn_cfg.load_ratio = pos_cfg.hover_thrust / HOVER0
            ok_m = _lib.FC_Mission_Update(ctypes.byref(msn_cfg), ctypes.byref(mission),
                                          ctypes.byref(state), ctypes.c_float(dt), ctypes.byref(sp))
            if not ok_m or not mission_started:
                # no active mission: over the pad, going down until touchdown like
                # the last setpoint of FC_Mission_Update; the ramp below does the rest
                sp.position_ned[0] = mission.ref_x
                sp.position_ned[1] = mission.ref_y
                sp.position_ned[2] = float('nan') if mission_started else -0.05
                sp.velocity_ned[0] = 0.0
                sp.velocity_ned[1] = 0.0
                sp.velocity_ned[2] = msn_cfg.descend_rate if mission_started else 0.0
                sp.acceleration_ned[0] = 0.0
                sp.acceleration_ned[1] = 0.0
                sp.acceleration_ned[2] = 0.0
                sp.yaw_ned = state.yaw_rad
                sp.yawspeed = 0.0
            elif AVOID and launched and map_alt is not None:
                # local layer: obstacles push the setpoint away (potential field)
                _lib.FC_Avoid_Repulse(ctypes.byref(avoid), ctypes.byref(state), ctypes.byref(sp),
                                      ctypes.c_float(dt))
                if VIZ is not None and now >= push_next:
                    push_next = now + 0.2
                    VIZ.push(state.pos_ned[0], state.pos_ned[1], -state.pos_ned[2],
                             avoid.push_ned[0], avoid.push_ned[1])
                if VIZ is not None and now >= viz_next:
                    viz_next = now + 1.0
                    alt_now = -float(state.pos_ned[2])
                    route = [(state.pos_ned[0], state.pos_ned[1], -alt_now)]
                    for it in c_mission_items(mission)[int(mission.index):]:
                        if it[0] in (MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_LAND):
                            route.append((0.0, 0.0, -alt_now))
                        else:
                            route.append((it[5], it[6], -(it[7] if it[7] > 0.5 else alt_now)))
                    VIZ.route(route)
                    k = int(_lib.FC_Planner_GetOccupied(occ_buf, VIZ_MAX_CELLS))
                    VIZ.obstacles([(occ_buf[2 * i], occ_buf[2 * i + 1]) for i in range(k)],
                                  alt_now if math.isnan(avoid.map_alt) else float(avoid.map_alt))
            if AVOID and launched and mission_started:
                # last layer, every mode: never faster than it can stop before
                # a mapped obstacle; creep while too low for the lidar
                _lib.FC_Avoid_Constrain(ctypes.byref(avoid), ctypes.byref(state), ctypes.byref(sp),
                                        ctypes.c_float(pos_cfg.gain_pos[0]))
                # and never down onto a roof (the ground itself is allowed: landing)
                _lib.FC_Avoid_ConstrainDown(ctypes.byref(avoid), ctypes.byref(state), ctypes.byref(sp),
                                            ctypes.c_float(RANGE_DOWN.read()), ctypes.c_float(dt))
            if learn is not None and z > 1.5 and mission_started:
                if learn[2] is not None and now - t_start < learn[2] + 5.0:     # just climbed
                    learn[3] = max(learn[3], -state.pos_ned[2] + sp.position_ned[2])
                learn[1] = max(learn[1], math.hypot(sp.position_ned[0] - state.pos_ned[0],
                                                    sp.position_ned[1] - state.pos_ned[1]))
            # never much faster than the mission speed, whatever the position
            # error (a far setpoint after a disturbance made 7-10 m/s rushes)
            pos_cfg.lim_vel_h = msn_cfg.cruise_speed + 1.0
            ok = _lib.FC_Position_Update(ctypes.byref(pos_cfg), ctypes.byref(state),
                                         ctypes.byref(sp), ctypes.c_float(dt), ctypes.byref(out))
            if not ok or not out.valid:
                print('! position update invalid, disarming', flush=True)
                publish(0.0, 0.0, 0.0, 0.0)
                break
            if HOVER_EST:
                # mass estimation -> hover thrust. The position/velocity loops output
                # m/s^2 and thrust = acc * T_h / g, so feed-forward and gains follow the
                # mass through T_h (no extra m/m0 factor). Off the ground (> 0.5 m, no
                # ground effect), normal flight only.
                _lib.FC_Hover_Update(ctypes.byref(hover), ctypes.c_float(-out.thrust_ned[2]), ctypes.c_float(vz),
                                     ctypes.c_float(dt),
                                     ctypes.c_bool(launched and z > 0.5 and touch_t is None and guard_mode == 0))
                if (launched and cur_cmd == MAV_CMD_NAV_TAKEOFF and touch_t is None
                        and z < 0.5 and vz < 0.1):
                    _lib.FC_Hover_TakeoffSearch(ctypes.byref(hover), ctypes.c_float(dt))
                pos_cfg.hover_thrust = _lib.FC_Hover_Thrust(ctypes.byref(hover))
                land_cfg.thr_hover = pos_cfg.hover_thrust
                # horizontal acceleration the thrust margin allows at constant altitude,
                # g*sqrt((T_max/T_h)^2 - 1), half of it kept for altitude and attitude
                th = pos_cfg.hover_thrust
                msn_cfg.acc_xy = min(acc_xy_max, 0.5 * 9.80665 * math.sqrt(max(1.0 / (th * th) - 1.0, 0.0)))
                if hover.valid and not mass_reported:
                    mass_reported = True
                    m_kg = MG / 9.80665 * th / HOVER0
                    print('can drone: hover thrust %.3f -> khoi luong %.2f kg (rong %.2f kg)'
                          % (th, m_kg, MG / 9.80665), flush=True)
                    log_event(now, 'mass_est', 'hover=%.3f m=%.2fkg z=%.2f' % (th, m_kg, z))

            # --- attitude + rate loop ------------------------------------------
            # PX4 split: mc_att_control (attitude error -> body rate setpoint), then
            # mc_rate_control (rate error -> torque). FC_RateControl_Update is the
            # exact C rate loop; the Python side only marshals the two setpoints.
            att_sp = (ctypes.c_float * 4).from_address(ctypes.addressof(out) + 24)
            yaw_r = out.yaw_rate_sp
            rate_sp = (ctypes.c_float * 3)(0.0, 0.0, 0.0)
            torque_axis = (ctypes.c_float * 3)(0.0, 0.0, 0.0)
            if not _lib.FC_Attitude_Update(ctypes.byref(att_cfg), ctypes.byref(state), att_sp,
                                           ctypes.c_float(yaw_r), rate_sp):
                print('! attitude update invalid, disarming', flush=True)
                publish(0.0, 0.0, 0.0, 0.0)
                break
            last_rate_sp[:] = rate_sp
            last_sp.update(att=quat_to_euler_deg(att_sp), pos=tuple(sp.position_ned), vel=tuple(sp.velocity_ned),
                           mode=max(0, leg_cmd), guard=int(guard_mode))

            # rate loop: feed C rate counters with actual body rates (gyro)
            if not _lib.FC_RateControl_Update(ctypes.byref(rate_cfg), rate_sp, state.gyro_rad_s,
                                              ctypes.c_float(dt),
                                              ctypes.c_bool(_lib.FC_Adapt_TakeIntegrator(ctypes.byref(adapt), rate_cfg.rate_int)),
                                              torque_axis):
                print('! rate update invalid, disarming', flush=True)
                publish(0.0, 0.0, 0.0, 0.0)
                break
            # same order as FC_Task: battery scale, load-adaptive layer, mixer
            if BATT_SIM:
                if batt['t0'] is None and launched:
                    batt['t0'] = now
                used = 0.0 if batt['t0'] is None else BATT_DRAIN * (now - batt['t0'])
                batt['v'] = max(13.2, 16.4 - used - 1.0 * sum(motor.normalized) / 4.0)
            batt_scale = _lib.FC_Battery_Scale(ctypes.byref(batt_v_filt), batt['v'],
                                               BATT_V_NOM if 'batt' in CTRL else 0.0, dt)
            adapt_air = launched and (not land_out.ground_contact if adapt_air else z > 0.5 and touch_t is None)
            u_applied = (ctypes.c_float * 3)(*(a / batt_scale for a in mix_cfg.achieved_torque))
            pid_torque[:] = torque_axis
            _lib.FC_Adapt_Update(ctypes.byref(adapt), (ctypes.c_float * 3)(*torque_axis), state.gyro_rad_s,
                                 u_applied, pos_cfg.hover_thrust / HOVER0, dt, adapt_air, torque_axis)
            # GZ_SYSID=A: torque doublet (+A 0.1 s, -A 0.1 s) every 2 s above 1.5 m,
            # cycling roll/pitch/yaw, so drone-rf-tuner/tools/gazebo_sysid.py can fit
            # the rate plant (gain, motor tau). Log with GZ_LOG_HZ=1000 (every step).
            if SYSID_AMP > 0.0 and launched and z > 1.5:
                ph = (now - t_start) % 2.0
                if 1.0 <= ph < 1.2:
                    torque_axis[int((now - t_start) // 2.0) % 3] += SYSID_AMP if ph < 1.1 else -SYSID_AMP
            torque.roll_torque = torque_axis[0] * batt_scale
            torque.pitch_torque = torque_axis[1] * batt_scale
            torque.yaw_torque = torque_axis[2] * batt_scale

            # --- vertical thrust -------------------------------------------------
            # out.thrust_ned is the NED thrust vector from the C position controller;
            # its magnitude equals the normalized collective for the mixer.
            thrust_vec = (out.thrust_ned[0], out.thrust_ned[1], out.thrust_ned[2])
            thr = math.sqrt(thrust_vec[0] ** 2 + thrust_vec[1] ** 2 + thrust_vec[2] ** 2)
            if not math.isfinite(thr):
                thr = 0.0
            thr = max(0.12, min(1.0, thr))
            if touch_t is not None:
                # on the ground: throttle down gradually to idle, never a cut
                if touch_thr is None:
                    touch_thr = thr
                k = min(1.0, (now - touch_t) / LAND_RAMP_S)
                thr = min(thr, touch_thr + (0.12 - touch_thr) * k)

            # --- C land detector (phase E): same feed as firmware, gated by armed.
            # Only finalize when the mission is actually launched (active thrust);
            # during the initial ground calibration the motors are off and the
            # detector rightfully sees a "landed" state we must ignore.
            if launched:
                rot_xy = math.sqrt(st['gx'] ** 2 + st['gy'] ** 2)
                accel_norm = math.sqrt(st['ax'] ** 2 + st['ay'] ** 2 + st['az'] ** 2)
                ok_l = _lib.FC_Land_Update(ctypes.byref(land_cfg), ctypes.byref(land_state),
                                           ctypes.c_float(thr), ctypes.c_float(vz),
                                           ctypes.c_float(math.hypot(vx, vy)),
                                           ctypes.c_float(rot_xy), ctypes.c_float(accel_norm),
                                           ctypes.c_float(z), ctypes.c_float(dt), ctypes.byref(land_out))
                if not ok_l:
                    print('! land update invalid, disarming', flush=True)
                    publish(0.0, 0.0, 0.0, 0.0)
                    break
                if land_out.landed and touch_t is None:
                    # landed: throttle down and stop LAND_HOLD_S later, like the LAND leg
                    touch_t = now
                    print('phat hien da cham dat (C land detector) -> giam ga dan', flush=True)
                    log_event(now, 'touchdown', 'land_detector z=%.3f' % z)

            # --- mixer ----------------------------------------------------------
            if not _lib.FC_Mixer_Compute(ctypes.byref(mix_cfg), ctypes.byref(torque), ctypes.c_float(thr * batt_scale),
                                         ctypes.c_bool(True), ctypes.byref(motor)):
                print('! mixer compute invalid, disarming', flush=True)
                publish(0.0, 0.0, 0.0, 0.0)
                break
            if not motor.valid:
                print('! mixer output invalid, disarming', flush=True)
                publish(0.0, 0.0, 0.0, 0.0)
                break
            vels = alloc_loss(list(motor.normalized))
            if z < 0.25 and (cur_cmd == MAV_CMD_NAV_LAND or not _lib.FC_Mission_Active(ctypes.byref(mission))):
                vels = [v * fade for v in vels]
            publish(*vels)

            max_abs_roll = max(max_abs_roll, abs(math.degrees(roll)))
            max_abs_pitch = max(max_abs_pitch, abs(math.degrees(pitch)))
            tilt_now = pose_tilt
            if tilt_now > max_tilt_deg:
                max_tilt_deg, max_tilt_t = tilt_now, now - t_start
            ls = leg_stats.setdefault(leg_name, {'t0': now - t_start, 'max_tilt': 0.0,
                                                 'max_roll': 0.0, 'max_pitch': 0.0,
                                                 'min_z': z, 'max_yaw_err': 0.0, 'n': 0})
            ls['max_tilt'] = max(ls['max_tilt'], tilt_now)
            ls['max_roll'] = max(ls['max_roll'], abs(math.degrees(roll)))
            ls['max_pitch'] = max(ls['max_pitch'], abs(math.degrees(pitch)))
            ls['min_z'] = min(ls['min_z'], z)
            # Gazebo pose yaw is ENU (+Z up); the estimator yaw follows NED/FRD
            # (+Z down), so the same physical heading has the opposite sign.
            yaw_pose_ned = -math.radians(yaw_pose_deg)
            ls['max_yaw_err'] = max(ls['max_yaw_err'],
                                    abs(wrap_deg(yaw_pose_ned - state.yaw_rad)))
            ls['n'] += 1
            if now >= log_next:
                log_next = now + 1.0 / max(LOG_HZ, 0.1)
                log_row(now, leg_cmd, sp, vels, thr, guard_mode,
                        land_out.ground_contact, land_out.maybe_landed, land_out.landed)
            if DBG:
                print(f'F: z={z:+.2f} ref={-sp.position_ned[2]:+.2f} vz={vz:+.2f} r={math.degrees(roll):+.1f} '
                      f'p={math.degrees(pitch):+.1f} thr={thr:.3f} tq=({torque.roll_torque:+.2f},'
                      f'{torque.pitch_torque:+.2f},{torque.yaw_torque:+.2f}) w=({"%03d" % vels[0]},'
                      f'{"%03d" % vels[1]},{"%03d" % vels[2]},{"%03d" % vels[3]})', flush=True)
            if now - last_print >= 0.5:
                last_print = now
                hold_s = 0.0 if t_at_tgt is None else max(0.0, now - t_at_tgt)
                print(f'[{leg_name:9s}] z={z:+6.3f} ref={-sp.position_ned[2]:+5.2f} vz={vz:+5.2f} '
                      f'r={math.degrees(roll):+6.1f} p={math.degrees(pitch):+6.1f} '
                      f'yaw_pose_enu={yaw_pose_deg:+7.1f} yaw_est_ned={math.degrees(state.yaw_rad):+7.1f} '
                      f'gz={st["gz"]:+6.3f} tq_y={torque.yaw_torque:+5.2f} '
                      f'w={(vels[0] + vels[1] + vels[2] + vels[3]) / 4:6.0f} hold={hold_s:6.1f}s', flush=True)
            time.sleep(0.01)
    finally:
        close_log(log, t_start, leg_stats, max_tilt_deg, max_tilt_t,
                  max_abs_roll, max_abs_pitch, stop_reason)


def close_log(log, t_start, leg_stats, max_tilt_deg, max_tilt_t,
              max_abs_roll, max_abs_pitch, stop_reason):
    """Flush the flight log and print the per-leg summary used to compare runs."""
    if log.rows == 0:
        # nothing flown (e.g. stopped while waiting for a QGC mission): no empty CSV
        log.close(summary={})
        os.remove(log.path)
        return
    if leg_stats:
        print('%-10s %8s %8s %8s %8s %8s' %
              ('leg', 't0[s]', 'maxtilt', 'maxroll', 'maxpitch', 'maxyawE'), flush=True)
        for name, s in leg_stats.items():
            print('%-10s %8.1f %8.1f %8.1f %8.1f %8.1f' %
                  (name, s['t0'], s['max_tilt'], s['max_roll'], s['max_pitch'],
                   s['max_yaw_err']), flush=True)
    log.close(summary={
        'rows': log.rows,
        'stop': stop_reason,
        'max_tilt_deg': round(max_tilt_deg, 2),
        'max_tilt_t': round(max_tilt_t, 2),
        'max_abs_roll': round(max_abs_roll, 2),
        'max_abs_pitch': round(max_abs_pitch, 2),
        'events': len(log.events),
    })
    print('-> log: %s (%d rows, %d events, stop=%s, max_tilt=%.1fdeg @%.1fs)' %
          (log.path, log.rows, len(log.events), stop_reason, max_tilt_deg, max_tilt_t), flush=True)
    for t0, name, detail in log.events:
        print('   +%7.1fs  %-16s %s' % (t0, name, detail), flush=True)


if __name__ == '__main__':
    try:
        main()
        # QGC mode: like a real vehicle, stay connected after landing and wait
        # for the next upload / Start Mission (each flight gets its own CSV).
        # a fixed GZ_LOG path holds one flight: the next one would truncate it
        while QGC_LINK is not None and not LOG_PATH:
            print('-> san sang cho mission QGC tiep theo', flush=True)
            main()
    except KeyboardInterrupt:
        print('stopped (Ctrl-C)', flush=True)
    finally:
        publish(0.0, 0.0, 0.0, 0.0)
        time.sleep(0.2)
        if LIDAR is not None:
            LIDAR.close()
        if VIZ is not None:
            VIZ.close()
        if QGC_LINK is not None:
            QGC_LINK.close()
        if RFTLM is not None:
            RFTLM.close()
        print('done', flush=True)
