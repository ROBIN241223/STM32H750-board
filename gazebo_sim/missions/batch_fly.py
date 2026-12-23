#!/usr/bin/env python3
"""Fly many headless Gazebo missions in parallel and keep every log.

Each flight gets a fresh headless Gazebo (own GZ_PARTITION), a fresh controller
(px4_x500.py in QGC mode, own UDP port) and gcs_emulator.py standing in for QGC.
Per flight, in OUT/NNN-<plan>/:
  gz.log          Gazebo server output
  controller.log  controller stdout (legs, re-plans, summary)
  flight.csv      controller flight log (Gazebo pose + setpoints, 25 Hz)
  gcs.log         MAVLink seen by the GCS side (upload, mission ids, track, acks)

Usage: batch_fly.py OUT --first 1 --count 20 [--parallel 3] [--plans straight,square_circle]
"""
import argparse, os, signal, subprocess, sys, threading, time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
WORLD = os.path.join(SIM, 'worlds', 'obstacle_course.world.sdf')

ap = argparse.ArgumentParser()
ap.add_argument('out')
ap.add_argument('--first', type=int, default=1)
ap.add_argument('--count', type=int, default=1)
ap.add_argument('--parallel', type=int, default=3)
ap.add_argument('--plans', default='straight,square_circle,cylinder2,cylinder3')
ap.add_argument('--timeout', type=float, default=420.0)
ap.add_argument('--gui', action='store_true', help='slot 0 opens the Gazebo window, to watch its flights')
ap.add_argument('--slot-offset', type=int, default=0, help='first partition/port slot (run beside another batch)')
args = ap.parse_args()
plans = args.plans.split(',')


def relay(ctl_port, gcs_ports, alive):
    """UDP tee for the watched slot: the controller sends to ctl_port, every
    packet goes to each GCS port (the emulator and QGC on 14550), and what
    either GCS sends back goes to the controller. QGC only watches: the
    emulator uploads and starts the mission."""
    import socket, select
    a = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    a.bind(('127.0.0.1', ctl_port))
    b = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    b.bind(('127.0.0.1', 0))
    ctl = None
    while alive.is_set():
        for s in select.select([a, b], [], [], 0.2)[0]:
            data, src = s.recvfrom(65535)
            if s is a:
                ctl = src
                for gp in gcs_ports:
                    b.sendto(data, ('127.0.0.1', gp))
            elif ctl is not None:
                a.sendto(data, ctl)
    a.close()
    b.close()


def stop(p):
    if p and p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()


def fly(job):
    n, slot = job
    plan = plans[(n - 1) % len(plans)]
    d = os.path.join(args.out, '%03d-%s' % (n, plan))
    os.makedirs(d, exist_ok=True)
    env = dict(os.environ, GZ_IP='127.0.0.1', GZ_PARTITION='batch%d' % slot,
               GZ_SIM_RESOURCE_PATH=os.path.join(SIM, 'models'),
               GZ_SIM_SYSTEM_PLUGIN_PATH=os.path.join(SIM, 'imu_plugin'))
    env.setdefault('GZ_MAP_DIR', '')    # flights stay independent unless asked to share maps
    port = 14600 + slot
    gz = ctl = None
    gui = args.gui and slot == args.slot_offset
    files = [open(os.path.join(d, f), 'w') for f in ('gz.log', 'controller.log', 'gcs.log')]
    result = 'fail'
    try:
        if gui:
            env.setdefault('DISPLAY', ':1')
        gz = subprocess.Popen(['gz', 'sim', '--force-version', '10', '-r', WORLD] if gui else
                              ['gz', 'sim', '--force-version', '10', '-s', '-r', '--headless-rendering', WORLD],
                              env=env, stdout=files[0], stderr=subprocess.STDOUT, start_new_session=True)
        t0 = time.time()
        while b'/world/quadcopter_world/pose/info' not in subprocess.run(
                ['gz', 'topic', '-l'], env=env, capture_output=True).stdout:
            if time.time() - t0 > 60 or gz.poll() is not None:
                raise RuntimeError('gazebo did not start')
            time.sleep(1)
        ctl_port = port
        if gui:
            # QGC on 14550 watches this flight too (map, re-planned route, messages)
            ctl_port = port + 100
            alive = threading.Event()
            alive.set()
            tee = threading.Thread(target=relay, args=(ctl_port, (port, 14550), alive), daemon=True)
            tee.start()
        cenv = dict(env, GZ_QGC='1', GZ_QGC_UDP_PORT=str(ctl_port), GZ_LOG=os.path.join(d, 'flight.csv'))
        ctl = subprocess.Popen(['/usr/bin/python3', '-u', os.path.join(SIM, 'controller', 'px4_x500.py'),
                                '3', '180', '0.3', '0.3', 'qgc'],
                               env=cenv, stdout=files[1], stderr=subprocess.STDOUT, start_new_session=True)
        gcs = subprocess.run(['/usr/bin/python3', '-u', os.path.join(HERE, 'gcs_emulator.py'),
                              os.path.join(HERE, plan + '.plan'), str(port)],
                             env=env, stdout=files[2], stderr=subprocess.STDOUT, timeout=args.timeout)
        result = 'ok' if gcs.returncode == 0 else 'gcs_rc%d' % gcs.returncode
    except subprocess.TimeoutExpired:
        result = 'timeout'
    except Exception as e:  # keep the batch going; the reason lands in result.txt
        result = 'error:%s' % e
    finally:
        if 'alive' in locals():
            alive.clear()
        stop(ctl)   # SIGINT: controller closes the CSV with its summary
        stop(gz)
        for f in files:
            f.close()
        open(os.path.join(d, 'result.txt'), 'w').write(result + '\n')
    print('%03d %-14s slot%d %s' % (n, plan, slot, result), flush=True)
    return result


jobs = list(range(args.first, args.first + args.count))
with ThreadPoolExecutor(args.parallel) as ex:
    # slot = worker index so two live flights never share a partition or port
    free = list(range(args.slot_offset, args.slot_offset + args.parallel))
    lock = threading.Lock()

    def run(n):
        with lock:
            slot = free.pop()
        try:
            return fly((n, slot))
        finally:
            with lock:
                free.append(slot)
    results = list(ex.map(run, jobs))
print('done: %d ok / %d' % (results.count('ok'), len(results)))
