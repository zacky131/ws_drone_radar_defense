#!/usr/bin/python3
"""Compare each PX4 instance's heading with Gazebo truth, and measure the magnetic declination
that Gazebo actually simulates (from sensor_mag and the true attitude; drones must be level).

    scripts/check_heading.py [N=3] [model=drd_x500_gimbal]

Run while a simulation is up. With drd_x500_gimbal (PX4-simulated magnetometer) the simulated
declination should equal PX4's WMM value and the heading error stay below ~1 deg.
"""

import math
import os
import re
import subprocess
import sys

N = int(sys.argv[1]) if len(sys.argv) > 1 else 3
MODEL = sys.argv[2] if len(sys.argv) > 2 else 'drd_x500_gimbal'
BIN = os.path.expanduser('~/PX4-Autopilot/build/px4_sitl_default/bin')


def run(cmd):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


for i in range(N):
    att = run([f'{BIN}/px4-listener', '--instance', str(i), 'vehicle_attitude'])
    m = re.search(r'Yaw: ([-\d.]+) deg', att)
    # average 10 samples: sensor noise is about 0.4 deg of declination per sample
    mag = ''.join(run([f'{BIN}/px4-listener', '--instance', str(i), 'sensor_mag']) for _ in range(10))
    xs = [float(v) for v in re.findall(r'\bx: ([-\d.]+)', mag)]
    ys = [float(v) for v in re.findall(r'\by: ([-\d.]+)', mag)]
    decl = run([f'{BIN}/px4-param', '--instance', str(i), 'show', 'EKF2_MAG_DECL'])
    d = re.search(r'EKF2_MAG_DECL \[[^]]*\] : ([-\d.]+)', decl)
    # gz prints "Model: [id]", then the pose as [x y z] and [roll pitch yaw] in rad, ENU
    pose = re.findall(r'\[([-\d.e ]+)\]', run(['gz', 'model', '-m', f'{MODEL}_{i}', '-p']))
    if not (m and xs and ys and len(pose) >= 2):
        print(f'px4_{i}: no data')
        continue
    truth = wrap(90.0 - math.degrees(float(pose[-1].split()[2])))  # NED heading
    px4 = float(m.group(1))
    # body FRD horizontal field -> NED with the true heading (level vehicle assumed)
    h = math.radians(truth)
    bx, by = sum(xs) / len(xs), sum(ys) / len(ys)
    north = bx * math.cos(h) - by * math.sin(h)
    east = bx * math.sin(h) + by * math.cos(h)
    sim_decl = math.degrees(math.atan2(east, north))
    print(f'px4_{i}: truth heading {truth:7.2f}  PX4 {px4:7.2f}  error {wrap(px4 - truth):+6.2f} deg'
          f' | simulated declination {sim_decl:+6.2f}, EKF2_MAG_DECL {d.group(1) if d else "?"}')
