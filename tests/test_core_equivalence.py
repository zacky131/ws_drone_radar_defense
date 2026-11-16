#!/usr/bin/python3
"""Regression check for the ROS-free refactor (M1): the legacy nodes (tests/legacy, copies from
before the refactor), the new nodes and the bare cores (drd_sensors.model, drd_fusion.core) are
driven through the same synthetic engagement with a fake clock and the same seed, and must
produce identical bearings, radar reports and estimates.

    source scripts/env.sh && /usr/bin/python3 tests/test_core_equivalence.py
"""

import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.time import Time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'legacy'))
import old_bearing_sensor  # noqa: E402
import old_master_fusion  # noqa: E402
import old_radar_emulator  # noqa: E402
from drd_fusion import master_fusion as new_master_fusion  # noqa: E402
from drd_sensors import bearing_sensor as new_bearing_sensor  # noqa: E402
from drd_sensors import radar_emulator as new_radar_emulator  # noqa: E402
from drd_sensors.model import CameraSuite  # noqa: E402
from drd_sensors.truth import History  # noqa: E402

T_END = 40.0
DT = 0.005
N = 3


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def now(self):
        return Time(seconds=self.t)


def target_pos(t):
    return np.array([600.0 - 15.0 * t, 200.0 - 4.0 * t, 60.0 + 0.2 * t])


def drone_pos(i, t):
    centre = target_pos(20.0)
    a = math.radians(-75 + 75 * i)
    return centre + np.array([150 * math.cos(a), 150 * math.sin(a), 10 + 4 * i + 0.5 * math.sin(0.3 * t)])


def histories():
    drones = [History(maxlen=100000) for _ in range(N)]
    target = History(maxlen=100000)
    for k in range(int(T_END / 0.02) + 2):
        t = k * 0.02
        for i in range(N):
            drones[i].add(t, drone_pos(i, t))
        target.add(t, target_pos(t), np.array([-15.0, -4.0, 0.2]))
    return drones, target


def aim_msg(t):
    m = PointStamped()
    m.header.stamp = Time(seconds=t).to_msg()
    m.point.x, m.point.y, m.point.z = map(float, target_pos(t))
    return m


def bearing_key(m):
    if hasattr(m, 'header'):
        return (Time.from_msg(m.header.stamp).nanoseconds, m.observer, m.origin.x, m.origin.y, m.origin.z,
                m.direction.x, m.direction.y, m.direction.z, m.sigma_angle, m.size_px, m.ifov, m.u, m.v)
    return (Time(seconds=m.t).nanoseconds, m.observer, *m.origin, *m.direction, m.sigma_angle, m.size_px, m.ifov, m.u, m.v)


def run_sensor_node(mod, seed_cfg):
    """Drive a bearing_sensor node (legacy or new) with the fake clock; delivered (time, drone, msg)."""
    node = mod.BearingSensor()
    clock = FakeClock()
    node.get_clock = lambda: clock
    drones, target = histories()
    for i in range(N):
        node.poses.hist[node.names[i]] = drones[i]
    node.target = target
    out = []
    for i in range(N):
        node.pubs[i].publish = (lambda i: lambda m: out.append((clock.t, i, m)))(i)
    period = 1.0 / (node.cfg['camera']['rate'] * N)
    next_frame = period
    k = 0
    while clock.t < T_END:
        k += 1
        clock.t = k * DT
        while next_frame <= clock.t + 1e-12:
            for i in range(N):   # fresh aim points every frame
                m = aim_msg(clock.t)
                if hasattr(node, 'cams') and hasattr(node.cams[i], 'aim'):
                    node.cams[i].aim = m
                else:
                    node.on_aim(i, m)
            node.frame_tick()
            next_frame += period
        node.deliver()
    node.destroy_node()
    return out


def run_sensor_core(cfg):
    """The same with the bare CameraSuite (the replay path)."""
    import heapq
    suite = CameraSuite(cfg, N)
    drones, target = histories()
    period = 1.0 / (suite.rate * N)
    next_frame, nxt, queue, seq, out = period, 0, [], 0, []
    k = 0
    t = 0.0
    while t < T_END:
        k += 1
        t = Time(seconds=k * DT).nanoseconds * 1e-9   # the node's clock resolution
        while next_frame <= k * DT + 1e-12:
            i = nxt
            nxt = (i + 1) % N
            aim_t = Time.from_msg(aim_msg(k * DT).header.stamp).nanoseconds * 1e-9
            obs = suite.observe(i, t, drones[i], target, (target_pos(k * DT), aim_t))
            if obs is not None:
                if i == 0:
                    out.append((k * DT, i, obs))
                else:
                    d = suite.link_delay()
                    if d is not None:
                        heapq.heappush(queue, (t + d, seq, i, obs))
                        seq += 1
            next_frame += period
        while queue and queue[0][0] <= t:
            _, _, i, obs = heapq.heappop(queue)
            out.append((k * DT, i, obs))
    return out


def run_radar_node(mod):
    node = mod.RadarEmulator()
    clock = FakeClock()
    node.get_clock = lambda: clock
    _, target = histories()
    node.target = target
    if hasattr(node, 'model'):
        node.model.log = lambda s: None
    out = []
    node.pub.publish = lambda m: out.append((clock.t, m))
    period = 2.0
    nxt = period
    k = 0
    while clock.t < T_END:
        k += 1
        clock.t = k * DT
        if nxt <= clock.t + 1e-12:
            node.measure()
            nxt += period
        node.deliver()
    node.destroy_node()
    return out


def run_fusion_node(mod, bearings, radars):
    node = mod.MasterFusion()
    clock = FakeClock()
    node.get_clock = lambda: clock
    out = []
    node.pub.publish = lambda m: out.append(m)
    events = sorted([(t, 0, i, m) for (t, i, m) in bearings] + [(t, 1, 0, m) for (t, m) in radars], key=lambda e: (e[0], e[1]))
    j = 0
    k = 0
    next_snap, next_pub = 0.2, 0.05
    while clock.t < T_END:
        k += 1
        clock.t = k * DT
        while j < len(events) and events[j][0] <= clock.t + 1e-12:
            _, kind, _, m = events[j]
            (node.on_bearing if kind == 0 else node.on_radar)(m)
            j += 1
        if next_snap <= clock.t + 1e-12:
            node.snapshot()
            next_snap += 0.2
        if next_pub <= clock.t + 1e-12:
            node.publish()
            next_pub += 0.05
    node.destroy_node()
    return out


def est_key(m):
    return (m.valid, m.position.x, m.position.y, m.position.z, tuple(m.covariance), m.fix_valid,
            m.fix_position.x, m.fix_position.y, m.fix_position.z, tuple(m.fix_covariance), m.r95,
            m.r95_bearing, m.r95_bearing_radar, m.r95_radar, m.source, m.n_observers, m.updates, m.rejected, m.late)


def same(a, b):
    if len(a) != len(b):
        return False
    for x, y in zip(a, b):
        if isinstance(x, (tuple, list)):
            if not same(x, y):
                return False
        elif isinstance(x, float) and isinstance(y, float):
            if not (x == y or (math.isnan(x) and math.isnan(y))):
                return False
        elif x != y:
            return False
    return True


def legacy_config():
    """sensors.yaml with the model the legacy nodes implement: isotropic angle sigma, no P_d floor."""
    import tempfile
    import yaml
    cfg = new_bearing_sensor.load_config(None)
    cfg['camera']['sigma_model'] = 'isotropic'
    cfg['camera']['p_detect'].pop('min_px', None)
    path = os.path.join(tempfile.mkdtemp(prefix='drd_equiv_'), 'sensors_legacy.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(cfg, f)
    return path


def main():
    path = legacy_config()   # the new nodes default to the 2026-11-16 model; compare on the legacy one
    rclpy.init(args=['--ros-args', '-p', f'config:={path}', '-p', 'track_bias:=none'])
    cfg = new_bearing_sensor.load_config(path)
    old_b = run_sensor_node(old_bearing_sensor, cfg)
    new_b = run_sensor_node(new_bearing_sensor, cfg)
    core_b = run_sensor_core(cfg)
    ok_b = (len(old_b) > 100 and len(old_b) == len(new_b) == len(core_b)
            and all(same((ta, ia, *bearing_key(ma)), (tb, ib, *bearing_key(mb))) and same((ta, ia, *bearing_key(ma)), (tc, ic, *bearing_key(mc)))
                    for (ta, ia, ma), (tb, ib, mb), (tc, ic, mc) in zip(old_b, new_b, core_b)))
    print(f'bearings: legacy {len(old_b)}, new node {len(new_b)}, core {len(core_b)} -> {"IDENTICAL" if ok_b else "DIFFERENT"}')

    old_r = run_radar_node(old_radar_emulator)
    new_r = run_radar_node(new_radar_emulator)
    rk = lambda m: (m.track_id, m.position.x, m.position.y, m.position.z, m.velocity.x, m.velocity.y, m.velocity.z, tuple(m.covariance), m.r95)  # noqa: E731
    ok_r = len(old_r) > 5 and len(old_r) == len(new_r) and all(ta == tb and same(rk(a), rk(b)) for (ta, a), (tb, b) in zip(old_r, new_r))
    print(f'radar: legacy {len(old_r)}, new node {len(new_r)} -> {"IDENTICAL" if ok_r else "DIFFERENT"}')

    old_e = run_fusion_node(old_master_fusion, old_b, old_r)
    new_e = run_fusion_node(new_master_fusion, old_b, old_r)
    valid = sum(m.valid for m in old_e)
    ok_e = valid > 100 and len(old_e) == len(new_e) and all(same(est_key(a), est_key(b)) for a, b in zip(old_e, new_e))
    print(f'estimates: legacy {len(old_e)} ({valid} valid), new node {len(new_e)} -> {"IDENTICAL" if ok_e else "DIFFERENT"}')
    rclpy.shutdown()
    sys.exit(0 if (ok_b and ok_r and ok_e) else 1)


if __name__ == '__main__':
    main()
