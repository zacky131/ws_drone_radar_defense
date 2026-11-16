#!/usr/bin/python3
"""Sensor-replay Monte Carlo: re-run a recorded flight offline with many sensor seeds.

A recording (sim.launch.py record:=true -> logs/sim/<time>/record) holds the drones' true poses,
the target truth, the aim points and the master over time. The replay feeds them to the same
ROS-free sensor and fusion code the live nodes use (drd_sensors.model, drd_fusion.core), with a
fresh seed per run, on the nodes' timing (5 ms steps on the ROS clock's integer nanoseconds,
camera frames interleaved per drone, slave link queue, radar period + latency, snapshot every
0.2 s, estimate every 0.05 s). The drone paths stay as recorded (open loop): in the live run the
formation reacts to the estimate. Experiment E1 checks what that changes.

    source scripts/env.sh
    /usr/bin/python3 scripts/replay_mc.py logs/sim/<run>/record --seeds 1-200 --out logs/mc/<name>
    /usr/bin/python3 scripts/replay_mc.py <record> --seeds 5 --compare-live      # E1 exact check
    ... --set errors.heading.tau=5 --set gnss.mode=l1                            # variants

Every row has the published fix (bearing+radar when available), the bearing-only fix and the
latest radar report, each with the truth at its own time, so radar on/off is compared on
identical draws.

Each run writes <out>/seed_<k>.npz (estimate time series with the truth); see RUN_COLUMNS.
"""

import argparse
import copy
import heapq
import json
import math
import multiprocessing as mp
import os
import sys
import time

import numpy as np

from drd_fusion import ekf
from drd_fusion.baselines import belief_fix, ls_fix
from drd_fusion.core import FusionCore
from drd_sensors.model import CameraSuite, RadarModel
from drd_sensors.truth import History
from drd_world import site as site_mod

STEP = 0.005           # bearing_sensor link delivery timer, s
SNAP, EST = 0.2, 0.05  # master_fusion timers, s
RADAR_DELIVER = 0.02   # radar_emulator delivery timer, s
RUN_COLUMNS = ('t valid px py pz pvx pvy pvz pcov0 pcov1 pcov2 pcov3 pcov4 pcov5 pcov6 pcov7 pcov8 '
               'fix_valid fix_t fx fy fz fcov0 fcov1 fcov2 fcov3 fcov4 fcov5 fcov6 fcov7 fcov8 '
               'r50 r90 r95 r95_bearing r95_bearing_radar r95_radar n_obs source '
               'tx ty tz tvx tvy tvz ftx fty ftz '
               'b_t bx by bz bcov0 bcov1 bcov2 bcov3 bcov4 bcov5 bcov6 bcov7 bcov8 btx bty btz b_nobs '
               'rad_t radx rady radz radcov0 radcov1 radcov2 radcov3 radcov4 radcov5 radcov6 radcov7 radcov8 radtx radty radtz '
               'base_t lsx lsy lsz bfx bfy bfz basetx basety basetz base_nobs').split()
SOURCES = {'': 0, 'bearing': 1, 'bearing+radar': 2, 'radar': 3}


def ns(t):
    """Time on the ROS clock's integer-nanosecond grid (as the live nodes see it)."""
    return round(t * 1e9) * 1e-9


class Recording:
    def __init__(self, path):
        self.path = path
        z = np.load(os.path.join(path, 'record.npz'))
        self.meta = json.load(open(os.path.join(path, 'meta.json')))
        self.n = self.meta['n']
        self.cfg = self.meta['sensors']
        self.drones = [History(maxlen=10 ** 7) for _ in range(self.n)]
        pose = z['pose']
        for row in pose[np.argsort(pose[:, 0], kind='stable')]:
            self.drones[int(row[1])].add(row[0], row[2:5])
        self.target = History(maxlen=10 ** 7)
        for row in z['target']:
            self.target.add(row[0], row[1:4], row[4:7])
        aim = z['aim']
        self.aims = [aim[aim[:, 1] == i] for i in range(self.n)]   # t_recv, i, stamp, x, y, z
        est = z['estimate']
        self.est = est
        self.live_bearings = z['bearing'] if 'bearing' in z.files else np.zeros((0, 17))
        self.t0 = max(pose[:, 0].min(), z['target'][0, 0]) if len(z['target']) else pose[:, 0].min()
        self.t1 = min(pose[:, 0].max(), z['target'][-1, 0]) if len(z['target']) else pose[:, 0].max()
        # master over time (host of the published estimates)
        self.master_t = est[:, 0] if len(est) else np.array([0.0])
        self.master_h = est[:, 1].astype(int) if len(est) else np.array([0])
        launch = self.meta.get('launch', {})
        self.radar_on = str(launch.get('radar', 'true')) == 'true'
        site = site_mod.load(self.meta.get('site') or None)
        r = site['radar']
        self.radar_pos = np.array([*map(float, r['position']), float(r['mast_height'])])

    def aim_at(self, i, t):
        a = self.aims[i]
        k = np.searchsorted(a[:, 0], t, side='right') - 1
        if k < 0:
            return None
        return a[k, 3:6], a[k, 2]

    def master_at(self, t):
        k = np.searchsorted(self.master_t, t, side='right') - 1
        return int(self.master_h[max(k, 0)])


def set_path(d, key, value):
    keys = key.split('.')
    for k in keys[:-1]:
        d = d[k]
    old = d.get(keys[-1])
    if isinstance(value, str):
        if value in ('null', 'None'):
            value = None
        elif value in ('true', 'false'):
            value = value == 'true'
        else:
            try:
                value = type(old)(value) if isinstance(old, (int, float)) and not isinstance(old, bool) else float(value)
            except ValueError:
                pass
    d[keys[-1]] = value


def replay(rec, seed, overrides=(), fusion=None, keep_bearings=False, drop=None):
    """One replay run; returns (rows array, bearings delivered to the fusion).
    drop: (drone, t) = that drone is lost from time t on (no more detections; E6 dropout)."""
    cfg = copy.deepcopy(rec.cfg)
    for k, v in overrides:
        set_path(cfg, k, v)
    fusion = dict(fusion or {})
    budget = fusion.pop('bias_budget', 'run')   # 'nominal': the filter ignores --set (model mismatch test)
    if fusion.get('track_bias', 'none') != 'none':   # bias-aware track: the error budget it assumes
        fusion.setdefault('bias_errors', rec.cfg['errors'] if budget == 'nominal' else cfg['errors'])
        if fusion.pop('track_gnss', True):   # GNSS origin errors as states (tau, common fraction)
            fusion.setdefault('bias_gnss', rec.cfg['gnss'] if budget == 'nominal' else cfg['gnss'])
        fusion.setdefault('n_drones', rec.n)
    suite = CameraSuite(cfg, rec.n, seed)
    radar = RadarModel(cfg, rec.radar_pos, seed) if rec.radar_on else None
    core = FusionCore(fusion)
    period = 1.0 / (suite.rate * rec.n)
    t0, t1 = rec.t0, rec.t1
    nxt_frame, nxt_snap, nxt_est = t0 + period, t0 + SNAP, t0 + EST
    nxt_radar = t0 + cfg['radar']['period']
    nxt_radar_deliver = t0 + RADAR_DELIVER
    drone_i = 0
    link, radar_q, seq = [], [], 0
    rows, delivered = [], []
    base = (np.nan, np.full(3, np.nan), np.full(3, np.nan), 0)
    k = 0
    while True:
        k += 1
        t = ns(t0 + k * STEP)
        if t > t1:
            break
        master = rec.master_at(t)
        while nxt_frame <= t + 1e-12:   # camera frames, one drone per tick
            i = drone_i
            drone_i = (i + 1) % rec.n
            ft = ns(nxt_frame)
            nxt_frame += period
            if drop is not None and i == drop[0] and ft >= drop[1]:
                continue
            obs = suite.observe(i, ft, rec.drones[i], rec.target, rec.aim_at(i, ft))
            if obs is None:
                continue
            if i == master:
                heapq.heappush(link, (ft, seq, obs))
            else:
                d = suite.link_delay()
                if d is not None:
                    heapq.heappush(link, (ft + d, seq, obs))
            seq += 1
        while link and link[0][0] <= t:   # link delivery (5 ms timer)
            obs = heapq.heappop(link)[2]
            core.on_bearing(obs, obs.t)
            if keep_bearings:
                delivered.append(obs)
        if radar is not None:
            while nxt_radar <= t + 1e-12:
                rt = ns(nxt_radar)
                nxt_radar += cfg['radar']['period']
                z = radar.measure(rt, rec.target)
                if z is not None:
                    heapq.heappush(radar_q, (rt + cfg['radar']['latency'], z.track_id, seq, z))
                    seq += 1
            while nxt_radar_deliver <= t + 1e-12:   # radar delivery (20 ms timer)
                tick = nxt_radar_deliver
                nxt_radar_deliver += RADAR_DELIVER
                while radar_q and radar_q[0][0] <= tick + 1e-12:
                    core.on_radar(heapq.heappop(radar_q)[3])
        if nxt_snap <= t + 1e-12:
            nxt_snap += SNAP
            core.snapshot(t)
            base = baselines(core, t)
        if nxt_est <= t + 1e-12:
            nxt_est += EST
            e = core.estimate(t)
            tp, tv = rec.target.at(t)
            ftp = rec.target.at(e.fix_stamp)[0] if e.fix_valid else np.full(3, np.nan)
            nan3, nan9 = np.full(3, np.nan), np.full(9, np.nan)
            fb = core.fix[0] if core.fix else None        # bearing-only fix (radar not used)
            rz = core.radar
            rows.append(np.concatenate([
                [t, e.valid], e.position if e.valid else nan3, e.velocity if e.valid else nan3,
                e.covariance.ravel() if e.valid else nan9,
                [e.fix_valid, e.fix_stamp if e.fix_valid else np.nan], e.fix_position if e.fix_valid else nan3,
                e.fix_covariance.ravel() if e.fix_valid else nan9,
                [e.r50, e.r90, e.r95, e.r95_bearing, e.r95_bearing_radar, e.r95_radar, e.n_observers,
                 SOURCES.get(e.source, -1)], tp, tv, ftp,
                [fb[2] if fb else np.nan], fb[0] if fb else nan3, fb[1].ravel() if fb else nan9,
                rec.target.at(fb[2])[0] if fb else nan3, [len(fb[3]) if fb else 0],
                [rz.t if rz is not None else np.nan], rz.p if rz is not None else nan3,
                rz.cov.ravel() if rz is not None else nan9, rec.target.at(rz.t)[0] if rz is not None else nan3,
                [base[0]], base[1], base[2], rec.target.at(base[0])[0] if np.isfinite(base[0]) else nan3, [base[3]]]))
    return np.array(rows), delivered


def baselines(core, now):
    """LS and belief-factor points from the same velocity-aligned fresh rays as the WLS fix."""
    nan3 = np.full(3, np.nan)
    rays = core.fresh_rays(now)
    if len(rays) < 2:
        return np.nan, nan3, nan3, len(rays)
    tm = max(r.t for r in rays)
    st = core.state()
    if st is not None:
        bias = getattr(core, 'bias', None)
        x, _ = ekf.predict(st[1], st[2], now - st[0], core.sigma_accel, *(() if bias is None else (bias,)))
        rays = [r.shifted(x[3:6] * (tm - r.t)) for r in rays]
    ls, bf = ls_fix(rays), belief_fix(rays)
    return tm, (nan3 if ls is None else ls), (nan3 if bf is None else bf), len(rays)


def parse_seeds(s):
    out = []
    for part in s.split(','):
        a, _, b = part.partition('-')
        out += list(range(int(a), int(b or a) + 1))
    return out


_REC = None


def _init(path):
    global _REC
    _REC = Recording(path)


def _job(args):
    seed, out, overrides, fusion, drop = args
    t = time.time()
    rows, _ = replay(_REC, seed, overrides, fusion, drop=drop)
    np.savez_compressed(os.path.join(out, f'seed_{seed}.npz'), rows=rows, columns=np.array(RUN_COLUMNS))
    return seed, len(rows), time.time() - t


def bearing_errors(rec, t, obs_id, origin, direction):
    """Angle between each bearing and the true line of sight at its stamp, and its origin error."""
    mount = np.array([0.0, 0.0, rec.cfg['camera']['mount_height']])
    ang, org = np.empty(len(t)), np.empty(len(t))
    for k in range(len(t)):
        p = rec.drones[int(obs_id[k])].at(t[k])[0] + mount
        d = rec.target.at(t[k])[0] - p
        d /= np.linalg.norm(d)
        ang[k] = math.acos(max(-1.0, min(1.0, float(np.dot(direction[k], d)))))
        org[k] = float(np.linalg.norm(origin[k] - p))
    return ang, org


def compare_live(rec, seed):
    """E1 same-seed check. Bit-exact reproduction of a live run is not possible (the live camera
    timer fires on Gazebo /clock ticks, and a frame where the target is in view but missed still
    uses a random draw, after which the two random streams diverge), so this compares per drone the
    number of bearings delivered to the fusion (FOV, detection, link and recorded aims) and the median
    / 95th percentile of their errors against truth. The errors are strongly time-correlated (heading
    tau 60 s, constant boresight), so a two-sample test on the bearings themselves is not valid;
    accuracy statistics are compared across seeds instead (E1 distribution test)."""
    _, mine = replay(rec, seed, keep_bearings=True)
    lb = rec.live_bearings
    la, lo = bearing_errors(rec, lb[:, 1], lb[:, 2], lb[:, 3:6], lb[:, 6:9])
    mt = np.array([b.t for b in mine])
    mi = np.array([b.observer for b in mine])
    ma, mo = bearing_errors(rec, mt, mi, np.array([b.origin for b in mine]), np.array([b.direction for b in mine]))
    out = {'seed': seed, 'drones': []}
    print(f'seed {seed}: live {len(lb)} bearings, replay {len(mine)}')
    print(f'{"drone":>5} {"live n":>7} {"replay n":>8} {"n diff %":>8} {"ang med live/replay (mrad)":>27} {"ang p95 live/replay":>20}')
    for i in range(rec.n):
        a, b = la[lb[:, 2] == i], ma[mi == i]
        q = lambda x, p: float(np.percentile(x, p) * 1e3) if len(x) else float('nan')  # noqa: E731
        dn = 100.0 * (len(b) - len(a)) / max(len(a), 1)
        print(f'{i:5d} {len(a):7d} {len(b):8d} {dn:8.2f} {q(a, 50):13.3f} / {q(b, 50):<11.3f} {q(a, 95):9.3f} / {q(b, 95):<8.3f}')
        out['drones'].append({'drone': i, 'live_n': int(len(a)), 'replay_n': int(len(b)), 'n_diff_pct': dn,
                              'angle_median_mrad': [q(a, 50), q(b, 50)], 'angle_p95_mrad': [q(a, 95), q(b, 95)],
                              'origin_median_mm': [float(np.median(lo[lb[:, 2] == i]) * 1e3) if len(a) else None,
                                                   float(np.median(mo[mi == i]) * 1e3) if len(b) else None]})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('record')
    ap.add_argument('--seeds', default='1-20')
    ap.add_argument('--out', default='')
    ap.add_argument('--jobs', type=int, default=max(1, os.cpu_count() - 2))
    ap.add_argument('--set', action='append', default=[], help='sensors.yaml override, e.g. errors.heading.tau=5')
    ap.add_argument('--fusion', action='append', default=[], help='FusionCore parameter, e.g. sigma_accel=4, track_bias=consider')
    ap.add_argument('--compare-live', action='store_true')
    ap.add_argument('--drop', help='drone@time: that drone is lost from that sim time on (E6)')
    a = ap.parse_args()
    overrides = [tuple(s.split('=', 1)) for s in a.set]
    fusion = {}
    for f in a.fusion:
        k, v = f.split('=', 1)
        try:
            fusion[k] = v.lower() == 'true' if v.lower() in ('true', 'false') else float(v)
        except ValueError:   # e.g. track_bias=consider
            fusion[k] = v
    if a.compare_live:
        rec = Recording(a.record)
        res = compare_live(rec, parse_seeds(a.seeds)[0])
        json.dump(res, open(os.path.join(a.record, f'compare_live_seed{res["seed"]}.json'), 'w'), indent=1)
        return
    out = a.out or os.path.join(a.record, 'mc')
    os.makedirs(out, exist_ok=True)
    json.dump({'record': os.path.abspath(a.record), 'seeds': a.seeds, 'set': a.set, 'fusion': a.fusion, 'drop': a.drop,
               'columns': RUN_COLUMNS}, open(os.path.join(out, 'config.json'), 'w'), indent=1)
    seeds = parse_seeds(a.seeds)
    drop = None
    if a.drop:
        d, _, tt = a.drop.partition('@')
        drop = (int(d), float(tt))
    t = time.time()
    with mp.Pool(a.jobs, initializer=_init, initargs=(a.record,)) as pool:
        for i, (seed, n, dt) in enumerate(pool.imap_unordered(_job, [(s, out, overrides, fusion, drop) for s in seeds])):
            if (i + 1) % max(1, len(seeds) // 10) == 0 or i + 1 == len(seeds):
                print(f'{i + 1}/{len(seeds)} runs ({dt:.1f} s per run, {time.time() - t:.0f} s total)', flush=True)
    print(f'wrote {len(seeds)} runs to {out}')


if __name__ == '__main__':
    sys.exit(main())
