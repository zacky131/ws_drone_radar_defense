#!/usr/bin/python3
"""E1: does the sensor-replay Monte Carlo reproduce the full-SITL statistics?

For each cell of batch E1E4 (s1_straight, s4_fpv, s2_straight) and each live run (20 seeds):
  live:   per-run on-station metrics from the recorded live estimates (fix error vs truth at the fix
          time, predicted r95, coverage of r95, NEES of the fix covariance), >= 2 drones in the fix;
  replay: the same recording replayed with 10 fresh seeds (200 runs per cell), same metrics.
The per-run values are independent across runs, so live (20) and replay (200) are compared with
two-sample Kolmogorov-Smirnov and Mann-Whitney tests and the difference of medians.

    source scripts/env.sh && /usr/bin/python3 scripts/e1_validate.py [--cells s1_straight,s4_fpv,s2_straight] [--seeds 101-110]
    final model (E4c live runs, consider track):
      ... e1_validate.py --batch E4c --cells s1_straight,s2_straight,s4_fpv_sector --fusion track_bias=consider \
          --out research/paper1/results/E1_validation_final.json
"""

import argparse
import glob
import json
import multiprocessing as mp
import os
import sys

import numpy as np
from scipy.stats import ks_2samp, mannwhitneyu

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import replay_mc as RM  # noqa: E402
from paper1_replays import windows  # noqa: E402

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(WS, 'research', 'paper1', 'results', 'E1_validation.json')
METRICS = ('err_median', 'r95_median', 'coverage_r95', 'nees_median')


def per_run(fix, cov, r95, truth):
    """Metrics of one run from arrays (n, 3), (n, 9), (n,), (n, 3), already windowed."""
    if len(fix) == 0:
        return None
    e = fix - truth
    err = np.linalg.norm(e, axis=1)
    C = cov.reshape(-1, 3, 3)
    nees = np.einsum('ij,ij->i', e, np.linalg.solve(C, e[..., None])[..., 0])
    return {'err_median': float(np.median(err)), 'r95_median': float(np.median(r95)),
            'coverage_r95': float(np.mean(err <= r95)), 'nees_median': float(np.median(nees)), 'n': int(len(err))}


def live_metrics(rec, t0, t1):
    est = rec.est   # t, host, valid, x..vz, cov(9), fix_valid, fix_t, fx, fy, fz, fcov(9), r50, r90, r95, ..., n_obs
    m = (est[:, 0] >= t0) & (est[:, 0] <= t1) & (est[:, 18] > 0) & (est[:, 38] >= 2)
    m &= np.all(np.isfinite(est[:, 23:32]), axis=1)
    if not m.any():
        return None
    _, idx = np.unique(est[m, 19], return_index=True)   # one sample per fix (the 20 Hz output repeats the 5 Hz fix)
    e = est[m][idx]
    truth = np.array([rec.target.at(t)[0] for t in e[:, 19]])
    return per_run(e[:, 20:23], e[:, 23:32], e[:, 34], truth)


def replay_metrics(args):
    path, seed, t0, t1, fusion = args
    rec = RM.Recording(path)
    rows, _ = RM.replay(rec, seed, fusion=fusion)
    c = {k: i for i, k in enumerate(RM.RUN_COLUMNS)}
    m = (rows[:, c['t']] >= t0) & (rows[:, c['t']] <= t1) & (rows[:, c['fix_valid']] > 0) & (rows[:, c['n_obs']] >= 2)
    fc = [c[f'fcov{i}'] for i in range(9)]
    m &= np.all(np.isfinite(rows[:, fc]), axis=1)
    if not m.any():
        return None
    _, idx = np.unique(rows[m, c['fix_t']], return_index=True)
    r = rows[m][idx]
    return per_run(r[:, [c['fx'], c['fy'], c['fz']]], r[:, fc], r[:, c['r95']], r[:, [c['ftx'], c['fty'], c['ftz']]])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--cells', default='s1_straight,s4_fpv,s2_straight')
    ap.add_argument('--seeds', default='101-110')
    ap.add_argument('--jobs', type=int, default=30)
    ap.add_argument('--batch', default='E1E4')
    ap.add_argument('--fusion', action='append', default=[], help='FusionCore parameter of the live runs, e.g. track_bias=consider')
    ap.add_argument('--out', default=OUT)
    a = ap.parse_args()
    seeds = RM.parse_seeds(a.seeds)
    fusion = dict(f.split('=', 1) for f in a.fusion)
    out = {}
    for cell in a.cells.split(','):
        live, jobs = [], []
        for path in sorted(glob.glob(os.path.join(WS, 'logs', 'batch', a.batch, cell, 'seed_*', 'record'))):
            cue, on, end = windows(path)
            if on is None:
                continue
            m = live_metrics(RM.Recording(path), on, end)
            if m:
                live.append(m)
            jobs += [(path, s, on, end, fusion) for s in seeds]
        with mp.Pool(a.jobs) as pool:
            rep = [m for m in pool.map(replay_metrics, jobs) if m]
        res = {'live_runs': len(live), 'replay_runs': len(rep)}
        print(f'== {cell}: live {len(live)} runs, replay {len(rep)} runs')
        for k in METRICS:
            x, y = np.array([m[k] for m in live]), np.array([m[k] for m in rep])
            ks, mw = ks_2samp(x, y), mannwhitneyu(x, y)
            res[k] = {'live_median': float(np.median(x)), 'replay_median': float(np.median(y)),
                      'live_iqr': [float(np.percentile(x, 25)), float(np.percentile(x, 75))],
                      'replay_iqr': [float(np.percentile(y, 25)), float(np.percentile(y, 75))],
                      'ks_p': float(ks.pvalue), 'mannwhitney_p': float(mw.pvalue)}
            print(f'  {k:13s} live {np.median(x):7.3f} [{np.percentile(x, 25):.3f}, {np.percentile(x, 75):.3f}]  '
                  f'replay {np.median(y):7.3f} [{np.percentile(y, 25):.3f}, {np.percentile(y, 75):.3f}]  '
                  f'KS p {ks.pvalue:.3f}  MW p {mw.pvalue:.3f}')
        out[cell] = res
        json.dump(out, open(a.out, 'w'), indent=1)
    print('wrote', a.out)


if __name__ == '__main__':
    main()
