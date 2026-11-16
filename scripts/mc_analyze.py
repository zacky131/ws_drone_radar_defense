#!/usr/bin/python3
"""Calibration metrics of a sensor-replay Monte Carlo batch (scripts/replay_mc.py output).

All runs of one recording share the time grid, and the seeds are independent, so at each time
step the N runs are N independent trials:
  coverage_p(k) = fraction of runs whose fix error <= predicted r_p, with a Wilson 95 % interval;
  ANEES(k) = mean over runs of e' C^-1 e (3 dof), with the two-sided 95 % chi-square(3N)/N bounds.
Pooled over a time window, samples within a run are strongly correlated (slow biases), so the
pooled intervals come from a bootstrap over runs, not over samples.

Estimators compared on the same draws: the published fix ('fix'), the bearing-only WLS fix
('bearing'), the baselines on the same rays (drd_fusion.baselines: unweighted LS 'ls', Qian-style
belief-factor fusion 'belief'; points only, scored with the WLS covariance), the radar report
('radar') and the EKF track ('track').

    /usr/bin/python3 scripts/mc_analyze.py <mc dir> [--from 60 --to 180] [--min-obs 2] [--plot]
"""

import argparse
import glob
import json
import os

import numpy as np
from scipy.stats import chi2

R_SCALE = {'r50': 0.5, 'r90': 0.9, 'r95': 0.95}


def load(d):
    files = sorted(glob.glob(os.path.join(d, 'seed_*.npz')), key=lambda f: int(f.split('_')[-1][:-4]))
    if not files:
        raise SystemExit(f'no seed_*.npz in {d}')
    z = np.load(files[0])
    cols = list(z['columns'])
    runs = [np.load(f)['rows'] for f in files]
    n = min(len(r) for r in runs)
    return cols, np.stack([r[:n] for r in runs]), [int(f.split('_')[-1][:-4]) for f in files]


def wilson(k, n, z=1.96):
    if n == 0:
        return float('nan'), float('nan')
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return c - h, c + h


_TABLE = None
GRID = 161


def _radius_table():
    """F_p(a, b) on a grid of eigenvalue ratios a = l2/l1, b = l3/l1 in [0, 1], so that
    r_p = sqrt(l1) F_p(a, b); computed once with drd_world.stats' fixed samples and cached."""
    global _TABLE
    if _TABLE is not None:
        return _TABLE
    from drd_world.stats import _Z
    cache = os.path.join(os.path.dirname(os.path.abspath(__file__)), '.radius_table.npz')
    g = np.linspace(0.0, 1.0, GRID)
    if os.path.exists(cache):
        z = np.load(cache)
        if z['F'].shape == (3, GRID, GRID):
            _TABLE = (g, z['F'])
            return _TABLE
    z2 = _Z * _Z
    F = np.zeros((3, GRID, GRID))
    for i, a in enumerate(g):
        w = np.stack([g, np.full(GRID, a), np.ones(GRID)], axis=1)       # ascending (l3 = b, l2 = a, l1 = 1), as containment()
        norms = np.sqrt(w @ z2.T)
        F[:, i, :] = np.quantile(norms, (0.5, 0.9, 0.95), axis=1)
    np.savez(cache, F=F)
    _TABLE = (g, F)
    return _TABLE


def radii(cov):
    """r50/r90/r95 of N(0, cov) per row (interpolated from _radius_table, ~0.1 % of the direct value)."""
    from scipy.interpolate import RegularGridInterpolator
    g, F = _radius_table()
    cov = np.asarray(cov, float)
    out = np.full((len(cov), 3), np.nan)
    ok = np.all(np.isfinite(cov), axis=1)
    if not ok.any():
        return out
    w = np.clip(np.linalg.eigvalsh(cov[ok].reshape(-1, 3, 3)), 0.0, None)[:, ::-1]   # descending
    l1 = np.maximum(w[:, 0], 1e-300)
    pts = np.stack([w[:, 1] / l1, w[:, 2] / l1], axis=1).clip(0.0, 1.0)
    out[ok] = np.stack([RegularGridInterpolator((g, g), F[j])(pts) for j in range(3)], axis=1) * np.sqrt(l1)[:, None]
    return out


def estimator(cols, A, which):
    """(error vectors, covariances (.., 9), valid mask) of an estimator, shape (runs, steps, ...)."""
    c = {k: i for i, k in enumerate(cols)}
    def g(names):
        return A[:, :, [c[x] for x in names]]
    if which == 'fix':
        est, truth, cov = g(['fx', 'fy', 'fz']), g(['ftx', 'fty', 'ftz']), g([f'fcov{i}' for i in range(9)])
        valid = A[:, :, c['fix_valid']] > 0
    elif which == 'bearing':
        est, truth, cov = g(['bx', 'by', 'bz']), g(['btx', 'bty', 'btz']), g([f'bcov{i}' for i in range(9)])
        valid = np.isfinite(A[:, :, c['b_t']])
    elif which == 'radar':
        est, truth, cov = g(['radx', 'rady', 'radz']), g(['radtx', 'radty', 'radtz']), g([f'radcov{i}' for i in range(9)])
        valid = np.isfinite(A[:, :, c['rad_t']])
    elif which in ('ls', 'belief'):   # point estimators, scored with the WLS (bearing-only) covariance
        pre = 'ls' if which == 'ls' else 'bf'
        est, truth, cov = g([pre + 'x', pre + 'y', pre + 'z']), g(['basetx', 'basety', 'basetz']), g([f'bcov{i}' for i in range(9)])
        valid = np.isfinite(A[:, :, c['base_t']]) & np.isfinite(A[:, :, c['b_t']])
    elif which == 'track':
        est, truth, cov = g(['px', 'py', 'pz']), g(['tx', 'ty', 'tz']), g([f'pcov{i}' for i in range(9)])
        valid = A[:, :, c['valid']] > 0
    else:
        raise ValueError(which)
    e = est - truth
    valid &= np.all(np.isfinite(e), axis=2) & np.all(np.isfinite(cov), axis=2)
    return e, cov, valid


def nees(e, cov):
    """e' C^-1 e per sample (NaN where invalid), batched."""
    out = np.full(e.shape[:-1], np.nan)
    ok = np.all(np.isfinite(e), axis=-1) & np.all(np.isfinite(cov), axis=-1)
    E = e[ok]
    C = cov[ok].reshape(-1, 3, 3)
    try:
        x = np.linalg.solve(C, E[..., None])[..., 0]
    except np.linalg.LinAlgError:   # a singular one: fall back per sample
        x = np.full_like(E, np.nan)
        for j in range(len(E)):
            try:
                x[j] = np.linalg.solve(C[j], E[j])
            except np.linalg.LinAlgError:
                pass
    out[ok] = np.einsum('ij,ij->i', E, x)
    return out


def boot_ratio(num, den, rng, nboot):
    """95 % bootstrap interval over runs of sum(num) / sum(den) (per-run totals)."""
    ok = den > 0
    num, den = num[ok], den[ok]
    if len(num) == 0:
        return float('nan'), float('nan')
    s = rng.integers(0, len(num), (nboot, len(num)))
    r = num[s].sum(axis=1) / den[s].sum(axis=1)
    return float(np.percentile(r, 2.5)), float(np.percentile(r, 97.5))


def analyze(cols, A, which, mask_time, min_obs, nboot=2000, rng=None):
    rng = rng or np.random.default_rng(0)
    c = {k: i for i, k in enumerate(cols)}
    e, cov, valid = estimator(cols, A, which)
    valid &= mask_time[None, :]
    if which == 'fix':
        valid &= A[:, :, c['n_obs']] >= min_obs
    elif which in ('bearing', 'ls', 'belief'):
        valid &= A[:, :, c['b_nobs']] >= min_obs
    err = np.linalg.norm(e, axis=2)
    R, T = valid.shape
    rr = np.full((R, T, 3), np.nan)
    for a in range(R):   # radii only where needed (containment is the slow part)
        idx = np.where(valid[a])[0]
        if len(idx):
            rr[a, idx] = radii(cov[a, idx])
    ne = nees(np.where(valid[..., None], e, np.nan), np.where(valid[..., None], cov, np.nan))
    res = {'estimator': which, 'runs': int(R), 'samples': int(valid.sum()),
           'error_median': float(np.nanmedian(np.where(valid, err, np.nan))),
           'error_p95': float(np.nanpercentile(np.where(valid, err, np.nan), 95)),
           'r95_median': float(np.nanmedian(rr[..., 2]))}
    # pooled coverage and ANEES with a bootstrap over runs (runs are the independent units)
    nv = valid.sum(axis=1).astype(float)
    for j, name in enumerate(('r50', 'r90', 'r95')):
        hits = np.nansum(np.where(valid, err <= rr[..., j], np.nan), axis=1)
        per_run = np.where(nv > 0, hits / np.maximum(nv, 1), np.nan)
        res[f'coverage_{name}'] = {'nominal': R_SCALE[name], 'pooled': float(hits.sum() / max(nv.sum(), 1)),
                                   'ci95': list(boot_ratio(hits, nv, rng, nboot)),
                                   'per_run_min': float(np.nanmin(per_run)), 'per_run_max': float(np.nanmax(per_run))}
    nsum = np.nansum(ne, axis=1)
    ncnt = np.isfinite(ne).sum(axis=1).astype(float)
    res['anees'] = {'pooled': float(nsum.sum() / max(ncnt.sum(), 1)), 'ci95': list(boot_ratio(nsum, ncnt, rng, nboot)),
                    'expected': 3.0}
    nk = valid.sum(axis=0)
    an_k = np.nanmean(ne, axis=0)
    lo = chi2.ppf(0.025, 3 * nk) / np.maximum(nk, 1)
    hi = chi2.ppf(0.975, 3 * nk) / np.maximum(nk, 1)
    steps = nk >= max(5, R // 2)
    res['anees_steps_inside_bounds'] = float(np.mean((an_k[steps] >= lo[steps]) & (an_k[steps] <= hi[steps]))) if steps.any() else None
    cov95_k = np.nanmean(np.where(valid, err <= rr[..., 2], np.nan), axis=0)
    res['coverage_r95_steps_wilson_ok'] = None
    if steps.any():
        oks = []
        for k in np.where(steps)[0]:
            lo_w, hi_w = wilson(round(cov95_k[k] * nk[k]), nk[k])
            oks.append(lo_w <= 0.95 <= hi_w)
        res['coverage_r95_steps_wilson_ok'] = float(np.mean(oks))
    series = {'t': A[0, :, c['t']], 'n': nk, 'anees': an_k, 'anees_lo': lo, 'anees_hi': hi, 'coverage_r95': cov95_k,
              'err_median': np.nanmedian(np.where(valid, err, np.nan), axis=0), 'r95_median': np.nanmedian(rr[..., 2], axis=0)}
    return res, series


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('mc')
    ap.add_argument('--from', dest='t_from', type=float, default=-1e9)
    ap.add_argument('--to', dest='t_to', type=float, default=1e9)
    ap.add_argument('--min-obs', type=int, default=2)
    ap.add_argument('--estimators', default='fix,bearing,ls,belief,radar,track')
    ap.add_argument('--plot', action='store_true')
    a = ap.parse_args()
    cols, A, seeds = load(a.mc)
    t = A[0, :, cols.index('t')]
    mask = (t >= a.t_from) & (t <= a.t_to)
    out, series = {'mc': os.path.abspath(a.mc), 'seeds': len(seeds), 'window': [a.t_from, a.t_to], 'min_obs': a.min_obs}, {}
    for which in a.estimators.split(','):
        res, ser = analyze(cols, A, which, mask, a.min_obs)
        out[which] = res
        series[which] = ser
        cv = res['coverage_r95']
        print(f"{which:8s} samples {res['samples']:7d}  err med {res['error_median']:6.2f} m  r95 med {res['r95_median']:6.2f} m  "
              f"cov95 {cv['pooled']:.3f} [{cv['ci95'][0]:.3f}, {cv['ci95'][1]:.3f}]  ANEES {res['anees']['pooled']:.2f} "
              f"[{res['anees']['ci95'][0]:.2f}, {res['anees']['ci95'][1]:.2f}] (3)")
    json.dump(out, open(os.path.join(a.mc, 'summary.json'), 'w'), indent=1)
    np.savez_compressed(os.path.join(a.mc, 'series.npz'), **{f'{w}_{k}': v for w, s in series.items() for k, v in s.items()})
    if a.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        for w, s in series.items():
            if w == 'radar':
                continue
            ax[0].plot(s['t'], s['coverage_r95'], label=w)
            ax[1].plot(s['t'], s['anees'], label=w)
        ax[0].axhline(0.95, color='k', ls='--', lw=0.8)
        s = series.get('fix') or next(iter(series.values()))
        ax[1].fill_between(s['t'], s['anees_lo'], s['anees_hi'], color='0.85', label='95 % bounds')
        ax[1].axhline(3, color='k', ls='--', lw=0.8)
        ax[0].set_ylabel('coverage of r95')
        ax[1].set_ylabel('ANEES (3 dof)')
        ax[1].set_yscale('log')
        ax[1].set_xlabel('time (s)')
        ax[0].legend()
        fig.tight_layout()
        fig.savefig(os.path.join(a.mc, 'calibration.png'), dpi=120)
    print('wrote', os.path.join(a.mc, 'summary.json'))


if __name__ == '__main__':
    main()
