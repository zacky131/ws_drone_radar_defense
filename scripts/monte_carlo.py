#!/usr/bin/python3
"""Monte Carlo of the snapshot fix: the error budget of sensors.yaml applied to static geometries,
triangulated with the same code as the master (drd_fusion.geometry.triangulate), and scored with
the same containment radius (drd_world.stats.containment).

Each trial draws every error independently (heading, gimbal, boresight, centroid, GNSS; no time
correlation, no sync error: the target is static), so the result is the per-fix statistic the
r95 of a single fix refers to. Observers stand 150 m (horizontal) from the target, 10 m above it.

    /usr/bin/python3 scripts/monte_carlo.py                 # 3000 trials per case
    /usr/bin/python3 scripts/monte_carlo.py --trials 10000 --tex docs/system_model/montecarlo.tex
"""

import argparse
import math
import os
import sys
import types

import numpy as np

SRC = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'ros2_ws', 'src')
sys.path[:0] = [os.path.join(SRC, 'drd_fusion'), os.path.join(SRC, 'drd_world')]
from drd_fusion.geometry import Ray, triangulate   # noqa: E402
from drd_world.stats import containment            # noqa: E402

DEG = math.pi / 180
TARGET = np.array([0.0, 0.0, 50.0])
SIZE, KAPPA = 0.35, 0.07
HEADING, GIMBAL, BORESIGHT = 0.4 * DEG, 0.2 * DEG, 0.15 * DEG
GNSS = {'RTK': (0.02, 0.03), 'L1/L5': (0.6, 1.2), 'L1': (1.5, 3.0)}


def bearing(o, u, sa, soh, sov, obs):
    m = types.SimpleNamespace(observer=obs, sigma_angle=sa, sigma_origin_h=soh, sigma_origin_v=sov,
                              sigma_time=0.0)
    m.origin = types.SimpleNamespace(x=o[0], y=o[1], z=o[2])
    m.direction = types.SimpleNamespace(x=u[0], y=u[1], z=u[2])
    return m


def radar_cov(r):
    """Radar covariance at range r, looking along +x (range, azimuth, elevation errors)."""
    return np.diag([3.0 ** 2, (r * 0.8 * DEG) ** 2, (r * 1.5 * DEG) ** 2])


def run(rng, azimuths, trials, gnss='RTK', radar=None, standoff=150.0, above=10.0):
    """Empirical r95 of the fix error and the mean predicted r95 (from the fix covariance)."""
    sh, sv = GNSS[gnss]
    errs, preds = [], []
    for _ in range(trials):
        rays = []
        for k, az in enumerate(azimuths):
            o = TARGET + np.array([standoff * math.cos(az * DEG), standoff * math.sin(az * DEG), above])
            d = TARGET - o
            r = np.linalg.norm(d)
            u = d / r
            h = rng.normal(0.0, HEADING)
            u = np.array([math.cos(h) * u[0] - math.sin(h) * u[1], math.sin(h) * u[0] + math.cos(h) * u[1], u[2]])
            right = np.cross(u, [0.0, 0.0, 1.0])
            right /= np.linalg.norm(right)
            up = np.cross(right, u)
            sc = KAPPA * SIZE / r
            dev = rng.normal(0, GIMBAL, 2) + rng.normal(0, BORESIGHT, 2) + rng.normal(0, sc, 2)
            u = u + dev[0] * right + dev[1] * up
            u /= np.linalg.norm(u)
            og = o + rng.normal(0.0, 1.0, 3) * np.array([sh, sh, sv])
            sa = math.sqrt(HEADING ** 2 + GIMBAL ** 2 + BORESIGHT ** 2 + sc ** 2)
            rays.append(Ray(bearing(og, u, sa, sh, sv, k), 0.0))
        prior = None
        if radar is not None:
            prior = (TARGET + rng.multivariate_normal(np.zeros(3), radar), radar)
        x, cov = triangulate(rays, prior=prior)
        errs.append(np.linalg.norm(x - TARGET))
        preds.append(containment(cov)[2])
    return float(np.quantile(errs, 0.95)), float(np.mean(preds))


CASES = [  # label, observer azimuths (deg), gnss, radar range (m) or None
    ('3 drones, 75$^\\circ$ apart', [-75, 0, 75], 'RTK', None),
    ('3 drones, 60$^\\circ$ apart', [-60, 0, 60], 'RTK', None),
    ('3 drones, 120$^\\circ$ apart', [0, 120, 240], 'RTK', None),
    ('2 drones, 90$^\\circ$ apart', [0, 90], 'RTK', None),
    ('3 drones, 5$^\\circ$ apart (co-located)', [-5, 0, 5], 'RTK', None),
    ('3 drones, 75$^\\circ$ apart + radar at 1 km', [-75, 0, 75], 'RTK', 1000.0),
    ('3 drones, 5$^\\circ$ apart + radar at 1 km', [-5, 0, 5], 'RTK', 1000.0),
    ('3 drones, 75$^\\circ$ apart, L1/L5', [-75, 0, 75], 'L1/L5', None),
    ('3 drones, 75$^\\circ$ apart, L1', [-75, 0, 75], 'L1', None),
]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--trials', type=int, default=3000)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--tex', help='also write the results as a LaTeX table to this file')
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    rows = [('Radar alone, target at 1 km', None, containment(radar_cov(1000.0))[2])]
    print(f'{"case":48s} {"empirical r95":>14s} {"predicted r95":>14s}')
    print(f'{rows[0][0]:48s} {"":>14s} {rows[0][2]:12.2f} m')
    for label, az, gnss, radar in CASES:
        emp, pred = run(rng, az, a.trials, gnss, radar_cov(radar) if radar else None)
        rows.append((label, emp, pred))
        print(f'{label.replace("$^\\circ$", " deg"):48s} {emp:12.2f} m {pred:12.2f} m')
    if a.tex:
        with open(a.tex, 'w') as f:
            f.write(f'% generated by scripts/monte_carlo.py --trials {a.trials} --seed {a.seed}\n')
            f.write('\\begin{tabular}{@{}l r r@{}}\n\\toprule\n')
            f.write('Geometry (RTK unless noted) & Empirical $r_{95}$ (m) & Predicted $r_{95}$ (m) \\\\\n\\midrule\n')
            for label, emp, pred in rows:
                f.write(f'{label} & {"---" if emp is None else f"{emp:.2f}"} & {pred:.2f} \\\\\n')
            f.write('\\bottomrule\n\\end{tabular}\n')
        print(f'wrote {a.tex}')


if __name__ == '__main__':
    main()
