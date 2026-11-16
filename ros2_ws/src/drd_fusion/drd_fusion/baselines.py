"""Baseline point estimators for the Paper 1 comparison (experiment E7), on the same aligned rays
as the WLS snapshot fix (drd_fusion.geometry.triangulate).

  ls_fix:     unweighted least squares: the point minimising the plain perpendicular distances
              to the rays (the first pass of triangulate, no error budget).
  belief_fix: 3-D adaptation of Qian, Chen, Sun (IEEE TIM 2024): the closest-approach midpoint of
              every pair of rays, fused with the belief factor p = sigma0^2 tau^2 / (a + b S)^2,
              with a = the pair's origin (GNSS) sigma, b = its angle sigma, S = its mean range to
              the midpoint and tau = 1 (all drones the same navigation class). The paper is 2-D
              (azimuth only); here the pairwise point is the 3-D closest approach.

Both give a point only (no covariance). Pairs or solutions behind a camera are rejected, as in
triangulate.
"""

import itertools

import numpy as np

from drd_fusion.geometry import triangulate


def ls_fix(rays):
    """Unweighted least-squares point (None if degenerate or behind a camera)."""
    if len(rays) < 2:
        return None
    fix = triangulate(rays, iterations=0)
    return None if fix is None else fix[0]


def _pair_point(a, b):
    """Closest-approach midpoint of two rays and the ranges along them (None if parallel)."""
    w = a.o - b.o
    uu, uv, vv = a.u @ a.u, a.u @ b.u, b.u @ b.u
    den = uu * vv - uv * uv
    if den < 1e-12:
        return None
    s = (uv * (b.u @ w) - vv * (a.u @ w)) / den
    t = (uu * (b.u @ w) - uv * (a.u @ w)) / den
    return 0.5 * ((a.o + s * a.u) + (b.o + t * b.u)), s, t


def belief_fix(rays):
    """Belief-factor fusion of pairwise intersections (None if no valid pair)."""
    pts, wts = [], []
    for a, b in itertools.combinations(rays, 2):
        r = _pair_point(a, b)
        if r is None or r[1] <= 0.0 or r[2] <= 0.0:
            continue
        p, s, t = r
        S = 0.5 * (s + t)
        sa = 0.5 * (a.sa + b.sa)
        so = 0.5 * (a.soh + b.soh)
        pts.append(p)
        wts.append(1.0 / (so + sa * S) ** 2)
    if not pts:
        return None
    w = np.array(wts)
    return (w[:, None] * np.array(pts)).sum(axis=0) / w.sum()
