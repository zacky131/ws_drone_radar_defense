"""Containment-sphere metrics of a 3D Gaussian error (the deck's r50/r90/r95 and P_in(R)).

The error e ~ N(0, cov); r_p is the radius of the sphere around the true position that contains
the estimate with probability p. For an isotropic Gaussian r50 = 1.54 sigma, r90 = 2.50 sigma,
r95 = 2.80 sigma. For anisotropic covariances there is no closed form, so the norms are taken
over a fixed set of standard-normal samples (deterministic, about 0.5 % accurate).
"""

import numpy as np

_Z = np.random.default_rng(12345).standard_normal((20000, 3))


def _norms(cov):
    w = np.clip(np.linalg.eigvalsh(np.asarray(cov, float).reshape(3, 3)), 0.0, None)
    return np.sqrt((_Z * _Z) @ w)


def containment(cov, ps=(0.5, 0.9, 0.95)):
    """Radii r_p for each probability p."""
    return tuple(float(r) for r in np.quantile(_norms(cov), ps))


def p_in(cov, radius):
    """Probability that the error is within `radius`."""
    return float(np.mean(_norms(cov) <= radius))
