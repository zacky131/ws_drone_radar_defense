"""Gauss-Markov error processes for the sensor error budget."""

import math

import numpy as np


class GaussMarkov:
    """Zero-mean first-order Gauss-Markov process with stationary 1 sigma `sigma`.

    tau None: a constant drawn once (bias for the whole run); tau 0: white, new every sample.
    """

    def __init__(self, rng, sigma, tau, dim=1):
        self.rng, self.tau, self.dim = rng, tau, dim
        self.sigma = np.broadcast_to(np.asarray(sigma, float), (dim,)).copy()
        self.x = rng.normal(0.0, 1.0, dim) * self.sigma
        self.t = None

    def sample(self, t):
        if self.tau is None:
            return self.x
        if self.tau == 0:
            return self.rng.normal(0.0, 1.0, self.dim) * self.sigma
        if self.t is not None and t > self.t:
            phi = math.exp(-(t - self.t) / self.tau)
            self.x = phi * self.x + math.sqrt(1 - phi * phi) * self.sigma * self.rng.normal(0.0, 1.0, self.dim)
        if self.t is None or t > self.t:
            self.t = t
        return self.x


def from_spec(rng, spec, key, scale, dim=1):
    """GaussMarkov from a sensors.yaml entry such as {sigma_deg: 0.4, tau: 60}."""
    return GaussMarkov(rng, spec[key] * scale, spec.get('tau'), dim)
