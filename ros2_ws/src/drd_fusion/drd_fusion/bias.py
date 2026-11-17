"""Per-drone time-correlated bearing biases as track states (bias-aware track, Paper 1 C8).

Per drone, six angle/time states in this order: heading (rad, about the vertical), gimbal right/up
(rad), boresight right/up (rad), sync (s); with `gnss` also three GNSS origin states (east, north, up)
in units of the receiver's reported 1 sigma (the bearing's sigma_origin_h/v), and three shared GNSS
states if gnss.common_fraction > 0. Each is a first-order Gauss-Markov process with the 1 sigma and
correlation time of the sensors.yaml error budget (`errors`, `gnss`): tau None = constant for the run,
tau 0 = white. The state vector of the track is [p, v, drone 0 biases, drone 1 biases, ..., shared GNSS,
target size]. With `size_sigma` the last state is ln(true / assumed target size), constant, 1 sigma
`size_sigma` (the unknown size behind the range-from-size measurement, 2026-11-17).
"""

import math

import numpy as np

DEG = math.pi / 180.0
NAMES = ('heading', 'gimbal_r', 'gimbal_u', 'boresight_r', 'boresight_u', 'sync')


class BiasModel:
    def __init__(self, errors, n, gnss=None, size_sigma=None):
        self.n = n
        e = errors
        sig = [e['heading']['sigma_deg'] * DEG] + [e['gimbal']['sigma_deg'] * DEG] * 2 + \
              [e['boresight']['sigma_deg'] * DEG] * 2 + [e['sync']['sigma_ms'] * 1e-3]
        tau = [e['heading'].get('tau')] + [e['gimbal'].get('tau')] * 2 + [e['boresight'].get('tau')] * 2 + \
              [e['sync'].get('tau')]
        self.gnss = gnss is not None
        self.common = float(gnss.get('common_fraction', 0.0)) if self.gnss else 0.0
        if self.gnss:
            sig += [1.0] * 3
            tau += [gnss.get('tau')] * 3
        self.per_drone = len(sig)
        self.target_size = size_sigma is not None
        self.sigma = np.array(sig * n + ([1.0] * 3 if self.common > 0 else []) +
                              ([float(size_sigma)] if self.target_size else []))
        self.tau = tau * n + ([gnss.get('tau')] * 3 if self.common > 0 else []) + \
            ([None] if self.target_size else [])
        self.size = len(self.sigma)

    def size_index(self):
        """Index of the target-size state (None without it)."""
        return 6 + self.size - 1 if self.target_size else None

    def gnss_index(self, drone):
        """Index of the drone's own GNSS states (None without the GNSS model)."""
        return self.index(drone) + len(NAMES) if self.gnss else None

    def common_index(self):
        return 6 + self.per_drone * self.n if self.common > 0 else None

    def index(self, drone):
        """Index of the drone's first bias state in the track state."""
        return 6 + self.per_drone * int(drone)

    def prior(self):
        return np.zeros(self.size), np.diag(self.sigma ** 2)

    def transition(self, dt):
        """(phi, q): per-state decay and process noise variance over dt."""
        phi = np.array([1.0 if t is None else 0.0 if t == 0 else math.exp(-dt / t) for t in self.tau])
        return phi, self.sigma ** 2 * (1.0 - phi ** 2)
