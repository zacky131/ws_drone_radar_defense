"""Fusion core without ROS: EKF track with out-of-sequence replay, snapshot WLS fixes, track start,
divergence guard and the estimate output. See master_fusion.py for the method.

Used by the master_fusion node (which adds the master/standby role logic and the ROS I/O) and by
the offline sensor-replay Monte Carlo (scripts/replay_mc.py). Measurements are passed as
drd_msgs/Bearing or drd_sensors.model.BearingObs (bearings) and RadarMeas-like objects
(t, p, v, cov, r95) for the radar.
"""

import bisect
import math

import numpy as np

from drd_fusion import ekf
from drd_fusion.bias import BiasModel
from drd_fusion.geometry import Ray, triangulate
from drd_world.stats import containment

NAN = float('nan')

DEFAULTS = dict(target_size=0.35, size_prior_sigma=0.25, size_sigma_px=1.0, sigma_accel=6.0, replay_window=2.0,
                lost_timeout=4.0, bearing_fresh=0.5, radar_fresh=5.0, radar_velocity_sigma=5.0,
                track_bias='none', bias_errors=None, bias_gnss=None, n_drones=0, size_range=False)
# track_bias: 'none' (biases as white noise in R, the original track), 'consider' (Schmidt-Kalman: per-drone
# heading/gimbal/boresight/sync biases carried in the covariance, not estimated) or 'estimate' (augmented
# states, estimated); bias_errors: the sensors.yaml `errors` block; bias_gnss: its `gnss` block (tau,
# common_fraction) to carry the GNSS origin errors as states too (None: white, in R); n_drones: observers.
# size_range (needs track_bias != none, 2026-11-17): while one camera alone sees the target and no radar is
# fresh, every detection also updates the range from the target's apparent size, with the unknown size
# (size_prior_sigma, relative) as a constant bias state; without it a single-camera track collapses in range.
LIVE = dict(DEFAULTS, track_bias='consider', size_range=True)   # live nodes (master_fusion): Schmidt bias-aware track (Paper 1, C8)


class Estimate:
    """The content of a drd_msgs/TargetEstimate (arrays instead of geometry messages)."""
    __slots__ = ('t', 'valid', 'position', 'velocity', 'covariance', 'fix_valid', 'fix_stamp', 'fix_position',
                 'fix_covariance', 'r50', 'r90', 'r95', 'r95_bearing', 'r95_bearing_radar', 'r95_radar', 'source',
                 'n_observers', 'updates', 'rejected', 'late')

    def __init__(self, t):
        self.t = t
        self.valid = self.fix_valid = False
        self.position = self.velocity = self.covariance = None
        self.fix_stamp = self.fix_position = self.fix_covariance = None
        self.r50 = self.r90 = self.r95 = self.r95_bearing = self.r95_bearing_radar = self.r95_radar = NAN
        self.source = ''
        self.n_observers = 0
        self.updates = self.rejected = self.late = 0


class FusionCore:
    def __init__(self, params=None, log=None):
        p = dict(DEFAULTS, **(params or {}))
        self.target_size = p['target_size']
        self.size_prior = p['size_prior_sigma']
        self.size_px_sigma = p['size_sigma_px']
        self.sigma_accel = p['sigma_accel']
        self.window = p['replay_window']
        self.lost_timeout = p['lost_timeout']
        self.fresh = p['bearing_fresh']
        self.radar_fresh = p['radar_fresh']
        self.radar_vel_sigma = p['radar_velocity_sigma']
        self.log = log or (lambda s: None)
        self.track_bias = p['track_bias']
        self.size_range = bool(p['size_range']) and self.track_bias != 'none'
        self.bias = BiasModel(p['bias_errors'], p['n_drones'], p['bias_gnss'],
                              self.size_prior if self.size_range else None) if self.track_bias != 'none' else None
        self.consider = 6 if self.track_bias == 'consider' else None
        self.latest = {}       # observer -> latest Ray
        self.radar = None      # latest radar report
        self.reset()
        self.counts = {'updates': 0, 'rejected': 0, 'late': 0}
        self.fix = None        # cached snapshot fixes

    # -- track ---------------------------------------------------------------------------------

    def reset(self):
        st = self.state() if getattr(self, 'base', None) is not None else None
        if st is not None and len(st[1]) > 6:   # the biases outlive the track (kept for the next start)
            self.bias_keep = (st[0], st[1][6:], st[2][6:, 6:])
        self.base = None       # (t, x, P) before the first entry of hist
        self.hist = []         # [t, seq, kind, data, x, P, accepted]: posterior after each one
        self.keys = []         # (t, seq) of hist, for bisect
        self.seq = 0
        self.t_accept = None

    def start(self, t, p, v, Pp, Pv, why):
        if self.bias is None:
            P = np.zeros((6, 6))
            x = np.concatenate([p, v])
        else:   # the biases outlive a track restart: keep their estimate and covariance
            P = np.zeros((6 + self.bias.size, 6 + self.bias.size))
            st = self.state()
            if st is not None:
                tb, xb, Pb = st[0], st[1][6:], st[2][6:, 6:]
            elif getattr(self, 'bias_keep', None) is not None:
                tb, xb, Pb = self.bias_keep
            else:
                tb, (xb, Pb) = t, self.bias.prior()
            if t > tb:   # age them to the start time
                phi, q = self.bias.transition(t - tb)
                xb, Pb = phi * xb, phi[:, None] * Pb * phi[None, :] + np.diag(q)
            P[6:, 6:] = Pb
            x = np.concatenate([p, v, xb])
        P[0:3, 0:3] = Pp
        P[3:6, 3:6] = Pv
        self.reset()
        self.base = (t, x, P)
        self.t_accept = t
        self.log(f'track started from {why} at ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f})')

    def state(self):
        if self.hist:
            e = self.hist[-1]
            return e[0], e[4], e[5]
        return self.base

    def add(self, t, kind, data):
        if self.base is None:
            return
        if t < self.base[0]:
            self.counts['late'] += 1
            return
        key = (t, self.seq)
        self.seq += 1
        i = bisect.bisect(self.keys, key)
        self.keys.insert(i, key)
        self.hist.insert(i, [t, key[1], kind, data, None, None, False])
        self.replay(i)

    def replay(self, i):
        t, x, P = self.base if i == 0 else (self.hist[i - 1][0], self.hist[i - 1][4], self.hist[i - 1][5])
        for e in self.hist[i:]:
            x, P = ekf.predict(x, P, e[0] - t, self.sigma_accel, self.bias)
            if e[2] == 'bearing':
                if self.bias is None:
                    x, P, ok = ekf.update_bearing(x, P, e[3])
                else:
                    x, P, ok = ekf.update_bearing_bias(x, P, e[3], self.bias, self.consider is not None)
            elif e[2] == 'size':
                o, y, var = e[3]
                x, P, ok = ekf.update_size(x, P, o, y, var, self.bias.size_index(), self.consider)
            else:
                x, P, ok = ekf.update_position(x, P, e[3].p, e[3].cov, self.consider)
            t = e[0]
            e[4], e[5], e[6] = x, P, ok
        new = self.hist[i]   # count the inserted measurement once, not on every replay
        if new[2] == 'size':   # rides on its bearing: not counted, does not keep the track alive
            return
        self.counts['updates' if new[6] else 'rejected'] += 1
        if new[6]:
            self.t_accept = max(self.t_accept, new[0])

    def trim(self, now):
        while self.hist and self.hist[0][0] < now - self.window:
            e = self.hist.pop(0)
            self.keys.pop(0)
            self.base = (e[0], e[4], e[5])

    # -- inputs --------------------------------------------------------------------------------

    def on_bearing(self, msg, t):
        ray = Ray(msg, t)
        old = self.latest.get(ray.observer)
        if old is None or ray.t > old.t:
            self.latest[ray.observer] = ray
        if self.base is None:
            fix = self.triangulate_latest(ray.t, None)
            if fix is not None and containment(fix[1])[2] < 100.0:
                self.start(fix[2], fix[0], np.zeros(3), fix[1], 20.0 ** 2 * np.eye(3),
                           f'{len(fix[3])} bearings')
            elif fix is None and msg.size_px > 0 and msg.ifov > 0:
                p, P, r = self.single_ray(ray, msg)
                self.start(ray.t, p, np.zeros(3), P, 20.0 ** 2 * np.eye(3),
                           f'1 bearing of drone{ray.observer}, range {r:.0f} m from target size')
                if self.size_range:
                    self.size_start(ray, msg)
            return
        self.add(ray.t, 'bearing', ray)
        if self.size_range and msg.size_px > 0 and msg.ifov > 0 and self.alone(ray):
            self.add(ray.t, 'size', (ray.o, math.log(self.target_size / (msg.size_px * msg.ifov)),
                                     (self.size_px_sigma / msg.size_px) ** 2))

    def alone(self, ray):
        """True if no other camera has a fresh ray and no radar report is fresh at the ray's time."""
        if self.radar is not None and ray.t - self.radar.t < self.radar_fresh:
            return False
        return not any(o != ray.observer and abs(ray.t - r.t) < self.fresh for o, r in self.latest.items())

    def size_start(self, ray, msg):
        """A single-ray start with the size state: along-ray variance = white pixel part + size state,
        correlated with it (p = o + r exp(b_s) u)."""
        t, x, P = self.base
        i = self.bias.size_index()
        r = self.target_size / (msg.size_px * msg.ifov) * math.exp(x[i])
        u = ray.u
        x = x.copy()
        x[0:3] = ray.o + r * u
        along = np.outer(u, u)
        s_perp2 = (r * msg.sigma_angle) ** 2 + msg.sigma_origin_h ** 2
        pbb = P[i, i]
        P = P.copy()
        P[0:3, 0:3] = (r * self.size_px_sigma / msg.size_px) ** 2 * along + r * r * pbb * along + \
            s_perp2 * (np.eye(3) - along)
        P[0:3, i] = P[i, 0:3] = r * pbb * u
        self.base = (t, x, P)

    def single_ray(self, ray, msg):
        """Position and covariance from one bearing, the range from the apparent size."""
        r = self.target_size / (msg.size_px * msg.ifov)
        rel = math.hypot(self.size_prior, self.size_px_sigma / msg.size_px)
        u = ray.u
        along = np.outer(u, u)
        s_perp2 = (r * msg.sigma_angle) ** 2 + msg.sigma_origin_h ** 2
        return ray.o + r * u, (rel * r) ** 2 * along + s_perp2 * (np.eye(3) - along), r

    def on_radar(self, r):
        self.radar = r
        if self.base is None:
            self.start(r.t, r.p, r.v, r.cov, self.radar_vel_sigma ** 2 * np.eye(3), 'radar')
            return
        self.add(r.t, 'radar', r)

    # -- snapshot fixes ------------------------------------------------------------------------

    def fresh_rays(self, now):
        return [r for r in self.latest.values() if now - r.t < self.fresh]

    def triangulate_latest(self, now, radar, x0=None, v=None, min_rays=2):
        """Snapshot WLS fix at the newest ray's time: (x, cov, t, rays) or None."""
        rays = self.fresh_rays(now)
        if len(rays) < min_rays:
            return None
        t = max(r.t for r in rays)
        if v is not None:
            rays = [r.shifted(v * (t - r.t)) for r in rays]
        prior = None
        if radar is not None:
            age = t - radar.t
            prior = (radar.p + radar.v * age,
                     radar.cov + (self.radar_vel_sigma * abs(age)) ** 2 * np.eye(3))
        fix = triangulate(rays, x0=x0, velocity=v, prior=prior)
        return None if fix is None else (fix[0], fix[1], t, rays)

    def snapshot(self, now):
        st = self.state()
        x0 = v = None
        if st is not None:
            x, _ = ekf.predict(st[1], st[2], now - st[0], self.sigma_accel, self.bias)
            x0, v = x[0:3], x[3:6]
        radar = self.radar if self.radar is not None and now - self.radar.t < self.radar_fresh else None
        fb = self.triangulate_latest(now, None, x0, v)
        fbr = self.triangulate_latest(now, radar, x0, v, min_rays=1) if radar else None
        self.fix = (fb, fbr, radar)
        # divergence guard: a confident bearing fix far from the EKF restarts the track there
        if fb is not None and st is not None:
            r95 = containment(fb[1])[2]
            if r95 < 30.0 and np.linalg.norm(fb[0] - x0) > max(6 * r95, 30.0):
                self.start(fb[2], fb[0], v, fb[1], 20.0 ** 2 * np.eye(3), 'bearing fix (EKF diverged)')

    # -- output --------------------------------------------------------------------------------

    def estimate(self, now):
        """The estimate at time `now` (also drops a lost track and trims the replay buffer)."""
        self.trim(now)
        m = Estimate(now)
        m.updates, m.rejected, m.late = (self.counts[k] for k in ('updates', 'rejected', 'late'))
        st = self.state()
        if st is not None and self.t_accept is not None and now - self.t_accept > self.lost_timeout:
            self.log(f'track lost (no accepted measurement for {self.lost_timeout:.0f} s)')
            self.reset()
            st = None
        if st is None:
            return m
        x, P = ekf.predict(st[1], st[2], now - st[0], self.sigma_accel, self.bias)
        m.valid = True
        m.position, m.velocity, m.covariance = x[0:3], x[3:6], P[0:3, 0:3]

        fb, fbr, radar = self.fix or (None, None, None)
        if radar is not None:
            m.r95_radar = radar.r95
        if fb is not None:
            m.r95_bearing = containment(fb[1])[2]
        if fbr is not None:
            m.r95_bearing_radar = containment(fbr[1])[2]
        best = fbr if fbr is not None and len(fbr[3]) >= 2 else fb if fb is not None else fbr
        if best is not None:
            p_fix, cov, t_fix = best[0], best[1], best[2]
            m.source = 'bearing+radar' if best is fbr else 'bearing'
        elif radar is not None:   # radar alone
            p_fix, cov, t_fix = radar.p, radar.cov, radar.t
            m.source = 'radar'
        else:
            p_fix = None
        m.n_observers = len(best[3]) if best is not None else 0
        if p_fix is not None:
            m.fix_valid = True
            m.fix_stamp, m.fix_position, m.fix_covariance = t_fix, np.asarray(p_fix), np.asarray(cov)
            m.r50, m.r90, m.r95 = containment(cov)
        return m
