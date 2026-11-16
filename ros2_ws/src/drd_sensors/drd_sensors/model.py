"""Sensor models without ROS: the camera (bearing) error budget and the ground radar, from truth.

Used by the ROS nodes (bearing_sensor, radar_emulator) and by the offline sensor-replay Monte
Carlo (scripts/replay_mc.py). For a given seed and the same truth, frame times and aim points,
both draw the same errors in the same order and so produce the same measurements.

Truth is passed as History-like objects (drd_sensors.truth.History: `at(t)` -> (position,
velocity), `latest_time()`); aim points as (point, stamp) with point a 3-vector in map ENU.
"""

import math
import os

import numpy as np
import yaml

from drd_sensors.errors import GaussMarkov, from_spec

UP = np.array([0.0, 0.0, 1.0])
DEG = math.pi / 180


def load_config(path=None):
    if not path:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('drd_sensors'), 'config', 'sensors.yaml')
    with open(path) as f:
        return yaml.safe_load(f)


class BearingObs:
    """One camera detection: the fields of drd_msgs/Bearing, with origin/direction as arrays."""
    __slots__ = ('t', 'observer', 'origin', 'direction', 'sigma_angle', 'sigma_origin_h', 'sigma_origin_v',
                 'sigma_time', 'size_px', 'ifov', 'u', 'v', 'sigma_angle_v', 'sigma_centroid')
    OPTIONAL = {'sigma_angle_v': 0.0, 'sigma_centroid': 0.0}   # 0: not given (isotropic, no white split)

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw[k] if k in kw or k not in self.OPTIONAL else self.OPTIONAL[k])


class Camera:
    """One drone's camera: its error processes and its pointing state."""

    def __init__(self, idx, cfg, rng, gnss_common):
        self.idx = idx
        e = cfg['errors']
        self.heading = from_spec(rng, e['heading'], 'sigma_deg', DEG)
        self.gimbal = from_spec(rng, e['gimbal'], 'sigma_deg', DEG, 2)
        self.boresight = from_spec(rng, e['boresight'], 'sigma_deg', DEG, 2)
        self.sync = from_spec(rng, e['sync'], 'sigma_ms', 1e-3)
        g = cfg['gnss']
        sg = g['modes'][g['mode']]
        self.gnss_sigma = np.array([sg['horizontal'], sg['horizontal'], sg['vertical']])
        self.gnss_own = GaussMarkov(rng, 1.0, g['tau'], 3)
        self.gnss_common = gnss_common
        self.common = g['common_fraction']
        self.sigma_angle_fixed = math.sqrt(sum((e[k]['sigma_deg'] * DEG) ** 2
                                               for k in ('heading', 'gimbal', 'boresight')))
        # heading rotates the line of sight about the vertical: azimuth only (scaled by cos(elevation))
        self.sigma_heading = e['heading']['sigma_deg'] * DEG
        self.sigma_plane = math.hypot(e['gimbal']['sigma_deg'] * DEG, e['boresight']['sigma_deg'] * DEG)
        self.sigma_time = e['sync']['sigma_ms'] * 1e-3
        self.bore = None
        self.t_bore = None

    def gnss_error(self, t):
        c = self.common
        unit = math.sqrt(c) * self.gnss_common.sample(t) + math.sqrt(1 - c) * self.gnss_own.sample(t)
        return unit * self.gnss_sigma


class CameraSuite:
    """All drones' cameras plus the slave -> master link, sharing one random stream."""

    def __init__(self, cfg, n, seed=None):
        self.cfg = cfg
        c = cfg['camera']
        self.rate = c['rate']
        self.size = c['target_size']
        self.half_px = (c['pixels'][0] / 2, c['pixels'][1] / 2)
        self.modes = c['modes']
        self.zoom_range = c['zoom_range']
        self.px50, self.px_width = c['p_detect']['px50'], c['p_detect']['width']
        # no detection below min_px (the logistic alone gives ~1 % per frame at 1.6 px, i.e. sporadic
        # 'detections' at 1.8 km; frames that small fail together, not independently). 0 = no floor.
        self.px_min = c['p_detect'].get('min_px', 0.0)
        self.kappa = c['centroid_kappa']
        self.size_sigma = c['size_sigma_px']
        # reported angle sigma: 'anisotropic' (azimuth / elevation) or 'isotropic' (recordings before 2026-11-16)
        self.anisotropic = c.get('sigma_model', 'isotropic') == 'anisotropic'
        self.tau = c['pointing_tau']
        self.mount = np.array([0.0, 0.0, c['mount_height']])
        self.link = cfg['link']
        self.untasked_after = c['untasked_after']
        self.seed = cfg['seed'] if seed is None else seed
        self.rng = np.random.default_rng(self.seed)
        gnss_common = GaussMarkov(self.rng, 1.0, cfg['gnss']['tau'], 3)
        self.cams = [Camera(i, cfg, self.rng, gnss_common) for i in range(n)]

    def boresight(self, cam, pos, aim_point, t):
        """Camera pointing: lags towards the aim point."""
        d = np.asarray(aim_point, float) - pos
        want = d / (np.linalg.norm(d) or 1.0)
        if cam.bore is None or cam.t_bore is None:
            cam.bore = want
        else:
            k = 1.0 - math.exp(-max(0.0, t - cam.t_bore) / self.tau)
            b = cam.bore + k * (want - cam.bore)
            cam.bore = b / (np.linalg.norm(b) or 1.0)
        cam.t_bore = t
        return cam.bore

    def observe(self, i, t, drone, target, aim):
        """Detection of drone i's camera at frame time t, or None.

        drone, target: truth histories; aim: (point, stamp) of the drone's latest aim point or None.
        """
        cam = self.cams[i]
        if drone.latest_time() is None or target.latest_time() is None:
            return None
        if aim is None or t - aim[1] > self.untasked_after:
            cam.bore = None   # not tasked; re-acquires from the aim point when tasked again
            return None
        aim_point = np.asarray(aim[0], float)
        pos_t, _ = drone.at(t)
        pos_t = pos_t + self.mount
        f = self.boresight(cam, pos_t, aim_point, t)

        far = np.linalg.norm(aim_point - pos_t) > self.zoom_range
        ifov = self.modes['mid' if far else 'wide']['ifov']

        dt = float(cam.sync.sample(t)[0])   # true exposure time = stamp + dt
        pos_e, _ = drone.at(t + dt)
        tgt, _ = target.at(t + dt)
        d = tgt - (pos_e + self.mount)
        r = float(np.linalg.norm(d))
        u = d / r

        right = np.cross(f, UP)
        right = right / (np.linalg.norm(right) or 1.0)
        up = np.cross(right, f)
        xf, xr, xu = u @ f, u @ right, u @ up
        if xf <= 0:
            return None
        ah, av = math.atan2(xr, xf), math.atan2(xu, xf)
        if abs(ah) > self.half_px[0] * ifov or abs(av) > self.half_px[1] * ifov:
            return None
        size_px = self.size / (r * ifov)
        if size_px < self.px_min:
            return None
        p_det = 1.0 / (1.0 + math.exp(-(size_px - self.px50) / self.px_width))
        if self.rng.random() > p_det:
            return None

        cos_el = math.hypot(u[0], u[1])   # of the true line of sight
        # errors: heading about the vertical, the rest as small deflections in the image plane
        h = float(cam.heading.sample(t)[0])
        ch, sh = math.cos(h), math.sin(h)
        u = np.array([ch * u[0] - sh * u[1], sh * u[0] + ch * u[1], u[2]])
        sigma_c = self.kappa * self.size / r
        dev = cam.gimbal.sample(t) + cam.boresight.sample(t) + self.rng.normal(0.0, sigma_c, 2)
        u = u + dev[0] * right + dev[1] * up
        u = u / np.linalg.norm(u)
        origin = pos_t + cam.gnss_error(t)

        sc = self.kappa * size_px * ifov
        if self.anisotropic:   # horizontal (azimuth) and vertical (elevation) axis of the ray
            sa = math.sqrt((cam.sigma_heading * cos_el) ** 2 + cam.sigma_plane ** 2 + sc ** 2)
            sav = math.sqrt(cam.sigma_plane ** 2 + sc ** 2)
        else:                  # one sigma for both axes (heading counted on both: conservative)
            sa = sav = math.sqrt(cam.sigma_angle_fixed ** 2 + sc ** 2)
        return BearingObs(
            t=t, observer=cam.idx, origin=origin, direction=u, sigma_angle=sa, sigma_angle_v=sav, sigma_centroid=sc,
            sigma_origin_h=float(cam.gnss_sigma[0]), sigma_origin_v=float(cam.gnss_sigma[2]),
            sigma_time=cam.sigma_time, size_px=max(1.0, size_px + self.rng.normal(0.0, self.size_sigma)),
            ifov=ifov, u=ah / ifov, v=av / ifov)

    def link_delay(self):
        """Slave -> master link: None if the message is dropped, else its delay in s."""
        if self.rng.random() < self.link['drop']:
            return None
        return max(0.0, self.link['latency_ms'] + self.link['jitter_ms'] * self.rng.normal()) * 1e-3


ALPHA, BETA = 0.5, 0.2   # radar alpha-beta tracker gains


def polar_cov(r, az, el, sr, saz, sel):
    """ENU covariance of a range/azimuth/elevation measurement."""
    ca, sa, ce, se = math.cos(az), math.sin(az), math.cos(el), math.sin(el)
    # columns: d/dr, d/daz, d/del of (r ce ca, r ce sa, r se)
    J = np.array([[ce * ca, -r * ce * sa, -r * se * ca],
                  [ce * sa, r * ce * ca, -r * se * sa],
                  [se, 0.0, r * ce]])
    return J @ np.diag([sr * sr, saz * saz, sel * sel]) @ J.T


class RadarMeas:
    """One radar report: measured position, alpha-beta velocity, ENU covariance and polar values."""
    __slots__ = ('t', 'track_id', 'p', 'v', 'cov', 'r95', 'range', 'azimuth', 'elevation')

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw[k])


class RadarModel:
    """Ground radar: truth -> noisy range/azimuth/elevation each period, alpha-beta velocity."""

    def __init__(self, cfg, pos, seed=None, log=None):
        from drd_world.stats import containment
        self.containment = containment
        self.pos = np.asarray(pos, float)
        c = self.c = cfg['radar']
        self.sr = c['sigma_range']
        self.saz = math.radians(c['sigma_azimuth_deg'])
        self.sel = math.radians(c['sigma_elevation_deg'])
        self.rng = np.random.default_rng((cfg['seed'] if seed is None else seed) + 1000)
        self.log = log or (lambda s: None)
        self.track = None      # (t, position, velocity)
        self.track_id = 0
        self.misses = 0

    def measure(self, t, target):
        """Report at time t (deliver it at t + latency), or None (no target, out of range, miss)."""
        p, _ = target.at(t)
        if p is None:
            return None
        d = p - self.pos
        r = float(np.linalg.norm(d))
        if not (self.c['min_range'] <= r <= self.c['max_range']) or self.rng.random() > self.c['p_detect']:
            self.misses += 1
            if self.track is not None and self.misses > self.c['coast']:
                self.log(f'track {self.track_id} dropped')
                self.track = None
            return None
        self.misses = 0
        az = math.atan2(d[1], d[0]) + self.rng.normal(0.0, self.saz)
        el = math.atan2(d[2], math.hypot(d[0], d[1])) + self.rng.normal(0.0, self.sel)
        rm = r + self.rng.normal(0.0, self.sr)
        z = self.pos + rm * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])

        # the reported position is the raw measurement; the tracker only supplies the velocity
        if self.track is None:
            self.track_id += 1
            x, v = z, np.zeros(3)
            self.log(f'track {self.track_id} started at {r:.0f} m')
        else:
            t0, x0, v0 = self.track
            dt = t - t0
            xp = x0 + v0 * dt
            x, v = xp + ALPHA * (z - xp), v0 + BETA / dt * (z - xp)
        self.track = (t, x, v)
        cov = polar_cov(rm, az, el, self.sr, self.saz, self.sel)
        return RadarMeas(t=t, track_id=self.track_id, p=z, v=v, cov=cov, r95=self.containment(cov)[2],
                         range=rm, azimuth=az, elevation=el)
