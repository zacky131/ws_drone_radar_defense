"""Scripted hostile-target trajectories in the site's ENU "map" frame (asset at the origin).

Every trajectory is a pure function of time t (s since its start), so the truth can be
evaluated at any timestamp (e.g. a camera frame's exposure time), not only at the publish rate.

    hover   position, sway (wind wander), yaw
    path    polyline at constant speed; optional launch accel / arrival decel, weave, end hold|loop
    orbit   circle at constant speed (reconnaissance loiter)

Velocity and acceleration come from central differences of position(t). attitude() derives a
plausible quadrotor attitude from them (thrust vector = a + g + drag), for display only.
"""

import bisect
import math

import yaml

G = 9.81
DRAG = 0.007   # 1/m: drag accel = DRAG * v^2, i.e. ~55 deg tilt at 45 m/s, ~4 deg at 10 m/s
DT = 1e-3      # s, finite-difference step


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _norm(a):
    return math.sqrt(sum(x * x for x in a))


class Trajectory:
    duration = math.inf

    def position(self, t):
        raise NotImplementedError

    def state(self, t):
        """(position, velocity, acceleration) at time t."""
        p0, p1, p2 = self.position(t - DT), self.position(t), self.position(t + DT)
        v = tuple((c - a) / (2 * DT) for a, c in zip(p0, p2))
        a = tuple((c - 2 * b + x) / (DT * DT) for x, b, c in zip(p0, p1, p2))
        return p1, v, a

    def preview(self, step=1.0, limit=2000):
        """Sampled path for display (one period for loops; None for a fixed point)."""
        if math.isinf(self.duration):
            return None
        n = min(limit, int(self.duration / step) + 1)
        return [self.position(self.duration * k / n) for k in range(n + 1)]


class Hover(Trajectory):
    def __init__(self, position, sway=0.0, yaw=None):
        self.p = tuple(map(float, position))
        self.sway = float(sway)
        # default: face the asset
        self.yaw = math.atan2(-self.p[1], -self.p[0]) if yaw is None else math.radians(yaw)

    def position(self, t):
        # incommensurate periods: a slow, non-repeating wander
        s = self.sway
        return (self.p[0] + s * math.sin(2 * math.pi * t / 7.3),
                self.p[1] + s * math.sin(2 * math.pi * t / 11.1 + 1.0),
                self.p[2] + 0.4 * s * math.sin(2 * math.pi * t / 5.7 + 2.0))


class Path(Trajectory):
    def __init__(self, waypoints, speed, accel=None, decel=None, weave=None, end='hold'):
        self.wp = [tuple(map(float, w)) for w in waypoints]
        if len(self.wp) < 2:
            raise ValueError('path needs at least 2 waypoints')
        if end not in ('hold', 'loop'):
            raise ValueError(f'path end must be hold or loop, not {end}')
        self.end = end
        self.cum = [0.0]
        for a, b in zip(self.wp, self.wp[1:]):
            self.cum.append(self.cum[-1] + _norm(_sub(b, a)))
        length = self.cum[-1]

        # trapezoidal speed profile over the whole path (no ramp when accel/decel is None)
        inv1 = 1.0 / accel if accel else 0.0
        inv2 = 1.0 / decel if decel else 0.0
        v = float(speed)
        if v * v * (inv1 + inv2) / 2 > length:
            v = math.sqrt(2 * length / (inv1 + inv2))
        self.v, self.inv1, self.inv2 = v, inv1, inv2
        self.t1, self.t3 = v * inv1, v * inv2
        self.s1, self.s3 = v * self.t1 / 2, v * self.t3 / 2
        self.tc = (length - self.s1 - self.s3) / v
        self.duration = self.t1 + self.tc + self.t3

        w = weave or {}
        self.w_amp = float(w.get('amplitude', 0.0))
        self.w_vert = float(w.get('vertical', 0.0))
        self.w_len = float(w.get('period', 10.0)) * v  # wavelength along the path

    def arc(self, t):
        if t <= 0:
            # without a launch ramp the target is already flying: before t = 0 it comes in along
            # the first leg (negative arc length extrapolates it); with a ramp it waits at the start
            return 0.0 if self.inv1 else self.v * t
        if t < self.t1:
            return 0.5 * t * t / self.inv1
        if t < self.t1 + self.tc:
            return self.s1 + self.v * (t - self.t1)
        if t < self.duration:
            r = self.duration - t
            return self.cum[-1] - 0.5 * r * r / self.inv2
        return self.cum[-1]

    def position(self, t):
        if self.end == 'loop' and t > 0:
            t %= self.duration
        s = self.arc(t)
        i = min(max(bisect.bisect_right(self.cum, s) - 1, 0), len(self.wp) - 2)
        a, b = self.wp[i], self.wp[i + 1]
        seg = self.cum[i + 1] - self.cum[i]
        f = (s - self.cum[i]) / seg if seg > 0 else 0.0
        p = [x + f * (y - x) for x, y in zip(a, b)]
        if self.w_amp or self.w_vert:
            d = _sub(b, a)
            h = math.hypot(d[0], d[1]) or 1.0
            # fade in over half a wavelength, out over the last full one: start and end on the path
            fade = max(0.0, min(1.0, 2 * s / self.w_len, (self.cum[-1] - s) / self.w_len))
            ph = 2 * math.pi * s / self.w_len
            lat = fade * self.w_amp * math.sin(ph)
            p[0] += -d[1] / h * lat
            p[1] += d[0] / h * lat
            p[2] += fade * self.w_vert * math.sin(2 * ph)
        return tuple(p)


class Orbit(Trajectory):
    def __init__(self, center, radius, altitude, speed, clockwise=False):
        self.c = tuple(map(float, center))
        self.r, self.z = float(radius), float(altitude)
        self.w = float(speed) / self.r * (-1 if clockwise else 1)
        self.duration = 2 * math.pi / abs(self.w)

    def position(self, t):
        a = self.w * t
        return (self.c[0] + self.r * math.cos(a), self.c[1] + self.r * math.sin(a), self.z)


TYPES = {'hover': Hover, 'path': Path, 'orbit': Orbit}


def load(path):
    """Read trajectories.yaml: {name: {type: ..., **kwargs}}."""
    with open(path) as f:
        return yaml.safe_load(f)


def make(spec):
    kwargs = {k: v for k, v in spec.items() if k not in ('type', 'description')}
    return TYPES[spec['type']](**kwargs)


def attitude(v, a, yaw_hint):
    """Quaternion (w, x, y, z) ENU/FLU of a quadrotor flying with velocity v, acceleration a.

    The body z axis follows the thrust vector a + g + drag; yaw follows the horizontal velocity
    (yaw_hint when nearly stationary). Returns (q, yaw).
    """
    speed = _norm(v)
    thrust = [a[0] + DRAG * speed * v[0], a[1] + DRAG * speed * v[1], a[2] + DRAG * speed * v[2] + G]
    n = _norm(thrust)
    zb = [c / n for c in thrust] if n > 1e-6 else [0.0, 0.0, 1.0]
    # keep the heading while (nearly) stationary, e.g. hover wander
    yaw = math.atan2(v[1], v[0]) if math.hypot(v[0], v[1]) > 2.0 else yaw_hint
    xc = (math.cos(yaw), math.sin(yaw), 0.0)
    yb = [zb[1] * xc[2] - zb[2] * xc[1], zb[2] * xc[0] - zb[0] * xc[2], zb[0] * xc[1] - zb[1] * xc[0]]
    m = _norm(yb)
    yb = [c / m for c in yb]
    xb = [yb[1] * zb[2] - yb[2] * zb[1], yb[2] * zb[0] - yb[0] * zb[2], yb[0] * zb[1] - yb[1] * zb[0]]
    # rotation matrix columns xb, yb, zb -> quaternion
    r00, r01, r02 = xb[0], yb[0], zb[0]
    r10, r11, r12 = xb[1], yb[1], zb[1]
    r20, r21, r22 = xb[2], yb[2], zb[2]
    tr = r00 + r11 + r22
    if tr > 0:
        s = 2 * math.sqrt(tr + 1)
        q = (s / 4, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s)
    elif r00 > r11 and r00 > r22:
        s = 2 * math.sqrt(1 + r00 - r11 - r22)
        q = ((r21 - r12) / s, s / 4, (r01 + r10) / s, (r02 + r20) / s)
    elif r11 > r22:
        s = 2 * math.sqrt(1 + r11 - r00 - r22)
        q = ((r02 - r20) / s, (r01 + r10) / s, s / 4, (r12 + r21) / s)
    else:
        s = 2 * math.sqrt(1 + r22 - r00 - r11)
        q = ((r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, s / 4)
    if q[0] < 0:
        q = tuple(-c for c in q)
    return q, yaw
