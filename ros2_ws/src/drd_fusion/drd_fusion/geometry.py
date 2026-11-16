"""Bearing geometry: miss-distance budget of a ray and weighted least-squares triangulation.

A bearing is a ray (origin o, unit direction u). Its error at range r is a miss distance
perpendicular to the ray, split into a horizontal and a vertical component:

    horizontal: sqrt((sigma_angle r)^2   + sigma_origin_h^2 + (sigma_time v_perp)^2)
    vertical:   sqrt((sigma_angle_v r)^2 + sigma_origin_v^2 + (sigma_time v_perp)^2)

(sigma_angle_v = sigma_angle when the bearing gives only one angle sigma.)

(slide 10's per-drone budget). Triangulation minimises the weighted perpendicular distances to
all rays, optionally with a 3D prior (the radar measurement); its covariance is the inverse of
the summed information.
"""

import math

import numpy as np

UP = np.array([0.0, 0.0, 1.0])


class Ray:
    __slots__ = ('t', 'observer', 'o', 'u', 'sa', 'sav', 'sc', 'soh', 'sov', 'st')

    def __init__(self, msg, t):
        """msg: a drd_msgs/Bearing or a drd_sensors.model.BearingObs (array origin/direction)."""
        self.t = t
        self.observer = msg.observer
        o, d = msg.origin, msg.direction
        self.o = np.array(o, float) if isinstance(o, np.ndarray) else np.array([o.x, o.y, o.z])
        self.u = np.array(d, float) if isinstance(d, np.ndarray) else np.array([d.x, d.y, d.z])
        self.sa, self.soh, self.sov, self.st = (msg.sigma_angle, msg.sigma_origin_h,
                                                msg.sigma_origin_v, msg.sigma_time)
        sav = getattr(msg, 'sigma_angle_v', 0.0)
        self.sav = sav if sav > 0.0 else self.sa
        self.sc = getattr(msg, 'sigma_centroid', 0.0)   # white (per-frame) part of the angle error

    def shifted(self, dp):
        """The same ray with its origin moved by dp (aligns it to another time)."""
        r = Ray.__new__(Ray)
        for k in Ray.__slots__:
            setattr(r, k, getattr(self, k))
        r.o = self.o + dp
        return r

    def axes(self):
        """Unit vectors perpendicular to the ray: horizontal, then 'vertical'."""
        eh = np.cross(self.u, UP)
        n = np.linalg.norm(eh)
        eh = eh / n if n > 1e-6 else np.array([1.0, 0.0, 0.0])
        return eh, np.cross(eh, self.u)

    def miss_sigmas(self, r, v_perp=0.0):
        sync = (self.st * v_perp) ** 2
        return (math.sqrt((self.sa * r) ** 2 + sync + self.soh ** 2),
                math.sqrt((self.sav * r) ** 2 + sync + self.sov ** 2))

    def white_sigmas(self, r, origin=True):
        """Miss sigmas of the per-frame errors only (centroid; GNSS too unless origin=False), for a
        track that carries the heading, gimbal, boresight and sync (and GNSS) biases as states."""
        c = (self.sc * r) ** 2
        if not origin:
            return self.sc * r, self.sc * r
        return math.sqrt(c + self.soh ** 2), math.sqrt(c + self.sov ** 2)


def triangulate(rays, x0=None, velocity=None, prior=None, iterations=3):
    """WLS point closest to the rays (and the prior (p, cov) if given).

    Returns (x, cov) or None when the geometry does not fix a point (e.g. one ray, parallel rays).
    x0: starting point for the ranges (else an unweighted solution); velocity: target velocity
    for the time-sync term.
    """
    if not rays:
        return None
    x = None if x0 is None else np.asarray(x0, float)
    for _ in range(iterations + (x is None)):
        A = np.zeros((3, 3))
        b = np.zeros(3)
        for ray in rays:
            eh, ev = ray.axes()
            if x is None:   # first pass: plain perpendicular distances
                info = np.outer(eh, eh) + np.outer(ev, ev)
            else:
                r = max(float((x - ray.o) @ ray.u), 1.0)
                vp = 0.0
                if velocity is not None:
                    vp = float(np.linalg.norm(velocity - (velocity @ ray.u) * ray.u))
                sh, sv = ray.miss_sigmas(r, vp)
                info = np.outer(eh, eh) / sh ** 2 + np.outer(ev, ev) / sv ** 2
            A += info
            b += info @ ray.o
        if prior is not None:
            pinfo = np.linalg.inv(prior[1])
            if x is None:
                pinfo = pinfo / np.trace(pinfo) * 3   # same scale as the unweighted rays
            A += pinfo
            b += pinfo @ prior[0]
        if np.linalg.cond(A) > 1e8:
            return None
        x = np.linalg.solve(A, b)
    # cheirality: the rays are treated as infinite lines, so nearly parallel ones can "meet" behind
    # the cameras; there the ranges are clamped to 1 m and the covariance looks confident although
    # the point is hundreds of metres off (seen with 2 rays 0.5 deg apart at 500 m). No fix then.
    if any(float((x - ray.o) @ ray.u) <= 0.0 for ray in rays):
        return None
    return x, np.linalg.inv(A)
