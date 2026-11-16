"""Frame conversions between PX4 (NED world, FRD body) and ROS (ENU world, FLU body).

Every drone's PX4 local frame has its own origin (where its EKF started). We put all
drones into one shared ENU frame "map" anchored at a fixed geodetic origin, using each
drone's local-frame reference (ref_lat, ref_lon, ref_alt). That works the same in SITL
and on real hardware, where there is no simulator ground truth.
"""

import math

EARTH_RADIUS = 6378137.0  # WGS84 equatorial radius, m

_S = math.sqrt(0.5)
# Rotation taking NED-world vectors to ENU-world vectors: 180 deg about (1, 1, 0)/sqrt(2)
Q_ENU_NED = (0.0, _S, _S, 0.0)
# Rotation taking FLU-body vectors to FRD-body vectors: 180 deg about x
Q_FRD_FLU = (0.0, 1.0, 0.0, 0.0)


def q_mult(a, b):
    """Hamilton product of quaternions (w, x, y, z)."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def q_ned_frd_to_enu_flu(q):
    """PX4 attitude (FRD body -> NED world) to ROS attitude (FLU body -> ENU world)."""
    w, x, y, z = q_mult(q_mult(Q_ENU_NED, q), Q_FRD_FLU)
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    return (w, x, y, z)


def ned_to_enu(x, y, z):
    return (y, x, -z)


def geodetic_to_enu(lat, lon, alt, lat0, lon0, alt0):
    """Flat-earth (local tangent plane) offset of (lat, lon, alt) from the origin, in metres.

    Error is well under a centimetre per kilometre at the 1-2 km scale of this demo.
    """
    east = math.radians(lon - lon0) * EARTH_RADIUS * math.cos(math.radians(lat0))
    north = math.radians(lat - lat0) * EARTH_RADIUS
    return (east, north, alt - alt0)


def enu_to_geodetic(east, north, up, lat0, lon0, alt0):
    """Inverse of geodetic_to_enu."""
    lat = lat0 + math.degrees(north / EARTH_RADIUS)
    lon = lon0 + math.degrees(east / (EARTH_RADIUS * math.cos(math.radians(lat0))))
    return (lat, lon, alt0 + up)


def enu_to_ned(x, y, z):
    return (y, x, -z)


def look_angles(p, o, cov=None):
    """Range (m), bearing (deg from north, clockwise) and elevation (deg) of point p seen from
    point o, both map ENU. With the 3x3 covariance of p, also their 1 sigma (first order:
    sigma_k^2 = J_k cov J_k^T with the Jacobian rows J_k), as (range, bearing, elevation, sigmas).
    """
    e, n, u = (p[k] - o[k] for k in range(3))
    rh = math.hypot(e, n)
    r = math.sqrt(rh * rh + u * u)
    out = (r, math.degrees(math.atan2(e, n)) % 360.0, math.degrees(math.atan2(u, rh)))
    if cov is None or rh < 1e-6:
        return out + (None,)
    rows = ((e / r, n / r, u / r),
            (n / rh ** 2, -e / rh ** 2, 0.0),
            (-e * u / (r * r * rh), -n * u / (r * r * rh), rh / (r * r)))
    var = [sum(j[a] * cov[a][b] * j[b] for a in range(3) for b in range(3)) for j in rows]
    s = [math.sqrt(max(v, 0.0)) for v in var]
    return out + ((s[0], math.degrees(s[1]), math.degrees(s[2])),)
