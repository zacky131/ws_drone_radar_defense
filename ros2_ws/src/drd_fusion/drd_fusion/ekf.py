"""Constant-velocity EKF in map ENU, state [p, v] (+ optional per-drone bias states). Pure functions of (x, P), so the master can
rewind to any stored state and replay measurements that arrived out of sequence."""

import math

import numpy as np

GATE_2DOF = 13.8   # chi-square 99.9 %, 2 dof
GATE_3DOF = 16.3   # 3 dof


def predict(x, P, dt, sigma_accel, bias=None):
    """Constant velocity for [p, v]; the bias states (if any, after them) follow `bias` (BiasModel)."""
    if dt <= 0:
        return x, P
    n = len(x)
    F = np.eye(n)
    F[0:3, 3:6] = dt * np.eye(3)
    q = sigma_accel ** 2
    Q = np.zeros((n, n))
    Q[0:3, 0:3] = q * dt ** 4 / 4 * np.eye(3)
    Q[0:3, 3:6] = Q[3:6, 0:3] = q * dt ** 3 / 2 * np.eye(3)
    Q[3:6, 3:6] = q * dt ** 2 * np.eye(3)
    if n > 6:
        phi, qb = bias.transition(dt)
        F[6:, 6:] = np.diag(phi)
        Q[6:, 6:] = np.diag(qb)
    return F @ x, F @ P @ F.T + Q


def _update(x, P, innov, H, R, gate, consider=None):
    S = H @ P @ H.T + R
    Si = np.linalg.inv(S)
    nis = float(innov @ Si @ innov)
    if nis > gate:
        return x, P, False
    K = P @ H.T @ Si
    if consider is not None:
        K[consider:, :] = 0.0
    I_KH = np.eye(len(x)) - K @ H
    return x + K @ innov, I_KH @ P @ I_KH.T + K @ R @ K.T, True


def _bearing_model(p, o):
    """Azimuth/elevation of p seen from o, the Jacobian rows (2x3) and the ranges."""
    d = p - o
    rh = math.hypot(d[0], d[1])
    r = float(np.linalg.norm(d))
    h = np.array([math.atan2(d[1], d[0]), math.atan2(d[2], rh)])
    J = np.array([[-d[1] / rh ** 2, d[0] / rh ** 2, 0.0],
                  [-d[0] * d[2] / (r * r * rh), -d[1] * d[2] / (r * r * rh), rh / (r * r)]])
    return h, J, rh, r


def update_bearing(x, P, ray, iterations=4):
    """Azimuth/elevation update from a ray; returns (x, P, accepted).

    Iterated EKF (Gauss-Newton): bearings are strongly nonlinear when the track is still tens of
    metres off at ~150 m range, and a single linearisation makes the covariance collapse while
    the error remains (the gate then rejects good bearings). Re-linearising fixes that.
    """
    u = ray.u
    z = np.array([math.atan2(u[1], u[0]), math.atan2(u[2], math.hypot(u[0], u[1]))])
    h, J, rh, r = _bearing_model(x[0:3], ray.o)
    if r < 1.0 or rh < 1e-3:
        return x, P, False
    v = x[3:6]
    los = (x[0:3] - ray.o) / r
    vp = float(np.linalg.norm(v - (v @ los) * los))
    sh, sv = ray.miss_sigmas(r, vp)
    R = np.diag([(sh / rh) ** 2, (sv / r) ** 2])

    def residual(h):
        return np.array([math.remainder(z[0] - h[0], 2 * math.pi), z[1] - h[1]])

    H = np.zeros((2, 6))
    H[:, 0:3] = J
    S = H @ P @ H.T + R
    if float(residual(h) @ np.linalg.solve(S, residual(h))) > GATE_2DOF:
        return x, P, False
    xi = x
    for _ in range(iterations):
        K = P @ H.T @ np.linalg.inv(H @ P @ H.T + R)
        xi_new = x + K @ (residual(h) - H @ (x - xi))
        if np.linalg.norm(xi_new[0:3] - xi[0:3]) < 1e-3:
            xi = xi_new
            break
        xi = xi_new
        h, J, rh, r = _bearing_model(xi[0:3], ray.o)
        if r < 1.0 or rh < 1e-3:
            return x, P, False
        H[:, 0:3] = J
    K = P @ H.T @ np.linalg.inv(H @ P @ H.T + R)
    I_KH = np.eye(6) - K @ H
    return xi, I_KH @ P @ I_KH.T + K @ R @ K.T, True


def update_position(x, P, z, R, consider=None):
    """3D position measurement (radar). consider: index of the first bias state not to update (Schmidt)."""
    H = np.zeros((3, len(x)))
    H[0:3, 0:3] = np.eye(3)
    return _update(x, P, z - x[0:3], H, R, GATE_3DOF, consider)


def _bias_rows(ray, x, J, rh, r):
    """d(azimuth, elevation) / d(heading, gimbal right, gimbal up, boresight right, boresight up, sync)
    for the ray's drone. Heading turns the line of sight about the vertical (+azimuth); a deflection
    along the camera's horizontal 'right' axis lowers the azimuth by 1/cos(el); along 'up' it raises
    the elevation; a sync offset dt sees the target where it is dt later (J v dt)."""
    ce = rh / r
    jv = J @ x[3:6]
    return np.array([[1.0, -1.0 / ce, 0.0, -1.0 / ce, 0.0, jv[0]],
                     [0.0, 0.0, 1.0, 0.0, 1.0, jv[1]]])


def update_bearing_bias(x, P, ray, bias, consider, iterations=4):
    """Iterated EKF bearing update with the drone's time-correlated angle biases as states.

    The measurement noise R holds only the per-frame errors (centroid, GNSS); the heading, gimbal,
    boresight and sync errors of the ray's drone enter through their states (indices from `bias`).
    consider=True: Schmidt-Kalman, the bias states are not updated (gain rows zeroed) but their
    covariance and cross-covariance are, so the track no longer treats them as white noise.
    """
    n = len(x)
    u = ray.u
    z = np.array([math.atan2(u[1], u[0]), math.atan2(u[2], math.hypot(u[0], u[1]))])
    k = bias.index(ray.observer)
    cols = slice(k, k + 6)
    g, gc = bias.gnss_index(ray.observer), bias.common_index()
    so = np.array([ray.soh, ray.soh, ray.sov])   # GNSS states are in units of the reported sigma

    def model(xi):
        h, J, rh, r = _bearing_model(xi[0:3], ray.o)
        if r < 1.0 or rh < 1e-3:
            return None
        B = _bias_rows(ray, xi, J, rh, r)
        H = np.zeros((2, n))
        H[:, 0:3] = J
        H[:, cols] = B
        hp = h + B @ xi[cols]
        if g is not None:   # reported origin = true + e: the ray looks from e too far, h shifts by +J e
            Jo = J * so
            H[:, g:g + 3] = math.sqrt(1.0 - bias.common) * Jo
            hp = hp + H[:, g:g + 3] @ xi[g:g + 3]
            if gc is not None:
                H[:, gc:gc + 3] = math.sqrt(bias.common) * Jo
                hp = hp + H[:, gc:gc + 3] @ xi[gc:gc + 3]
        sh, sv = ray.white_sigmas(r, origin=g is None)
        R = np.diag([(sh / rh) ** 2, (sv / r) ** 2])
        return hp, H, R

    def residual(hp):
        return np.array([math.remainder(z[0] - hp[0], 2 * math.pi), z[1] - hp[1]])

    m = model(x)
    if m is None:
        return x, P, False
    hp, H, R = m
    S = H @ P @ H.T + R
    if float(residual(hp) @ np.linalg.solve(S, residual(hp))) > GATE_2DOF:
        return x, P, False
    first = 6 if consider else n
    xi = x
    for _ in range(iterations):
        K = P @ H.T @ np.linalg.inv(H @ P @ H.T + R)
        K[first:, :] = 0.0
        xi_new = x + K @ (residual(hp) - H @ (x - xi))
        done = np.linalg.norm(xi_new[0:3] - xi[0:3]) < 1e-3
        xi = xi_new
        if done:
            break
        m = model(xi)
        if m is None:
            return x, P, False
        hp, H, R = m
    K = P @ H.T @ np.linalg.inv(H @ P @ H.T + R)
    K[first:, :] = 0.0
    I_KH = np.eye(n) - K @ H
    return xi, I_KH @ P @ I_KH.T + K @ R @ K.T, True


def update_size(x, P, o, y, var, idx, consider=None, gate=10.83):
    """Range from the target's apparent size: y = ln(S_assumed / (size_px * ifov)) = ln|p - o| - b_s,
    with b_s = x[idx] = ln(S_true / S_assumed) (constant consider/estimate state) and var the white
    pixel-noise part, (sigma_px / size_px)^2. Gate chi2(1) at p = 0.001."""
    d = x[0:3] - o
    r = float(np.linalg.norm(d))
    if r < 1.0:
        return x, P, False
    H = np.zeros((1, len(x)))
    H[0, 0:3] = d / r ** 2
    H[0, idx] = -1.0
    innov = np.array([y - (math.log(r) - x[idx])])
    return _update(x, P, innov, H, np.array([[var]]), gate, consider)
