"""TCP derivatives in the planning base. SI units, spatial angular velocity."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .errors import JogError

LINEAR_MPS2 = .1
ANGULAR_DEG_S2 = 50.
PERIOD = .02
QUINTIC_ACCEL = 10 / math.sqrt(3)


def initial_grid(distance_m, angle_deg, speed, rate, linear, angular):
    # max |s'| = 15/8, max |s''| = 10/sqrt(3) on the unit quintic.
    durations = {'线速度': 1.875 * distance_m / speed,
                 '角速度': 1.875 * angle_deg / rate,
                 'TCP 线加速度': math.sqrt(QUINTIC_ACCEL * distance_m / linear),
                 'TCP 角加速度': math.sqrt(QUINTIC_ACCEL * angle_deg / angular),
                 '最短规划时长': 10 * PERIOD}
    reason = max(durations, key=durations.get)
    return math.ceil(durations[reason] / PERIOD), reason


def tcp_acceleration(chain, q, dq, ddq):
    """Vectorized rigid body propagation including centripetal and Coriolis terms."""
    rotation = np.broadcast_to(np.eye(3), (len(q), 3, 3))
    a, w, alpha = np.zeros((3, len(q), 3))
    index = 0

    def transport(r):
        return np.cross(alpha, r) + np.cross(w, np.cross(w, r))

    for joint in chain.path:
        a += transport(rotation @ joint.origin[:3, 3])
        rotation = rotation @ joint.origin[:3, :3]
        if joint.kind == 'fixed':
            continue
        axis = rotation @ joint.axis
        speed = axis * dq[:, index, None]
        accel = axis * ddq[:, index, None]
        if joint.kind == 'prismatic':
            a += transport(axis * q[:, index, None]) + 2 * np.cross(w, speed) + accel
        else:
            alpha += np.cross(w, speed) + accel
            w += speed
            rotation = rotation @ Rotation.from_rotvec(q[:, index, None] * joint.axis).as_matrix()
        index += 1
    a += transport(rotation @ chain.tcp[:3, 3])
    return np.column_stack((a, alpha))


def _chord_error(chain, q, v, a, jerk, step):
    """Bound between-sample acceleration error by max snap * step² / 8.

    On each cubic interval q''''=0. Product rule on the serial rotation
    product bounds its first four derivatives by the polynomials below.
    Include sliding link derivatives as well as fixed URDF/TCP offsets.
    """
    rev = np.array([joint.kind == 'revolute' for joint in chain.joints])
    w, b, j = (x[:, rev].sum(axis=1) for x in (v, a, jerk))
    r2 = w**2 + b
    r3 = w**3 + 3*w*b + j
    r4 = w**4 + 6*w*w*b + 3*b*b + 4*w*j
    length = sum(np.linalg.norm(t.origin[:3, 3]) for t in chain.path) + np.linalg.norm(chain.tcp[:3, 3])
    snap = length * r4
    if not rev.all():
        slide = ~rev
        travel = np.abs(q[:-1, slide]) + PERIOD * v[:, slide]
        snap += (r4 * travel.sum(axis=1) + 4*r3 * v[:, slide].sum(axis=1)
                 + 6*r2 * a[:, slide].sum(axis=1) + 4*w * jerk[:, slide].sum(axis=1))
    # omega is the sum of each rotated revolute axis times its joint speed.
    return np.column_stack((snap, r3*w + 3*r2*b + 3*w*j)) * (step**2 / 8)


def fitted_limits(curve, times, chain, indices, speeds, accelerations, linear, angular):
    """Return a time stretch and conservative peaks for the actual fitted cubic."""
    q, v, a = (curve(times, order)[:, indices] for order in range(3))
    # A quadratic velocity peaks at a knot or an interior zero of acceleration.
    delta = np.diff(a, axis=0)
    fraction = np.divide(-a[:-1], delta, out=np.zeros_like(delta), where=delta != 0).clip(0, 1)
    interior = v[:-1] + PERIOD * fraction * (a[:-1] + .5 * fraction * delta)
    vmax = np.maximum.reduce([np.abs(v[:-1]), np.abs(v[1:]), np.abs(interior)])
    amax = np.maximum(np.abs(a[:-1]), np.abs(a[1:]))
    samples = np.linspace(0, times[-1], 2 * len(times) - 1)
    tcp = tcp_acceleration(chain, *(curve(samples, order)[:, indices] for order in range(3)))
    norms = np.linalg.norm(tcp.reshape(-1, 2, 3), axis=2)
    error = _chord_error(chain, q, vmax, amax, np.abs(delta) / PERIOD, PERIOD / 2)
    peaks = np.maximum.reduce([norms[:-1:2], norms[1::2], norms[2::2]]) + error
    if not np.isfinite(peaks).all() or not np.isfinite(vmax).all() or not np.isfinite(amax).all():
        raise JogError('rolling_dynamics', '拟合轨迹导数无效，未发布运动')
    lin, ang = np.max(peaks, axis=0)
    scales = {'TCP 线加速度': math.sqrt(lin / linear), 'TCP 角加速度': math.sqrt(ang / angular)}
    for name, speed_ratio, accel_ratio in zip(chain.names, vmax.max(axis=0) / speeds[indices],
                                              amax.max(axis=0) / accelerations[indices]):
        scales[name + ' 速度'] = float(speed_ratio)
        scales[name + ' 加速度'] = math.sqrt(accel_ratio)
    reason = max(scales, key=scales.get)
    return scales[reason], reason, {'linear_bound_mps2': float(lin),
                                    'angular_bound_deg_s2': math.degrees(ang)}
