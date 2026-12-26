"""Exact cubic extrema and C2 seam validation, ported from the end-control tool."""
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicHermiteSpline

from .cubic import stationary_points
from .errors import JogError
from .failure import violation


@dataclass
class Knot:
    time_ns: int
    q: np.ndarray
    v: np.ndarray
    a: np.ndarray


def validate_window(knots, lower, upper, speed, acceleration, jerk, *, joint_names=None):
    """Check exact extrema of every controller cubic, including acceleration seams."""
    times = np.array([k.time_ns for k in knots], dtype=float) / 1e9
    if len(knots) < 2 or np.any(np.diff(times) <= 0):
        raise JogError('rolling_interpolation', 'Rolling 时间点无效')
    q, v = np.array([k.q for k in knots]), np.array([k.v for k in knots])
    axes_count = q.shape[1] if q.ndim == 2 else 0
    if axes_count not in (7, 14, 15) or v.shape != q.shape or not np.isfinite([q, v]).all():
        raise JogError('rolling_interpolation', 'Rolling 受控关节轨迹数据无效')
    if joint_names is not None and len(joint_names) != axes_count:
        raise JogError('rolling_interpolation', 'Rolling 关节名称与轨迹轴数不一致')
    lower, upper, speed, acceleration, jerk = [np.broadcast_to(x, (axes_count,))
                                                for x in (lower, upper, speed, acceleration, jerk)]
    a = np.array([k.a for k in knots])
    if a.shape != q.shape or not np.isfinite(a).all():
        raise JogError('rolling_seam', 'Rolling 接缝加速度数据无效')
    curve = CubicHermiteSpline(times, q, v, axis=0)
    dt = np.diff(times)[:, None]
    c3, c2, c1, _ = curve.c
    _, extrema = stationary_points(curve)
    qmin = np.minimum.reduce((q[:-1], q[1:], extrema[0], extrema[1]))
    qmax = np.maximum.reduce((q[:-1], q[1:], extrema[0], extrema[1]))
    a0, a1 = 2*c2, 2*c2 + 6*c3*dt
    seam = np.maximum(np.abs(a0 - a[:-1]), np.abs(a1 - a[1:]))
    # A velocity peak can occur at an endpoint or a zero of acceleration.
    with np.errstate(over='ignore'):
        t = np.divide(-c2, 3*c3, out=np.zeros_like(c2), where=c3 != 0.)
    t = np.where((t > 0.) & (t < dt), t, 0.)
    vmax = np.maximum.reduce((np.abs(v[:-1]), np.abs(v[1:]), np.abs((3*c3*t + 2*c2)*t + c1)))
    if not np.isfinite([a0, a1, seam, vmax]).all():
        raise JogError('rolling_interpolation', '三次插值导数非有限值')
    # Preserve the earliest segment and the original within-segment error
    # ordering. Only enter the scalar diagnostic path on a failed check.
    checks = (
        ('seam_acceleration', seam, np.zeros(axes_count), 2e-7, 'rolling_seam'),
        ('acceleration', np.maximum(np.abs(a0), np.abs(a1)), acceleration, 2e-7, 'rolling_dynamics'),
        ('jerk', np.abs(6*c3), jerk, 2e-6, 'rolling_dynamics'),
        ('position_lower', qmin, lower, 1e-10, 'rolling_dynamics'),
        ('position_upper', qmax, upper, 1e-10, 'rolling_dynamics'),
        ('speed', vmax, speed, 1e-8, 'rolling_dynamics'),
    )
    failed = np.stack([values < limit - tol if name == 'position_lower' else values > limit + tol
                       for name, values, limit, tol, _ in checks], axis=1)
    if failed.any():
        i = int(np.argmax(failed.any(axis=(1, 2))))
        if failed[i, :3].any():
            check, axis = np.argwhere(failed[i, :3])[0]
        else:
            axis, check = np.argwhere(failed[i, 3:].T)[0]
            check += 3
        name, values, limits, tol, code = checks[check]
        limit = tol if name == 'seam_acceleration' else limits[axis]
        violation(code, name, int(axis), i, knots, values[i, axis], limit, joint_names)
    # Local jerk-limited braking and STOP_POSITION_GUARD are owned by RT-Control.
    return curve
