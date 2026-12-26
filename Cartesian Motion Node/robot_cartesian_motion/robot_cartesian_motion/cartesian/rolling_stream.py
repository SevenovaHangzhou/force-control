"""Exact cubic extrema and C2 seam validation, ported from the end-control tool."""
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicHermiteSpline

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
    for i, (begin, end) in enumerate(zip(times, times[1:])):
        dt = end - begin
        c3, c2, c1, c0 = curve.c[:, i]
        a0, a1 = 2 * c2, 2 * c2 + 6 * c3 * dt
        seam = np.maximum(np.abs(a0 - knots[i].a), np.abs(a1 - knots[i + 1].a))
        for quantity, values, limits, tolerance, code in (
                ('seam_acceleration', seam, np.zeros(axes_count), 2e-7, 'rolling_seam'),
                ('acceleration', np.maximum(np.abs(a0), np.abs(a1)), acceleration, 2e-7, 'rolling_dynamics'),
                ('jerk', np.abs(6 * c3), jerk, 2e-6, 'rolling_dynamics')):
            axes = np.flatnonzero(values > limits + tolerance)
            if len(axes):
                axis = int(axes[0])
                violation(code, quantity, axis, i, knots, values[axis],
                          limits[axis] + tolerance if quantity == 'seam_acceleration' else limits[axis], joint_names)
        for axis in range(axes_count):
            positions = [c0[axis], q[i + 1, axis]]
            velocities = [c1[axis], v[i + 1, axis]]
            # Position extrema occur at v=0; velocity extrema occur at a=0.
            roots = (np.roots([3 * c3[axis], 2 * c2[axis], c1[axis]])
                     if c3[axis] != 0 or c2[axis] != 0 else ())
            for root in roots:
                if abs(root.imag) < 1e-10 and 0 < root.real < dt:
                    t = root.real
                    positions.append(((c3[axis] * t + c2[axis]) * t + c1[axis]) * t + c0[axis])
            if abs(c3[axis]) > 1e-15:
                t = -c2[axis] / (3 * c3[axis])
                if 0 < t < dt:
                    velocities.append((3 * c3[axis] * t + 2 * c2[axis]) * t + c1[axis])
            for quantity, value, limit, exceeded in (
                    ('position_lower', min(positions), lower[axis], min(positions) < lower[axis] - 1e-10),
                    ('position_upper', max(positions), upper[axis], max(positions) > upper[axis] + 1e-10),
                    ('speed', max(map(abs, velocities)), speed[axis], max(map(abs, velocities)) > speed[axis] + 1e-8)):
                if exceeded:
                    violation('rolling_dynamics', quantity, axis, i, knots, value, limit, joint_names)
    # Local jerk-limited braking and STOP_POSITION_GUARD are owned by RT-Control.
    return curve
