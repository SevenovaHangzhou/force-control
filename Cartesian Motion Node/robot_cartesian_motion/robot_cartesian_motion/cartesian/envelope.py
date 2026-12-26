"""Read-only 7-DoF acceleration envelope, after the RPZ null-space elimination.

Each direction is tested independently. No solver, controller or sensor offset
from RPZ is loaded. The Jacobian and the limits belong to this node's TCP.
"""
import numpy as np

from .errors import JogError

_I, _K = np.triu_indices(7, k=1)
AXES = ('X', 'Y', 'Z', 'ωX', 'ωY', 'ωZ')


def serial_bias(jac, dq):
    """Compute Jdot(q, dq) dq from ordered columns of a spatial TCP Jacobian."""
    v = jac[:3].T * dq[:, None]
    w = jac[3:].T * dq[:, None]
    prefix = np.cumsum(w, axis=0) - w
    return np.r_[np.cross(2*prefix + w, v).sum(axis=0), np.cross(prefix, w).sum(axis=0)]


def ill_conditioned(singular):
    return singular[-1] < 1e-6 or singular[0] > 1e6 * singular[-1]


def directional_reserves(jac, bias, limits, reference, names, *, metrics=None):
    """Signed intervals around reference, with all other components fixed.

    qdd = b + B[:,axis] * s + z * lambda. Eliminate lambda using the
    pairwise intersections of the seven joint-acceleration intervals.
    """
    if (jac.shape != (6, 7) or limits.shape != (7,) or reference.shape != (6,)
            or bias.shape != (6,) or len(names) != 7 or np.any(limits <= 0)
            or not all(np.isfinite(x).all() for x in (jac, limits, reference, bias))):
        raise JogError('envelope_invalid', '关节限值或运动学输入无效')
    u, singular, vt = np.linalg.svd(jac, full_matrices=True)
    if metrics is not None:
        metrics['sigma_min'] = float(singular[-1])
    if ill_conditioned(singular):
        raise JogError('envelope_singular', f'雅可比奇异或病态，最小奇异值 {singular[-1]:.2e}，无法估计余量')
    basis = (vt[:6].T / singular) @ u.T
    z = vt[-1]
    b = basis @ (reference - bias)
    radius = np.abs(z[_K]) * limits[_I] + np.abs(z[_I]) * limits[_K]
    offset = z[_K] * b[_I] - z[_I] * b[_K]
    if np.any(np.abs(offset) > radius + 1e-10):
        raise JogError('envelope_outside', '当前参考加速度超出关节包络')
    slope = z[_K, None] * basis[_I] - z[_I, None] * basis[_K]
    # Distance in each of the two signs until the first active pair.
    room = radius[:, None] - np.sign(slope) * offset[:, None]
    both = np.stack((2*radius[:, None] - room, room)).clip(min=0.)
    bound = np.divide(both, np.abs(slope), out=np.full_like(both, np.inf),
                      where=np.abs(slope) > 1e-13)
    active = bound.argmin(axis=1)
    extent = bound.min(axis=1)
    if not np.isfinite(extent).all():
        raise JogError('envelope_unbounded', '无法确认有限的双向包络')
    signed = extent * np.array([[-1.], [1.]])
    # Construct witnesses for all twelve extrema, including zero entries of z.
    free = np.abs(z) > 1e-12
    centers = b + signed[:, :, None] * basis.T
    # At a tight joint with an almost zero null-space coefficient, subtracting
    # two O(1/|z|) quotients destroys the endpoint. Subtract first, allowing
    # only floating point roundoff in the witness search. The extents above
    # and the independent joint and task residual tests below are unchanged.
    center = centers[:, :, free] * np.sign(z[free])
    rounding = 32 * np.finfo(float).eps * (np.abs(center) + np.abs(b[free]) + limits[free])
    lo = ((-limits[free] - center - rounding) / np.abs(z[free])).max(axis=2)
    hi = ((limits[free] - center + rounding) / np.abs(z[free])).min(axis=2)
    witness = centers + (.5*(lo+hi))[:, :, None] * z
    requested = reference + signed[:, :, None] * np.eye(6)
    if (not np.isfinite(witness).all() or np.any(np.abs(witness) > limits + 1e-7)
            or not np.allclose(witness @ jac.T + bias, requested, atol=1e-7, rtol=0)):
        raise JogError('envelope_residual', '关节包络端点复核失败')
    result = []
    for i, axis in enumerate(AXES):
        sign = int(extent[1, i] < extent[0, i])
        pair = active[sign, i]
        i1, i2 = _I[pair], _K[pair]
        joints = [names[j] for j, weight in ((i1, z[i2]), (i2, z[i1])) if abs(weight) > 1e-12]
        result.append({'axis': axis, 'lower': float(signed[0, i]), 'upper': float(signed[1, i]),
                       'symmetric': float(extent[sign, i]), 'sign': '+' if sign else '−',
                       'joints': joints})
    return result
