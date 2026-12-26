"""Interior extrema of piecewise cubic joint positions on nonuniform grids."""
import numpy as np

from .errors import JogError


def stationary_points(curve):
    """Absolute times and positions at both candidate roots per segment and axis.

    Solve a*t² + 2*b*t + c = 0 using the larger numerator and the product
    of the roots. The second expression also handles a linear derivative.
    Any unused slot evaluates at the left endpoint, already in the bounds.
    """
    cubic, b, c, origin = curve.c
    if not np.isfinite(curve.c).all():
        raise JogError('rolling_interpolation', '三次插值系数非有限值')
    dt = np.diff(curve.x)[:, None]
    a = 3. * cubic
    scale = np.maximum.reduce((np.abs(a), np.abs(b), np.abs(c)))
    scale[scale == 0.] = 1.
    aa, bb, cc = a / scale, b / scale, c / scale
    discriminant = bb*bb - aa*cc
    numerator = -bb - np.copysign(np.sqrt(np.maximum(discriminant, 0.)), bb)
    # An out-of-range root may overflow, but cannot be an interior extremum.
    with np.errstate(over='ignore'):
        first = np.divide(numerator, aa, out=np.zeros_like(aa), where=aa != 0.)
        second = np.divide(cc, numerator, out=np.zeros_like(aa), where=numerator != 0.)
    t = np.stack((first, second))
    t = np.where((discriminant >= 0.) & (t > 0.) & (t < dt), t, 0.)
    positions = ((cubic*t + b)*t + c)*t + origin
    if not np.isfinite(positions).all():
        raise JogError('rolling_interpolation', '三次插值内部极值非有限值')
    return curve.x[:-1, None] + t, positions
