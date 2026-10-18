"""Deterministic trigonometry using only +, -, *, / and sqrt (all correctly rounded in IEEE-754).

Python's math module calls the platform libm and V8 uses its own implementation; they can
differ in the last ulp. These routines are reproduced verbatim in docs/engine.js so that both
engines compute bit-identical arc-node coordinates. Accuracy is about 1e-16 absolute.
"""
import math

PI = 3.141592653589793
TWO_PI = 6.283185307179586
HALF_PI = 1.5707963267948966
QUARTER_PI = 0.7853981633974483

__all__ = ["dsin", "dcos", "datan2", "dacos", "PI"]


def _sin_small(x):
    # |x| <= pi/4, Taylor to x^19
    x2 = x * x
    s = x
    term = x
    for n in range(1, 10):
        term = term * (-x2) / ((2 * n) * (2 * n + 1))
        s = s + term
    return s


def _cos_small(x):
    x2 = x * x
    c = 1.0
    term = 1.0
    for n in range(1, 10):
        term = term * (-x2) / ((2 * n - 1) * (2 * n))
        c = c + term
    return c


# pi/2 split for Cody-Waite reduction: HALF_PI_HI has trailing zero bits so k * HALF_PI_HI is exact
HALF_PI_HI = 1.5707963267341256
HALF_PI_LO = 6.077100506506192e-11


def _reduce(x):
    """Return (k, y) with x = k*pi/2 + y, |y| <= pi/4 (k mod 4 used by callers)."""
    k = math.floor(x / HALF_PI + 0.5)
    y = (x - k * HALF_PI_HI) - k * HALF_PI_LO
    return int(k) & 3, y


def dsin(x):
    k, y = _reduce(x)
    if k == 0:
        return _sin_small(y)
    if k == 1:
        return _cos_small(y)
    if k == 2:
        return -_sin_small(y)
    return -_cos_small(y)


def dcos(x):
    k, y = _reduce(x)
    if k == 0:
        return _cos_small(y)
    if k == 1:
        return -_sin_small(y)
    if k == 2:
        return -_cos_small(y)
    return _sin_small(y)


def _atan_small(x):
    # |x| <= ~0.27 after two half-angle reductions; series to x^31
    x2 = x * x
    s = x
    term = x
    for n in range(1, 16):
        term = term * (-x2)
        s = s + term / (2 * n + 1)
    return s


def _atan_pos(x):
    """atan for x >= 0."""
    if x > 1.0:
        return HALF_PI - _atan_pos(1.0 / x)
    # two half-angle reductions: atan(x) = 2 atan(x / (1 + sqrt(1 + x^2)))
    x = x / (1.0 + math.sqrt(1.0 + x * x))
    x = x / (1.0 + math.sqrt(1.0 + x * x))
    return 4.0 * _atan_small(x)


def datan2(y, x):
    if x == 0.0:
        if y > 0.0:
            return HALF_PI
        if y < 0.0:
            return -HALF_PI
        return 0.0
    ay = -y if y < 0.0 else y
    ax = -x if x < 0.0 else x
    a = _atan_pos(ay / ax)
    if x < 0.0:
        a = PI - a
    return -a if y < 0.0 else a


def dacos(x):
    if x >= 1.0:
        return 0.0
    if x <= -1.0:
        return PI
    return datan2(math.sqrt((1.0 - x) * (1.0 + x)), x)
