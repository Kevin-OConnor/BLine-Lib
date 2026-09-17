"""Bit-exact Python equivalents of the ``java.lang.Math`` primitives.

The Python line of ``bline/detail/JavaMath.hpp``, and it exists for the same
reason: the obvious spellings are *not* equivalent, and the differences are
exactly the kind a parity harness catches late and expensively.

- ``min(0.0, -0.0)`` is ``0.0`` in Python and ``-0.0`` in Java. Python's builtins
  return the first argument when neither compares smaller, so which zero comes
  back depends on argument order; Java's depends on the sign bit.
- ``min``/``max`` with a NaN operand return whichever argument ordering happens
  to select in Python. Java propagates the NaN.
- Python has no ``clamp``, and the naive ``min(max(v, lo), hi)`` silently accepts
  ``lo > hi`` where ``Math.clamp`` throws.

This is an implementation detail of the library. Consumers should not import it.
"""

import struct

__all__ = ["is_nan", "compare", "java_max", "java_min", "clamp", "signum"]

#: The bit pattern of -0.0, which is Java's ``negativeZeroDoubleBits``.
#: Comparing against it is how ``Math.min`` and ``Math.max`` tell the zeros apart.
_NEGATIVE_ZERO_BITS = struct.unpack("<q", struct.pack("<d", -0.0))[0]

#: The canonical quiet NaN every NaN collapses onto in ``Double.doubleToLongBits``.
_CANONICAL_NAN_BITS = 0x7FF8000000000000


def is_nan(value: float) -> bool:
    """True for any NaN. The self-comparison, not ``math.isnan``, so this works
    unchanged on anything that behaves like a float."""
    return value != value


def _double_to_long_bits(value: float) -> int:
    """``Double.doubleToLongBits``: the raw bits, with every NaN collapsed onto
    the single canonical quiet NaN, which is what makes ``Double.compare`` a
    total order."""
    if is_nan(value):
        return _CANONICAL_NAN_BITS
    return struct.unpack("<q", struct.pack("<d", value))[0]


def compare(a: float, b: float) -> int:
    """``Double.compare``.

    Unlike ``<``, this orders -0.0 below +0.0 and orders NaN above everything,
    including positive infinity.
    """
    if a < b:
        return -1
    if a > b:
        return 1
    # Either equal, involving a signed zero, or NaN. Fall through to the bits.
    a_bits = _double_to_long_bits(a)
    b_bits = _double_to_long_bits(b)
    if a_bits == b_bits:
        return 0
    return -1 if a_bits < b_bits else 1


def java_max(a: float, b: float) -> float:
    """``Math.max(double, double)``, including NaN propagation and
    ``max(-0.0, +0.0) == +0.0``. Not the builtin ``max``."""
    if is_nan(a):
        return a
    if is_nan(b):
        # Java reaches this through `(a >= b) ? a : b`, which is false against NaN.
        return b
    if a == 0.0 and b == 0.0:
        # +0.0 is the larger. Java only tests `a`, because if `a` is +0.0 its
        # comparison already returns it.
        return b if _double_to_long_bits(a) == _NEGATIVE_ZERO_BITS else a
    return a if a > b else b


def java_min(a: float, b: float) -> float:
    """``Math.min(double, double)``, including NaN propagation and
    ``min(+0.0, -0.0) == -0.0``. Not the builtin ``min``."""
    if is_nan(a):
        return a
    if is_nan(b):
        return b
    if a == 0.0 and b == 0.0:
        # -0.0 is the smaller.
        return b if _double_to_long_bits(b) == _NEGATIVE_ZERO_BITS else a
    return a if a < b else b


def clamp(value: float, minimum: float, maximum: float) -> float:
    """``Math.clamp(double, double, double)``, Java 21+.

    A NaN ``value`` propagates; a NaN bound is an error. The bounds are compared
    with :func:`compare`, so ``clamp(v, 0.0, -0.0)`` is an error while
    ``clamp(v, -0.0, 0.0)`` is not.

    :raises ValueError: if either bound is NaN, or if ``minimum > maximum``.
        This is what the C++ line raises ``std::invalid_argument`` for, and what
        the Java line raises ``IllegalArgumentException`` for.
    """
    # The negated comparison is Java's: it keeps the common path to one branch
    # and routes NaN, which is unordered, into the error checks below.
    if not (minimum < maximum):
        if is_nan(minimum):
            raise ValueError("min is NaN")
        if is_nan(maximum):
            raise ValueError("max is NaN")
        if compare(minimum, maximum) > 0:
            raise ValueError("min > max")
        # minimum and maximum are exactly equal, or minimum is -0.0 and maximum
        # is +0.0. Fine.
    return java_min(maximum, java_max(value, minimum))


def signum(value: float) -> float:
    """``Math.signum``: zero and NaN pass through, everything else becomes its
    sign. Not ``math.copysign``, which would turn zero into 1."""
    if value == 0.0 or is_nan(value):
        return value
    return 1.0 if value > 0.0 else -1.0
