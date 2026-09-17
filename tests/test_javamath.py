"""The java.lang.Math primitives the port depends on.

Small, but the most error-prone code in the package: every case here is one
where the obvious Python spelling gives a different answer from Java, and the
golden traces do not reach all of them.
"""

import math

import pytest

from bline._javamath import clamp, compare, is_nan, java_max, java_min, signum


def _is_negative_zero(value: float) -> bool:
    return value == 0.0 and math.copysign(1.0, value) < 0


def test_is_nan():
    assert is_nan(math.nan)
    assert not is_nan(0.0)
    assert not is_nan(math.inf)


def test_compare_orders_negative_zero_below_positive_zero():
    assert compare(-0.0, 0.0) == -1
    assert compare(0.0, -0.0) == 1
    assert compare(0.0, 0.0) == 0
    assert compare(-0.0, -0.0) == 0


def test_compare_orders_nan_above_everything():
    assert compare(math.nan, math.inf) == 1
    assert compare(math.inf, math.nan) == -1
    assert compare(math.nan, math.nan) == 0


def test_max_picks_positive_zero_whichever_way_round():
    # The builtin returns whichever argument came first, so one of these is wrong.
    assert not _is_negative_zero(java_max(-0.0, 0.0))
    assert not _is_negative_zero(java_max(0.0, -0.0))


def test_min_picks_negative_zero_whichever_way_round():
    assert _is_negative_zero(java_min(-0.0, 0.0))
    assert _is_negative_zero(java_min(0.0, -0.0))


def test_min_and_max_propagate_nan():
    # The builtins return the non-NaN operand depending on argument order.
    assert is_nan(java_max(math.nan, 1.0))
    assert is_nan(java_max(1.0, math.nan))
    assert is_nan(java_min(math.nan, 1.0))
    assert is_nan(java_min(1.0, math.nan))


def test_min_and_max_on_ordinary_values():
    assert java_max(2.0, 3.0) == 3.0
    assert java_max(3.0, 2.0) == 3.0
    assert java_min(2.0, 3.0) == 2.0
    assert java_min(3.0, 2.0) == 2.0


def test_clamp_clamps():
    assert clamp(5.0, 0.0, 1.0) == 1.0
    assert clamp(-5.0, 0.0, 1.0) == 0.0
    assert clamp(0.5, 0.0, 1.0) == 0.5


def test_clamp_propagates_a_nan_value_but_rejects_a_nan_bound():
    assert is_nan(clamp(math.nan, 0.0, 1.0))
    with pytest.raises(ValueError):
        clamp(0.5, math.nan, 1.0)
    with pytest.raises(ValueError):
        clamp(0.5, 0.0, math.nan)


def test_clamp_rejects_inverted_bounds():
    with pytest.raises(ValueError):
        clamp(0.5, 1.0, 0.0)
    # Equal bounds are fine, and so is -0.0 below +0.0...
    assert clamp(0.5, 1.0, 1.0) == 1.0
    assert clamp(0.5, -0.0, 0.0) == 0.0
    # ...but +0.0 above -0.0 is inverted, because Double.compare says so.
    with pytest.raises(ValueError):
        clamp(0.5, 0.0, -0.0)


def test_signum_passes_zero_and_nan_through():
    assert signum(3.5) == 1.0
    assert signum(-3.5) == -1.0
    assert signum(0.0) == 0.0
    assert _is_negative_zero(signum(-0.0))
    assert is_nan(signum(math.nan))
