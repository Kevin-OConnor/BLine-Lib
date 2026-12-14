"""FlippingUtil and the holonomic rate limiter through the Python bindings.

These are the two leaf utilities: no file I/O, no global path state, so they are
where the binding's handling of geometry types, spans and enums is cheapest to
check.
"""

import math

import pytest
from wpimath import ChassisVelocities, Pose2d, Rotation2d, Translation2d

from bline import flipping_util, following


@pytest.fixture(autouse=True)
def _restore_field_settings():
    """FlippingUtil's symmetry and field size are process-global in every line.

    A test that changes them has to put them back, or it changes the answers for
    every test that runs afterwards.
    """
    symmetry = flipping_util.get_symmetry_type()
    size_x = flipping_util.get_field_size_x()
    size_y = flipping_util.get_field_size_y()
    yield
    flipping_util.set_symmetry_type(symmetry)
    flipping_util.set_field_size_x(size_x)
    flipping_util.set_field_size_y(size_y)


def test_defaults_match_the_documented_values():
    # pybind11 enum values are not identity-singletons; compare by value.
    assert flipping_util.get_symmetry_type() == flipping_util.FieldSymmetry.ROTATIONAL
    assert flipping_util.get_field_size_x() == pytest.approx(16.54)
    assert flipping_util.get_field_size_y() == pytest.approx(8.07)


def test_rotational_flip_is_a_180_degree_rotation_about_field_centre():
    flipped = flipping_util.flip_field_position(Translation2d(1.0, 2.0))
    assert flipped.x == pytest.approx(16.54 - 1.0)
    assert flipped.y == pytest.approx(8.07 - 2.0)


def test_flipping_twice_returns_the_original_position():
    original = Translation2d(3.25, 1.5)
    there_and_back = flipping_util.flip_field_position(
        flipping_util.flip_field_position(original)
    )
    assert there_and_back.x == pytest.approx(original.x)
    assert there_and_back.y == pytest.approx(original.y)


def test_mirror_leaves_x_alone():
    mirrored = flipping_util.mirror_field_position(Translation2d(1.0, 2.0))
    assert mirrored.x == pytest.approx(1.0)
    assert mirrored.y == pytest.approx(8.07 - 2.0)


def test_mirror_field_rotation_negates():
    mirrored = flipping_util.mirror_field_rotation(Rotation2d.from_degrees(30.0))
    assert mirrored.degrees() == pytest.approx(-30.0)


def test_flip_field_pose_flips_both_halves():
    flipped = flipping_util.flip_field_pose(Pose2d(1.0, 2.0, Rotation2d(0.0)))
    assert flipped.x == pytest.approx(16.54 - 1.0)
    assert flipped.y == pytest.approx(8.07 - 2.0)
    assert abs(flipped.rotation().degrees()) == pytest.approx(180.0)


def test_field_size_setters_change_the_flip():
    flipping_util.set_field_size_x(10.0)
    flipping_util.set_field_size_y(5.0)
    flipped = flipping_util.flip_field_position(Translation2d(1.0, 1.0))
    assert flipped.x == pytest.approx(9.0)
    assert flipped.y == pytest.approx(4.0)


def test_feedforwards_only_move_under_mirrored_symmetry():
    """The span type caster: a Python sequence in, a list of floats out."""
    assert flipping_util.flip_feedforwards([1.0, 2.0, 3.0, 4.0]) == [1.0, 2.0, 3.0, 4.0]

    flipping_util.set_symmetry_type(flipping_util.FieldSymmetry.MIRRORED)
    assert flipping_util.flip_feedforwards([1.0, 2.0, 3.0, 4.0]) == [2.0, 1.0, 4.0, 3.0]
    assert flipping_util.flip_feedforwards((1.0, 2.0)) == [2.0, 1.0]


def test_flip_field_speeds_negates_translation_under_rotational_symmetry():
    flipped = flipping_util.flip_field_speeds(ChassisVelocities(1.0, 2.0, 3.0))
    assert flipped.vx == pytest.approx(-1.0)
    assert flipped.vy == pytest.approx(-2.0)
    assert flipped.omega == pytest.approx(3.0)


def test_rate_limiter_clamps_acceleration_from_a_standstill():
    """4 m/s^2 for one 20 ms tick is 0.08 m/s, whatever was asked for."""
    limited = following.holonomic_rate_limit(
        ChassisVelocities(5.0, 0.0, 0.0),
        ChassisVelocities(0.0, 0.0, 0.0),
        0.02,
        4.0,
        8.0,
        5.0,
        2 * math.pi,
    )
    assert limited.vx == pytest.approx(0.08)
    assert limited.vy == pytest.approx(0.0)


def test_rate_limiter_applies_velocity_limits_only_when_dt_is_not_positive():
    limited = following.holonomic_rate_limit(
        ChassisVelocities(9.0, 0.0, 0.0),
        ChassisVelocities(0.0, 0.0, 0.0),
        0.0,
        4.0,
        8.0,
        5.0,
        2 * math.pi,
    )
    assert limited.vx == pytest.approx(5.0)


def test_rate_limiter_rejects_a_negative_acceleration_limit():
    """std::invalid_argument arrives in Python as ValueError."""
    with pytest.raises(ValueError):
        following.holonomic_rate_limit(
            ChassisVelocities(1.0, 0.0, 0.0),
            ChassisVelocities(0.0, 0.0, 0.0),
            0.02,
            -1.0,
            8.0,
            5.0,
            2 * math.pi,
        )
