"""Drawing paths on a Field2d through the Python bindings."""

import pytest
import wpilib
from wpimath import Pose2d, Rotation2d, Translation2d

import bline
from bline import bline_field


@pytest.fixture(autouse=True)
def _clear_auto_names():
    """Generated names restart at BLinePath0Trajectory after a clear.

    The registry keys on addresses and is never collected -- the documented
    divergence from Java's WeakHashMap -- so a test that does not clear it sees
    whatever the previous test left behind.
    """
    bline_field.clear_auto_names()
    yield
    bline_field.clear_auto_names()


@pytest.fixture
def path(global_constraints):
    return bline.Path(
        [
            bline.Waypoint(Pose2d(1.0, 1.0, Rotation2d(0.0))),
            bline.TranslationTarget(3.0, 1.0),
            bline.TranslationTarget(3.0, 3.0),
        ]
    )


def test_to_poses_synthesizes_rotations_from_the_polyline_direction():
    poses = bline_field.to_poses(
        [Translation2d(0.0, 0.0), Translation2d(1.0, 0.0), Translation2d(1.0, 1.0)]
    )

    assert [(p.x, p.y) for p in poses] == [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    assert poses[0].rotation().degrees() == pytest.approx(0.0)
    assert poses[1].rotation().degrees() == pytest.approx(90.0)
    # The final point inherits the last direction computed.
    assert poses[2].rotation().degrees() == pytest.approx(90.0)


def test_to_poses_on_an_empty_list():
    assert bline_field.to_poses([]) == []


def test_draw_path_generates_a_stable_name(path):
    field = wpilib.Field2d()

    name = bline_field.draw_path(field, path)
    assert name == "BLinePath0Trajectory"
    # Redrawing the same path on the same field reuses the slot.
    assert bline_field.draw_path(field, path) == name


def test_generated_names_are_per_field_and_path(path, global_constraints):
    field = wpilib.Field2d()
    other = bline.Path([bline.TranslationTarget(0.0, 0.0), bline.TranslationTarget(1.0, 0.0)])

    first = bline_field.draw_path(field, path)
    second = bline_field.draw_path(field, other)
    assert first != second


def test_explicit_names_get_the_trajectory_suffix(path):
    field = wpilib.Field2d()

    assert bline_field.draw_path(field, "Leave", path) == "LeaveTrajectory"
    # Already suffixed, case-insensitively: no second suffix.
    assert bline_field.draw_path(field, "LeaveTRAJECTORY", path) == "LeaveTRAJECTORY"
    # Names are trimmed.
    assert bline_field.draw_path(field, "  Leave  ", path) == "LeaveTrajectory"


def test_draw_path_rejects_a_blank_name(path):
    """std::invalid_argument arrives in Python as ValueError."""
    field = wpilib.Field2d()
    with pytest.raises(ValueError):
        bline_field.draw_path(field, "   ", path)


def test_draw_path_rejects_a_null_field(path):
    """None reaches C++ as nullptr, where the documented throw catches it.

    pybind11 converts None to a null pointer for pointer parameters, which
    preserves the C++ contract exactly rather than rejecting the call earlier
    with a different error.
    """
    with pytest.raises(ValueError):
        bline_field.draw_path(None, path)


def test_clear_auto_names_restarts_the_numbering(path):
    field = wpilib.Field2d()

    assert bline_field.draw_path(field, path) == "BLinePath0Trajectory"
    bline_field.clear_auto_names()
    assert bline_field.draw_path(field, path) == "BLinePath0Trajectory"
