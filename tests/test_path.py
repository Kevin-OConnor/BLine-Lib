"""The path model through the Python bindings.

What is being checked here is the binding, not the algorithm -- the Java and
Catch2 suites already pin the behavior. These tests exist to catch the things
that can only go wrong at the language boundary: the std::variant of path
elements arriving as the right Python type, chaining setters returning the same
object rather than a copy, std::optional becoming None, and C++ exceptions
becoming the right Python ones.
"""

import pytest
from wpimath import Pose2d, Rotation2d

import bline


def test_elements_come_back_as_the_python_type_they_were_put_in(global_constraints):
    """PathElement is a std::variant; pybind11 maps it to a Python union."""
    path = bline.Path(
        [
            bline.Waypoint(Pose2d(1.0, 1.0, Rotation2d(0.0))),
            bline.TranslationTarget(3.0, 1.0),
            bline.RotationTarget(Rotation2d.from_degrees(90.0), 0.5),
            bline.EventTrigger(0.75, "shoot"),
        ]
    )

    elements = path.get_path_elements()
    assert isinstance(elements[0], bline.Waypoint)
    assert isinstance(elements[1], bline.TranslationTarget)
    assert isinstance(elements[2], bline.RotationTarget)
    assert isinstance(elements[3], bline.EventTrigger)

    # Same strings Java's getClass().getSimpleName() produces.
    assert [bline.path_element_type_name(e) for e in elements] == [
        "Waypoint",
        "TranslationTarget",
        "RotationTarget",
        "EventTrigger",
    ]


def test_element_fields_round_trip(global_constraints):
    trigger = bline.EventTrigger(0.75, "shoot")
    assert trigger.t_ratio == pytest.approx(0.75)
    assert trigger.lib_key == "shoot"

    target = bline.TranslationTarget(3.0, 1.0, 0.4)
    assert target.translation.x == pytest.approx(3.0)
    assert target.intermediate_handoff_radius_meters == pytest.approx(0.4)

    # std::optional<double> with no value becomes None, not 0.0.
    assert bline.TranslationTarget(3.0, 1.0).intermediate_handoff_radius_meters is None


def test_elements_compare_by_value(global_constraints):
    assert bline.EventTrigger(0.5, "a") == bline.EventTrigger(0.5, "a")
    assert bline.EventTrigger(0.5, "a") != bline.EventTrigger(0.5, "b")


def test_translations_expand_waypoints_and_skip_non_positional_elements(
    global_constraints,
):
    path = bline.Path(
        [
            bline.Waypoint(Pose2d(1.0, 1.0, Rotation2d(0.0))),
            bline.RotationTarget(Rotation2d.from_degrees(90.0), 0.5),
            bline.EventTrigger(0.75, "shoot"),
            bline.TranslationTarget(3.0, 1.0),
        ]
    )

    assert path.is_valid()
    assert [(t.x, t.y) for t in path.get_translations()] == [(1.0, 1.0), (3.0, 1.0)]


def test_path_supports_len_indexing_and_iteration(global_constraints):
    path = bline.Path(
        [
            bline.Waypoint(Pose2d(1.0, 1.0, Rotation2d(0.0))),
            bline.TranslationTarget(3.0, 1.0),
        ]
    )

    assert len(path) == 2
    assert isinstance(path[0], bline.Waypoint)
    assert isinstance(path[-1], bline.TranslationTarget)
    assert [bline.path_element_type_name(e) for e in path] == [
        "Waypoint",
        "TranslationTarget",
    ]
    with pytest.raises(IndexError):
        path[2]


def test_start_pose_and_module_direction(global_constraints):
    path = bline.Path(
        [
            bline.Waypoint(Pose2d(1.0, 1.0, Rotation2d.from_degrees(45.0))),
            bline.TranslationTarget(3.0, 1.0),
        ]
    )

    start = path.get_start_pose()
    assert (start.x, start.y) == (1.0, 1.0)
    assert start.rotation().degrees() == pytest.approx(45.0)

    # The supplier overload takes any Python callable returning a Pose2d. The
    # result is `robotRotation - directionToTarget`, so a robot at the origin
    # facing 0 with the first target at (1, 1) gets -45 degrees.
    direction = path.get_initial_module_direction(
        lambda: Pose2d(0.0, 0.0, Rotation2d(0.0))
    )
    assert direction.degrees() == pytest.approx(-45.0)


def test_start_pose_on_an_invalid_path_raises(global_constraints):
    """A path with no translation target is invalid; only GetStartPose throws."""
    path = bline.Path([bline.RotationTarget(Rotation2d(0.0), 0.0)])
    assert not path.is_valid()
    assert path.get_translations() == []
    with pytest.raises(RuntimeError):
        path.get_start_pose()


def _coords(path):
    """A flat list of floats: pytest.approx cannot compare nested tuples."""
    return [v for t in path.get_translations() for v in (t.x, t.y)]

def test_set_flipped_is_latched_and_idempotent(global_constraints):
    """Upstream replaced flip()/undo_flip() with a latched set_flipped(bool).

    The point of the change is that asking for a state the path is already in
    does nothing, so a flip policy evaluated once per execution -- which is
    what FollowPath does -- cannot double-apply.
    """
    path = bline.Path(
        [
            bline.Waypoint(Pose2d(1.0, 1.0, Rotation2d(0.0))),
            bline.TranslationTarget(3.0, 1.0),
        ]
    )
    original = _coords(path)

    path.set_flipped(True)
    assert path.is_flipped()
    flipped = _coords(path)
    assert flipped != original

    path.set_flipped(True)  # already flipped: no further effect
    assert _coords(path) == pytest.approx(flipped)

    path.set_flipped(False)
    assert not path.is_flipped()
    assert _coords(path) == pytest.approx(original)

    path.set_flipped(False)  # already unflipped: still no effect
    assert _coords(path) == pytest.approx(original)


def test_set_mirrored_is_latched_and_idempotent(global_constraints):
    """Mirroring is latched too now; it used to be a bare toggle."""
    path = bline.Path(
        [
            bline.Waypoint(Pose2d(1.0, 1.0, Rotation2d(0.0))),
            bline.TranslationTarget(3.0, 1.0),
        ]
    )
    original = _coords(path)

    path.set_mirrored(True)
    assert path.is_mirrored()
    mirrored = _coords(path)
    assert mirrored != original

    path.set_mirrored(True)
    assert _coords(path) == pytest.approx(mirrored)

    path.set_mirrored(False)
    assert not path.is_mirrored()
    assert _coords(path) == pytest.approx(original)


def test_flip_and_mirror_compose_and_unwind_independently(global_constraints):
    path = bline.Path(
        [
            bline.Waypoint(Pose2d(1.0, 1.0, Rotation2d(0.0))),
            bline.TranslationTarget(3.0, 1.0),
        ]
    )
    original = _coords(path)

    path.set_flipped(True)
    path.set_mirrored(True)
    assert path.is_flipped() and path.is_mirrored()

    path.set_mirrored(False)
    path.set_flipped(False)
    assert _coords(path) == pytest.approx(original)


def test_path_constraints_setters_chain_on_the_same_object():
    """reference_internal, not a copy: the third call must see the first two."""
    constraints = bline.PathConstraints()
    returned = constraints.set_max_velocity_meters_per_sec(3.0)
    assert returned is constraints

    chained = (
        bline.PathConstraints()
        .set_max_velocity_meters_per_sec(3.0)
        .set_max_acceleration_meters_per_sec2(
            [bline.RangedConstraint(value=2.0, start_ordinal=0, end_ordinal=1)]
        )
        .set_end_translation_tolerance_meters(0.05)
    )

    assert chained.get_max_velocity_meters_per_sec()[0].value == pytest.approx(3.0)
    assert chained.get_max_acceleration_meters_per_sec2()[0].end_ordinal == 1
    assert chained.get_end_translation_tolerance_meters() == pytest.approx(0.05)
    # An unset optional constraint is None.
    assert chained.get_min_velocity_deg_per_sec() is None


def test_path_constraints_override_the_global_tolerances(global_constraints):
    path = bline.Path([bline.TranslationTarget(0.0, 0.0), bline.TranslationTarget(1.0, 0.0)])
    assert path.get_end_translation_tolerance_meters() == pytest.approx(
        global_constraints.end_translation_tolerance_meters
    )

    path.set_path_constraints(
        bline.PathConstraints().set_end_translation_tolerance_meters(0.01)
    )
    assert path.get_end_translation_tolerance_meters() == pytest.approx(0.01)


def test_add_path_element_chains(global_constraints):
    path = bline.Path([bline.TranslationTarget(0.0, 0.0), bline.TranslationTarget(1.0, 0.0)])
    assert path.add_path_element(bline.TranslationTarget(2.0, 0.0)) is path
    assert len(path) == 3


def test_element_mutation(global_constraints):
    path = bline.Path(
        [
            bline.TranslationTarget(0.0, 0.0),
            bline.TranslationTarget(1.0, 0.0),
            bline.TranslationTarget(2.0, 0.0),
        ]
    )

    path.set_element(1, bline.TranslationTarget(1.5, 0.0))
    assert path.get_element(1).translation.x == pytest.approx(1.5)

    removed = path.remove_element(2)
    assert isinstance(removed, bline.TranslationTarget)
    assert removed.translation.x == pytest.approx(2.0)
    assert len(path) == 2

    path.reorder_elements([1, 0])
    assert path.get_element(0).translation.x == pytest.approx(1.5)

    with pytest.raises(IndexError):
        path.get_element(99)
    with pytest.raises(ValueError):
        path.reorder_elements([0])


def test_resolved_constraints_pair_each_element_with_its_limits(global_constraints):
    path = bline.Path(
        [
            bline.Waypoint(Pose2d(1.0, 1.0, Rotation2d(0.0))),
            bline.EventTrigger(0.5, "shoot"),
            bline.TranslationTarget(3.0, 1.0),
        ]
    )

    resolved = path.get_path_elements_with_constraints()
    assert len(resolved) == 3

    element, constraint = resolved[0]
    assert isinstance(element, bline.Waypoint)
    assert isinstance(constraint, bline.WaypointConstraint)
    assert constraint.max_velocity_meters_per_sec == pytest.approx(
        global_constraints.max_velocity_meters_per_sec
    )

    # An EventTrigger has no constraint, and std::nullopt is None.
    event_element, event_constraint = resolved[1]
    assert isinstance(event_element, bline.EventTrigger)
    assert event_constraint is None

    # The follower's view splits each waypoint into its two halves.
    assert len(path.get_path_elements_with_constraints_no_waypoints()) == 4


def test_copy_is_deep(global_constraints):
    path = bline.Path([bline.TranslationTarget(0.0, 0.0), bline.TranslationTarget(1.0, 0.0)])
    copy = path.copy()

    copy.add_path_element(bline.TranslationTarget(2.0, 0.0))
    assert len(path) == 2
    assert len(copy) == 3


def test_default_global_constraints_are_process_global(global_constraints):
    assert bline.Path.get_default_global_constraints_or_empty() == global_constraints

    other = bline.DefaultGlobalConstraints(
        max_velocity_meters_per_sec=1.0,
        max_acceleration_meters_per_sec2=2.0,
        max_velocity_deg_per_sec=3.0,
        max_acceleration_deg_per_sec2=4.0,
        end_translation_tolerance_meters=0.5,
        end_rotation_tolerance_deg=6.0,
        intermediate_handoff_radius_meters=0.7,
    )
    # Constructing a Path with explicit defaults installs them process-wide.
    path = bline.Path(
        [bline.TranslationTarget(0.0, 0.0), bline.TranslationTarget(1.0, 0.0)], None, other
    )
    # get_default_global_constraints reads the same process-wide value the
    # static setter writes; it is an instance method only because the C++ one is.
    assert path.get_default_global_constraints() == other
    assert bline.Path.get_default_global_constraints_or_empty() == other


def test_aggregates_have_keyword_constructors_and_repr():
    constraint = bline.WaypointConstraint(
        max_velocity_meters_per_sec=4.0,
        max_acceleration_meters_per_sec2=6.0,
        max_velocity_deg_per_sec=540.0,
        max_acceleration_deg_per_sec2=720.0,
    )
    assert constraint.min_velocity_meters_per_sec == pytest.approx(0.0)
    assert "max_velocity_meters_per_sec=4" in repr(constraint)

    assert "EventTrigger(t_ratio=0.5, lib_key='shoot')" == repr(
        bline.EventTrigger(0.5, "shoot")
    )
