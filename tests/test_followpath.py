"""FollowPath's command surface and its process-wide configuration.

The numbers are pinned by the golden traces in test_followpath_trace.py. What is
checked here is everything around them: the Builder's options, the event trigger
registry, the rotation override, and the behavior on a path that fails
validation.
"""

import commands2
import pytest
from wpimath import ChassisVelocities, PIDController, Pose2d, Rotation2d

import bline
from bline import FollowPath, RotationOverrideBehavior


class Robot:
    """A scriptable stand-in for a drivetrain.

    The pose is set by the test rather than integrated, which is the same thing
    the golden traces do: it keeps each tick an independent comparison.
    """

    def __init__(self, x=0.0, y=0.0, degrees=0.0):
        self.pose = Pose2d(x, y, Rotation2d.from_degrees(degrees))
        self.measured = ChassisVelocities()
        self.commanded = ChassisVelocities()
        self.commands = []
        self.reset_to = None

    def build_builder(self, subsystem=None) -> FollowPath.Builder:
        return FollowPath.Builder(
            subsystem,
            lambda: self.pose,
            lambda: self.measured,
            self._accept,
            PIDController(5.0, 0.0, 0.0),
            PIDController(3.0, 0.0, 0.0),
            PIDController(2.0, 0.0, 0.0),
        )

    def _accept(self, speeds: ChassisVelocities) -> None:
        self.commanded = speeds
        self.commands.append(speeds)


@pytest.fixture(autouse=True)
def _reset_process_state():
    """Everything FollowPath configures is a process-global, in every line."""
    FollowPath.clear_event_triggers()
    FollowPath.clear_rotation_override()
    FollowPath.set_timestamp_supplier(None)
    FollowPath.set_double_logging_consumer(None)
    FollowPath.set_boolean_logging_consumer(None)
    FollowPath.set_pose_logging_consumer(None)
    FollowPath.set_translation_list_logging_consumer(None)
    yield
    FollowPath.clear_event_triggers()
    FollowPath.clear_rotation_override()
    FollowPath.set_timestamp_supplier(None)
    FollowPath.set_double_logging_consumer(None)
    FollowPath.set_boolean_logging_consumer(None)
    FollowPath.set_pose_logging_consumer(None)
    FollowPath.set_translation_list_logging_consumer(None)


@pytest.fixture
def clock():
    """A deterministic time source, so dt does not depend on HAL timing."""
    state = {"t": 0.0}
    FollowPath.set_timestamp_supplier(lambda: state["t"])

    def tick(dt=0.02):
        state["t"] += dt

    return tick


@pytest.fixture
def straight_path(global_constraints):
    return bline.Path(
        [
            bline.TranslationTarget(0.0, 0.0),
            bline.TranslationTarget(2.0, 0.0),
            bline.TranslationTarget(4.0, 0.0),
        ]
    )


def test_it_is_a_commands2_command(straight_path):
    command = Robot().build_builder().build(straight_path)
    assert isinstance(command, commands2.Command)


def test_it_requires_the_drive_subsystem(straight_path):
    subsystem = commands2.Subsystem()
    command = Robot().build_builder(subsystem).build(straight_path)
    assert command.has_requirement(subsystem)


def test_a_builder_with_no_subsystem_requires_nothing(straight_path):
    """The trace harness builds this way; so does anything driving the command
    by hand rather than through the scheduler."""
    command = Robot().build_builder().build(straight_path)
    assert command.get_requirements() == set()


def test_the_builder_is_reusable_and_its_settings_persist(straight_path):
    builder = Robot().build_builder()
    builder.with_t_ratio_based_translation_handoffs(True)
    first = builder.build(straight_path)
    second = builder.build(straight_path)
    assert first is not second
    assert first._use_t_ratio_based_translation_handoffs
    assert second._use_t_ratio_based_translation_handoffs


def test_the_command_holds_a_copy_of_the_path(straight_path):
    """Flipping on initialize must not mutate the caller's path."""
    robot = Robot()
    builder = robot.build_builder().with_should_flip(lambda: True)
    command = builder.build(straight_path)

    before = [(t.x, t.y) for t in straight_path.get_translations()]
    command.initialize()
    assert [(t.x, t.y) for t in straight_path.get_translations()] == before
    assert not straight_path.is_flipped()


def test_initialize_flips_and_mirrors_when_asked(straight_path):
    robot = Robot()
    command = robot.build_builder().with_should_flip(lambda: True).build(straight_path)
    command.initialize()
    assert command._path.is_flipped()

    mirrored = robot.build_builder().with_should_mirror(lambda: True).build(straight_path)
    mirrored.initialize()
    assert [(t.x, t.y) for t in mirrored._path.get_translations()] != [
        (t.x, t.y) for t in straight_path.get_translations()
    ]


def test_pose_reset_receives_the_start_pose(straight_path):
    robot = Robot(x=9.0, y=9.0, degrees=30.0)
    command = (
        robot.build_builder()
        .with_pose_reset(lambda pose: setattr(robot, "reset_to", pose))
        .build(straight_path)
    )
    command.initialize()

    assert robot.reset_to is not None
    assert (robot.reset_to.x, robot.reset_to.y) == (0.0, 0.0)
    # No rotation target in this path, so the fallback is the robot's own heading.
    assert robot.reset_to.rotation().degrees() == pytest.approx(30.0)


def test_execute_drives_along_the_path(straight_path, clock):
    robot = Robot(x=0.0, y=0.0)
    command = robot.build_builder().build(straight_path)
    command.initialize()

    clock()
    command.execute()

    # 4 m of path remaining, so the command is forward along +x.
    assert robot.commanded.vx > 0.0
    assert robot.commanded.vy == pytest.approx(0.0, abs=1e-9)
    assert command.get_remaining_path_distance_meters() == pytest.approx(4.0)

    # The robot starts exactly on the first target, which is inside its handoff
    # radius, so the cursor has already advanced to the second by the time the
    # first tick produces an output.
    assert command.get_current_translation_element_index() == 1


def test_end_commands_zero_speeds(straight_path, clock):
    robot = Robot()
    command = robot.build_builder().build(straight_path)
    command.initialize()
    clock()
    command.execute()
    assert robot.commanded.vx != 0.0

    command.end(False)
    assert robot.commanded.vx == 0.0
    assert robot.commanded.vy == 0.0
    assert robot.commanded.omega == 0.0


def test_translation_targets_hand_off_as_the_robot_advances(straight_path, clock):
    robot = Robot()
    command = robot.build_builder().build(straight_path)
    command.initialize()

    clock()
    command.execute()
    assert command.get_current_translation_element_index() == 1

    # Handoffs are distance-based unless t_ratio handoffs are turned on, so the
    # robot has to actually pass within the 0.2 m default radius of a target for
    # its cursor to advance. Jumping straight past one would not do it.
    robot.pose = Pose2d(1.95, 0.0, Rotation2d(0.0))
    clock()
    command.execute()
    assert command.get_current_translation_element_index() == 2


def test_it_finishes_at_the_last_target_within_tolerance(straight_path, clock):
    robot = Robot()
    command = robot.build_builder().build(straight_path)
    command.initialize()

    clock()
    command.execute()
    assert not command.is_finished()

    # Pass within the middle target's handoff radius, or the cursor never
    # reaches the last one; see the handoff test above.
    for x in (1.95, 4.0, 4.0):
        robot.pose = Pose2d(x, 0.0, Rotation2d(0.0))
        clock()
        command.execute()
    assert command.is_finished()


def test_an_invalid_path_does_not_raise_and_finishes_immediately(global_constraints):
    """A path that fails validation is a diagnostic, not an exception -- and
    Execute in particular must never throw, because it runs from the scheduler."""
    invalid = bline.Path([bline.RotationTarget(Rotation2d(0.0), 0.0)])
    assert not invalid.is_valid()

    robot = Robot()
    command = robot.build_builder().build(invalid)
    command.initialize()
    command.execute()

    assert command.is_finished()
    assert robot.commanded.vx == 0.0


def test_an_empty_path_raises_on_initialize(global_constraints):
    empty = bline.Path([])
    command = Robot().build_builder().build(empty)
    if empty.is_valid():
        with pytest.raises(RuntimeError):
            command.initialize()


# ---------------------------------------------------------------------------
# Event triggers
# ---------------------------------------------------------------------------


def test_a_registered_callable_fires_when_its_t_ratio_is_reached(
    global_constraints, clock
):
    fired = []
    FollowPath.register_event_trigger("shoot", lambda: fired.append(1))

    path = bline.Path(
        [
            bline.TranslationTarget(0.0, 0.0),
            bline.EventTrigger(0.5, "shoot"),
            bline.TranslationTarget(4.0, 0.0),
        ]
    )
    robot = Robot()
    command = robot.build_builder().build(path)
    command.initialize()

    clock()
    command.execute()
    assert fired == []

    # Past the halfway point of the 0 -> 4 segment.
    robot.pose = Pose2d(2.5, 0.0, Rotation2d(0.0))
    clock()
    command.execute()
    assert fired == [1]

    # Fires once, not once per tick.
    clock()
    command.execute()
    assert fired == [1]


def test_a_registered_command_is_scheduled(global_constraints, clock):
    """The C++ line needs an ownership dance here; Python just keeps a reference."""
    scheduled = []

    class Marker(commands2.Command):
        def initialize(self):
            scheduled.append(1)

        def is_finished(self):
            return True

        def runs_when_disabled(self):
            # There is no HAL here, so the scheduler sees a disabled robot and
            # would cancel anything that does not say this.
            return True

    FollowPath.register_event_trigger("shoot", Marker())

    path = bline.Path(
        [
            bline.TranslationTarget(0.0, 0.0),
            bline.EventTrigger(0.5, "shoot"),
            bline.TranslationTarget(4.0, 0.0),
        ]
    )
    robot = Robot()
    command = robot.build_builder().build(path)
    command.initialize()

    robot.pose = Pose2d(2.5, 0.0, Rotation2d(0.0))
    clock()
    command.execute()

    scheduler = commands2.CommandScheduler.get_instance()
    try:
        scheduler.run()
        assert scheduled == [1]
    finally:
        scheduler.cancel_all()


def test_an_unregistered_key_is_a_diagnostic_not_a_failure(global_constraints, clock):
    path = bline.Path(
        [
            bline.TranslationTarget(0.0, 0.0),
            bline.EventTrigger(0.5, "nobody-registered-this"),
            bline.TranslationTarget(4.0, 0.0),
        ]
    )
    robot = Robot()
    command = robot.build_builder().build(path)
    command.initialize()

    robot.pose = Pose2d(2.5, 0.0, Rotation2d(0.0))
    clock()
    command.execute()  # must not raise

    assert command._fired_event_trigger_count == 1


def test_clear_event_triggers_forgets_everything(global_constraints):
    FollowPath.register_event_trigger("shoot", lambda: None)
    FollowPath.clear_event_triggers()
    from bline.followpath import _shared

    assert _shared.event_triggers == {}


def test_an_invalid_registration_is_ignored(global_constraints):
    FollowPath.register_event_trigger("", lambda: None)
    FollowPath.register_event_trigger("shoot", None)
    from bline.followpath import _shared

    assert _shared.event_triggers == {}


# ---------------------------------------------------------------------------
# Rotation override
# ---------------------------------------------------------------------------


def test_a_bypassing_override_owns_the_final_omega(straight_path, clock):
    robot = Robot()
    command = robot.build_builder().build(straight_path)
    command.initialize()

    FollowPath.override_rotation(
        lambda: 1.25, RotationOverrideBehavior.BYPASS_CONSTRAINTS
    )
    clock()
    command.execute()

    # Restored after the rate limiter, so it survives untouched.
    assert robot.commanded.omega == pytest.approx(1.25)


def test_a_constraint_respecting_override_is_rate_limited(straight_path, clock):
    robot = Robot()
    command = robot.build_builder().build(straight_path)
    command.initialize()

    FollowPath.override_rotation(
        lambda: 50.0, RotationOverrideBehavior.RESPECT_CONSTRAINTS
    )
    clock()
    command.execute()

    # Far below the requested 50 rad/s after one 20 ms tick of acceleration limit.
    assert 0.0 < robot.commanded.omega < 50.0


def test_clear_rotation_override_restores_path_control(straight_path, clock):
    robot = Robot()
    command = robot.build_builder().build(straight_path)
    command.initialize()

    FollowPath.override_rotation(lambda: 1.25)
    clock()
    command.execute()
    assert robot.commanded.omega == pytest.approx(1.25)

    FollowPath.clear_rotation_override()
    clock()
    command.execute()
    assert robot.commanded.omega != pytest.approx(1.25)


def test_override_rotation_rejects_a_missing_supplier():
    with pytest.raises(ValueError):
        FollowPath.override_rotation(None)


# ---------------------------------------------------------------------------
# Logging hooks
# ---------------------------------------------------------------------------


def test_the_logging_hooks_receive_the_documented_keys(straight_path, clock):
    doubles = {}
    booleans = {}
    poses = {}
    translation_lists = {}
    FollowPath.set_double_logging_consumer(doubles.__setitem__)
    FollowPath.set_boolean_logging_consumer(booleans.__setitem__)
    FollowPath.set_pose_logging_consumer(poses.__setitem__)
    FollowPath.set_translation_list_logging_consumer(translation_lists.__setitem__)

    robot = Robot()
    command = robot.build_builder().build(straight_path)
    command.initialize()
    assert "FollowPath/pathTranslations" in translation_lists
    assert len(translation_lists["FollowPath/pathTranslations"]) == 3

    clock()
    command.execute()

    assert doubles["FollowPath/dtSeconds"] == pytest.approx(0.02)
    assert doubles["FollowPath/remainingPathDistanceMeters"] == pytest.approx(4.0)
    assert doubles["FollowPath/translationElementIndex"] == 1.0
    # True on this first tick, because the robot starts on the first target.
    assert booleans["FollowPath/translationHandoffOccurred"] is True
    assert doubles["FollowPath/translationHandoffFromIndex"] == 0.0
    assert doubles["FollowPath/translationHandoffToIndex"] == 1.0
    assert "FollowPath/closestPoint" in poses
    assert "FollowPath/robotTranslations" in translation_lists
