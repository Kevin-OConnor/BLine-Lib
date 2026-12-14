"""FollowPath's command surface and its process-wide configuration.

The numbers are pinned by the golden traces in test_followpath_trace.py. What is
checked here is everything around them: the Builder's wiring, the event trigger
registry and its scheduler pump, the rotation override, the logging hooks, and
the behavior on a path that fails validation.

Since the alpha-7 re-port this module is a thin adapter over the wrapped
``FollowerSession``, so these tests deliberately stay on the *adapter's* seams.
Anything about how motion is computed belongs to the traces, which pin the one
shared C++ implementation rather than a second Python one.
"""

import commands2
import pytest
from wpimath import ChassisVelocities, PIDController, Pose2d, Rotation2d

import bline
from bline import FollowPath, RotationOverrideBehavior
from bline.following import DriveType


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

    def build_builder(
        self, subsystem=None, drive_type=DriveType.SWERVE
    ) -> FollowPath.Builder:
        return FollowPath.Builder(
            subsystem,
            drive_type,
            lambda: self.pose,
            self._reset,
            lambda: self.measured,
            self._accept,
            PIDController(5.0, 0.0, 0.0),
            PIDController(3.0, 0.0, 0.0),
            PIDController(2.0, 0.0, 0.0),
        )

    def _accept(self, speeds: ChassisVelocities) -> None:
        self.commanded = speeds
        self.commands.append(speeds)

    def _reset(self, pose: Pose2d) -> None:
        self.reset_to = pose
        self.pose = pose


@pytest.fixture(autouse=True)
def _reset_process_state():
    """Everything FollowPath configures is a process-global, in every line."""

    def clear():
        FollowPath.clear_event_triggers()
        FollowPath.clear_rotation_override()
        FollowPath.set_timestamp_supplier(None)
        FollowPath.set_double_logging_consumer(None)
        FollowPath.set_boolean_logging_consumer(None)
        FollowPath.set_pose_logging_consumer(None)
        FollowPath.set_translation_list_logging_consumer(None)

    clear()
    yield
    clear()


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


# ---------------------------------------------------------------------------
# Command surface
# ---------------------------------------------------------------------------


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


def test_the_builder_is_reusable_and_each_build_is_independent(straight_path):
    """The builder holds the robot wiring; each build gets its own session."""
    builder = Robot().build_builder()
    first = builder.build(straight_path)
    second = builder.build(straight_path)
    assert first is not second
    assert first._follower is not second._follower


def test_the_builder_flip_policy_applies_to_later_builds(straight_path, clock):
    """A ``with_...`` setting persists on the builder, matching the other lines."""
    robot = Robot()
    builder = robot.build_builder().with_should_flip(lambda: True)
    command = builder.build(straight_path)
    command.initialize()

    clock()
    command.execute()

    # The path runs along y=0 unflipped, so an unflipped run from the origin is
    # pure +x. Rotating it about the field centre puts every target up-field at
    # y=8.07, which is the one thing the robot at the origin can see: the
    # command now has a positive lateral component.
    assert robot.commanded.vx > 0.0
    assert robot.commanded.vy > 0.0


def test_an_unflipped_run_stays_on_the_authored_line(straight_path, clock):
    """The control for the flip test above."""
    robot = Robot()
    command = robot.build_builder().build(straight_path)
    command.initialize()

    clock()
    command.execute()
    assert robot.commanded.vx > 0.0
    assert robot.commanded.vy == pytest.approx(0.0, abs=1e-9)


def test_initialize_does_not_mutate_the_callers_path(straight_path):
    """Flipping on initialize must not reach back into the caller's Path."""
    robot = Robot()
    command = robot.build_builder().with_should_flip(lambda: True).build(straight_path)

    before = [(t.x, t.y) for t in straight_path.get_translations()]
    command.initialize()
    assert [(t.x, t.y) for t in straight_path.get_translations()] == before
    assert not straight_path.is_flipped()


def test_pose_reset_receives_the_start_pose(straight_path):
    robot = Robot(x=9.0, y=9.0, degrees=30.0)
    command = robot.build_builder().build(straight_path).with_pose_reset()
    command.initialize()

    assert robot.reset_to is not None
    assert (robot.reset_to.x, robot.reset_to.y) == (0.0, 0.0)
    # No rotation target in this path, so the fallback is the robot's own heading.
    assert robot.reset_to.rotation().degrees() == pytest.approx(30.0)


def test_without_pose_reset_the_robot_is_left_where_it_is(straight_path):
    robot = Robot(x=9.0, y=9.0, degrees=30.0)
    command = robot.build_builder().build(straight_path)
    command.initialize()
    assert robot.reset_to is None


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

    # The default handoff mode is radius-based, so the robot has to actually
    # pass within the 0.2 m radius of a target for its cursor to advance.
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
    execute in particular must never throw, because it runs from the scheduler."""
    invalid = bline.Path([bline.RotationTarget(Rotation2d(0.0), 0.0)])
    assert not invalid.is_valid()

    robot = Robot()
    command = robot.build_builder().build(invalid)
    command.initialize()
    command.execute()

    assert command.is_finished()
    assert robot.commanded.vx == 0.0


def test_an_empty_path_is_invalid_and_finishes_immediately(global_constraints):
    empty = bline.Path([])
    assert not empty.is_valid()

    command = Robot().build_builder().build(empty)
    command.initialize()
    command.execute()
    assert command.is_finished()


# ---------------------------------------------------------------------------
# Drive types
# ---------------------------------------------------------------------------


def test_a_tank_drive_commands_no_lateral_velocity(straight_path, clock):
    """Tank has no vy to give, whatever the guidance asks for."""
    robot = Robot(y=0.5)
    command = robot.build_builder(drive_type=DriveType.TANK).build(straight_path)
    command.initialize()

    clock()
    command.execute()
    assert robot.commanded.vy == pytest.approx(0.0)


def test_the_tank_direction_can_be_overridden_per_command(straight_path, clock):
    robot = Robot()
    command = (
        robot.build_builder(drive_type=DriveType.TANK)
        .build(straight_path)
        .with_tank_drive_direction(bline.DriveDirection.BACKWARD)
    )
    command.initialize()

    clock()
    command.execute()
    # Driving backward along a forward path means a non-positive forward speed.
    assert robot.commanded.vx <= 0.0


# ---------------------------------------------------------------------------
# Event triggers
# ---------------------------------------------------------------------------


def _event_path():
    return bline.Path(
        [
            bline.TranslationTarget(0.0, 0.0),
            bline.EventTrigger(0.5, "shoot"),
            bline.TranslationTarget(4.0, 0.0),
        ]
    )


def _pump():
    """Run one scheduler cycle's worth of event dispatch.

    The pump is a Subsystem, so in a robot program the scheduler calls this.
    Driving the command by hand means calling it by hand.
    """
    from bline import followpath

    followpath._events.dispatch()


def test_a_registered_callable_fires_when_its_t_ratio_is_reached(
    global_constraints, clock
):
    fired = []
    FollowPath.register_event_trigger("shoot", lambda: fired.append(1))

    robot = Robot()
    command = robot.build_builder().build(_event_path())
    command.initialize()

    clock()
    command.execute()
    _pump()
    assert fired == []

    # Past the halfway point of the 0 -> 4 segment.
    robot.pose = Pose2d(2.5, 0.0, Rotation2d(0.0))
    clock()
    command.execute()
    _pump()
    assert fired == [1]

    # Fires once, not once per tick.
    clock()
    command.execute()
    _pump()
    assert fired == [1]


def test_events_dispatch_outside_the_tracking_loop(global_constraints, clock):
    """The queue is drained by the pump, not by execute.

    This is what lets an action schedule or cancel commands -- the path command
    included -- without re-entering the follower.
    """
    fired = []
    FollowPath.register_event_trigger("shoot", lambda: fired.append(1))

    robot = Robot()
    command = robot.build_builder().build(_event_path())
    command.initialize()

    robot.pose = Pose2d(2.5, 0.0, Rotation2d(0.0))
    clock()
    command.execute()
    assert fired == []  # queued, not yet run

    _pump()
    assert fired == [1]


def test_ending_a_run_drops_its_queued_events(global_constraints, clock):
    fired = []
    FollowPath.register_event_trigger("shoot", lambda: fired.append(1))

    robot = Robot()
    command = robot.build_builder().build(_event_path())
    command.initialize()

    robot.pose = Pose2d(2.5, 0.0, Rotation2d(0.0))
    clock()
    command.execute()
    command.end(True)

    _pump()
    assert fired == []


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

    robot = Robot()
    command = robot.build_builder().build(_event_path())
    command.initialize()

    robot.pose = Pose2d(2.5, 0.0, Rotation2d(0.0))
    clock()
    command.execute()
    _pump()

    scheduler = commands2.CommandScheduler.get_instance()
    try:
        scheduler.run()
        assert scheduled == [1]
    finally:
        scheduler.cancel_all()


def test_an_unregistered_key_is_a_diagnostic_not_a_failure(
    global_constraints, clock, caplog
):
    robot = Robot()
    command = robot.build_builder().build(
        bline.Path(
            [
                bline.TranslationTarget(0.0, 0.0),
                bline.EventTrigger(0.5, "nobody-registered-this"),
                bline.TranslationTarget(4.0, 0.0),
            ]
        )
    )
    command.initialize()

    robot.pose = Pose2d(2.5, 0.0, Rotation2d(0.0))
    clock()
    with caplog.at_level("WARNING", logger="bline.followpath"):
        command.execute()  # must not raise
        _pump()

    assert "nobody-registered-this" in caplog.text


def test_one_failing_action_does_not_stop_the_rest(global_constraints, clock, caplog):
    fired = []
    FollowPath.register_event_trigger("boom", lambda: 1 / 0)
    FollowPath.register_event_trigger("shoot", lambda: fired.append(1))

    robot = Robot()
    command = robot.build_builder().build(
        bline.Path(
            [
                bline.TranslationTarget(0.0, 0.0),
                bline.EventTrigger(0.25, "boom"),
                bline.EventTrigger(0.5, "shoot"),
                bline.TranslationTarget(4.0, 0.0),
            ]
        )
    )
    command.initialize()

    robot.pose = Pose2d(2.5, 0.0, Rotation2d(0.0))
    clock()
    with caplog.at_level("ERROR", logger="bline.followpath"):
        command.execute()
        _pump()

    assert fired == [1]
    assert "Event trigger failed" in caplog.text


def test_clear_event_triggers_forgets_everything(global_constraints):
    from bline import followpath

    FollowPath.register_event_trigger("shoot", lambda: None)
    assert followpath._events._registry != {}

    FollowPath.clear_event_triggers()
    assert followpath._events._registry == {}


def test_an_invalid_registration_is_ignored(global_constraints):
    from bline import followpath

    FollowPath.register_event_trigger("", lambda: None)
    FollowPath.register_event_trigger("   ", lambda: None)
    FollowPath.register_event_trigger("shoot", None)
    assert followpath._events._registry == {}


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
    with pytest.raises((ValueError, TypeError)):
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


def test_a_logging_hook_can_be_cleared(straight_path, clock):
    doubles = {}
    FollowPath.set_double_logging_consumer(doubles.__setitem__)
    robot = Robot()
    command = robot.build_builder().build(straight_path)
    command.initialize()
    clock()
    command.execute()
    assert doubles

    FollowPath.set_double_logging_consumer(None)
    doubles.clear()
    clock()
    command.execute()
    assert doubles == {}
