"""The Python line of ``frc.robot.lib.BLine.FollowPath``.

A ``commands2.Command`` that drives the robot along a :class:`bline.Path` with
three PID controllers: translation (commands speed by driving the total
remaining path distance to zero), rotation (holonomic heading), and cross-track
(deviation from the line between translation targets).

Build commands with :class:`FollowPath.Builder`, which holds the robot-specific
configuration once and produces a command per path::

    builder = bline.FollowPath.Builder(
        drive_subsystem,
        lambda: drive.get_pose(),
        lambda: drive.get_robot_relative_speeds(),
        lambda speeds: drive.drive_robot_relative(speeds),
        PIDController(5.0, 0.0, 0.0),    # translation
        PIDController(3.0, 0.0, 0.0),    # rotation
        PIDController(2.0, 0.0, 0.0),    # cross-track
    )
    builder.with_default_should_flip()

    auto_command = builder.build(bline.Path("myPath"))

### Why this is Python and the rest of the package is not

Everything else in ``bline`` is a binding onto the C++ line. This is not, and
cannot be: ``bline::FollowPath`` is a ``wpi::cmd::Command``, and RobotPy's
commands2 is a pure-Python implementation with no C++ library to link against or
share a pybind11 type registry with. So the tracking loop is ported rather than
wrapped, while everything it operates on -- the path model, the resolved
constraints, the rate limiter -- still comes from the extension module.

### Parity notes

The port is deliberately literal, for the same reason the C++ one is: the same
phase ordering inside :meth:`execute`, the same epsilons, the same call counts
against the supplied callbacks. Where the Java line reads the robot pose three
separate times in one tick, so does this one, because a supplier reading a live
pose estimator can return different values across those reads.

Correspondence is checked by the same golden traces the C++ line is checked by,
rather than by inspection: the Java suite records every per-tick intermediate of
a scripted run into ``src/test/resources/parity/followpath-*.trace``, and
``tests/test_followpath_trace.py`` replays the identical inputs through this
command and asserts the identical numbers.
"""

from __future__ import annotations

import enum
import math
import threading
from typing import Callable, Dict, List, NamedTuple, Optional, Tuple, Union

import commands2
import wpilib
import wpimath
from wpimath import ChassisVelocities, PIDController, Pose2d, Rotation2d, Translation2d

from . import _alerts
from ._alerts import Level as _Level
from ._bline import chassis_rate_limiter
from ._bline import (
    EventTrigger,
    Path,
    RotationTarget,
    RotationTargetConstraint,
    TranslationTarget,
    TranslationTargetConstraint,
)
from ._javamath import clamp as _clamp
from ._javamath import java_max as _java_max
from ._javamath import signum as _signum

__all__ = ["FollowPath", "RotationOverrideBehavior"]


# ---------------------------------------------------------------------------
# Free helpers
# ---------------------------------------------------------------------------

#: Shared epsilon for every segment-length degeneracy check.
_SEGMENT_EPSILON = 1e-6
#: Epsilon for t-ratio comparisons, to avoid floating-point edge jitter.
_TRATIO_EPSILON = 1e-9

#: Sentinel for "no active rotation target selected".
_NO_ACTIVE_ROTATION_INDEX = -1


def _to_radians(degrees: float) -> float:
    """``degrees * pi / 180``, spelled the way the C++ line spells it.

    Not ``math.radians``, which is ``degrees * (pi / 180)`` and so can differ in
    the last place. The golden trace's tolerance would absorb that; keeping the
    spelling identical means there is one less thing to have to reason about
    when a trace does fail.
    """
    return degrees * math.pi / 180.0


def _to_degrees(radians: float) -> float:
    return radians * 180.0 / math.pi


def _angle_modulus(radians: float) -> float:
    """Wraps to [-pi, pi).

    ``wpimath.angle_modulus`` is the binding onto ``wpi::math::AngleModulus``,
    which is the same algorithm as Java's ``MathUtil.angleModulus`` -- both are
    InputModulus with an int truncation -- so the branch behavior at plus or
    minus pi agrees. The golden trace checks that rather than trusting it.
    """
    return wpimath.angle_modulus(radians)


def _distance_between(a: Translation2d, b: Translation2d) -> float:
    return a.distance(b)


def _clamp_t_ratio(t_ratio: float) -> float:
    """Clamps a t_ratio into [0, 1]."""
    return max(0.0, min(1.0, t_ratio))


def _calculate_segment_projection_t(
    segment_start: Translation2d, segment_end: Translation2d, point: Translation2d
) -> float:
    """The clamped projection ratio of a point onto a segment.

    Note the epsilon is compared against a *squared* length here while every
    other degeneracy check in this file compares it against a length. That
    asymmetry is the Java line's, is arguably a latent bug, and is ported exactly
    as-is.
    """
    dx = segment_end.x - segment_start.x
    dy = segment_end.y - segment_start.y
    segment_length_squared = dx * dx + dy * dy
    if segment_length_squared < _SEGMENT_EPSILON:
        return 0.0

    dx_point = point.x - segment_start.x
    dy_point = point.y - segment_start.y
    t = (dx_point * dx + dy_point * dy) / segment_length_squared
    return max(0.0, min(1.0, t))


def _calculate_projected_point_on_segment(
    segment_start: Translation2d, segment_end: Translation2d, point: Translation2d
) -> Translation2d:
    t = _calculate_segment_projection_t(segment_start, segment_end, point)
    dx = segment_end.x - segment_start.x
    dy = segment_end.y - segment_start.y
    return Translation2d(segment_start.x + t * dx, segment_start.y + t * dy)


def _apply_minimum_magnitude(
    value: float,
    minimum_magnitude: float,
    maximum_magnitude: float,
    direction_when_zero: float,
    enabled: bool,
) -> float:
    """Raises a command output to a minimum magnitude, to overcome static friction.

    When the value is zero the sign comes from ``direction_when_zero``, and if
    that is zero too the fallback is positive. Both fallbacks matter: this is
    called with a controller output that can legitimately be exactly zero.
    """
    if not enabled or minimum_magnitude <= 0:
        return value

    bounded_minimum = (
        min(minimum_magnitude, maximum_magnitude)
        if maximum_magnitude > 0
        else minimum_magnitude
    )
    if abs(value) >= bounded_minimum:
        return value

    sign = _signum(value)
    if sign == 0.0:
        sign = _signum(direction_when_zero)
    if sign == 0.0:
        sign = 1.0
    return sign * bounded_minimum


def _default_should_flip_path() -> bool:
    """True when the driver station reports the red alliance."""
    return wpilib.MatchState.get_alliance() == wpilib.Alliance.RED


# ---------------------------------------------------------------------------
# Process-wide state
# ---------------------------------------------------------------------------


class RotationOverrideBehavior(enum.Enum):
    """How a rotation override interacts with BLine's normal rotation limits."""

    #: The supplied omega replaces the rotation PID output *before* BLine applies
    #: its rotational velocity and acceleration limits.
    RESPECT_CONSTRAINTS = 0
    #: BLine still rate-limits translation, but the supplied omega is restored
    #: after limiting, so the caller owns the final rotational command.
    BYPASS_CONSTRAINTS = 1


class _SharedState:
    """Every process-wide setting the Java line holds in a static field.

    One lock covers all of them, mirroring the C++ line. They are written at
    startup and read once or twice per tick, so there is nothing to gain from
    finer granularity.
    """

    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.timestamp_supplier: Optional[Callable[[], float]] = None
        self.pose_logging_consumer: Optional[Callable[[str, Pose2d], None]] = None
        self.translation_list_logging_consumer: Optional[
            Callable[[str, List[Translation2d]], None]
        ] = None
        self.double_logging_consumer: Optional[Callable[[str, float], None]] = None
        self.boolean_logging_consumer: Optional[Callable[[str, bool], None]] = None
        # Event trigger actions by key. A registered Command is kept alive by the
        # closure that schedules it, which is what Java gets from its collector
        # and what the C++ line has to arrange by hand.
        self.event_triggers: Dict[str, Callable[[], None]] = {}
        self.rotation_override_supplier: Optional[Callable[[], float]] = None
        self.rotation_override_behavior = RotationOverrideBehavior.BYPASS_CONSTRAINTS


_shared = _SharedState()


def _now() -> float:
    with _shared.lock:
        supplier = _shared.timestamp_supplier
    if supplier is not None:
        return supplier()
    return wpilib.Timer.get_timestamp()


def _log_double(key: str, value: float) -> None:
    with _shared.lock:
        consumer = _shared.double_logging_consumer
    if consumer is not None:
        consumer(key, value)


def _log_boolean(key: str, value: bool) -> None:
    with _shared.lock:
        consumer = _shared.boolean_logging_consumer
    if consumer is not None:
        consumer(key, value)


def _log_pose(key: str, value: Pose2d) -> None:
    with _shared.lock:
        consumer = _shared.pose_logging_consumer
    if consumer is not None:
        consumer(key, value)


def _log_translation_list(key: str, value: List[Translation2d]) -> None:
    with _shared.lock:
        consumer = _shared.translation_list_logging_consumer
    if consumer is not None:
        consumer(key, value)


# ---------------------------------------------------------------------------
# Small per-tick records
# ---------------------------------------------------------------------------


class _TranslationSegmentState(NamedTuple):
    """The tracked translation segment and the robot's progress along it."""

    start_translation_index: int
    end_translation_index: int
    start_translation: Translation2d
    end_translation: Translation2d
    segment_length: float
    segment_progress: float

    def is_degenerate(self) -> bool:
        return self.segment_length < _SEGMENT_EPSILON


class _RotationSegmentBounds(NamedTuple):
    """The translation segment a rotation target belongs to."""

    start_translation_index: int
    end_translation_index: int
    start_translation: Translation2d
    end_translation: Translation2d


class _RotationSelection(NamedTuple):
    """This cycle's rotation target, and the most recently completed one."""

    active_rotation_index: int
    previous_rotation_index: int


# ---------------------------------------------------------------------------
# FollowPath
# ---------------------------------------------------------------------------


class FollowPath(commands2.Command):
    """The path-tracking command, built from a :class:`Builder`.

    One instance follows one :class:`bline.Path`. Scheduling requires the drive
    subsystem the Builder was given, so two BLine paths cannot run at once on the
    same drivetrain.
    """

    class Builder:
        """Holds the robot-specific configuration and produces a command per path.

        Mutable and stateful, matching the Java line: a setting configured
        through a ``with_...`` method persists for every later :meth:`build`
        call until changed again.
        """

        def __init__(
            self,
            drive_subsystem: Optional[commands2.Subsystem],
            pose_supplier: Callable[[], Pose2d],
            robot_relative_speeds_supplier: Callable[[], ChassisVelocities],
            robot_relative_speeds_consumer: Callable[[ChassisVelocities], None],
            translation_controller: PIDController,
            rotation_controller: PIDController,
            cross_track_controller: PIDController,
        ) -> None:
            """
            :param drive_subsystem: Required by every built command.
            :param pose_supplier: The robot's field-relative pose.
            :param robot_relative_speeds_supplier: The robot's current chassis speeds.
            :param robot_relative_speeds_consumer: Receives the commanded chassis speeds.
            :param translation_controller: Drives remaining path distance to zero.
            :param rotation_controller: Drives holonomic heading to the rotation target.
            :param cross_track_controller: Drives deviation from the path line to zero.
            """
            self._drive_subsystem = drive_subsystem
            self._pose_supplier = pose_supplier
            self._robot_relative_speeds_supplier = robot_relative_speeds_supplier
            self._robot_relative_speeds_consumer = robot_relative_speeds_consumer
            self._translation_controller = translation_controller
            self._rotation_controller = rotation_controller
            self._cross_track_controller = cross_track_controller

            self._should_flip_path_supplier: Callable[[], bool] = lambda: False
            self._should_mirror_path_supplier: Callable[[], bool] = lambda: False
            self._pose_reset_consumer: Callable[[Pose2d], None] = lambda pose: None
            self._use_t_ratio_based_translation_handoffs = False

        def with_should_flip(
            self, should_flip_path_supplier: Callable[[], bool]
        ) -> "FollowPath.Builder":
            """Flips the path to the other alliance when the supplier returns True."""
            self._should_flip_path_supplier = should_flip_path_supplier
            return self

        def with_default_should_flip(self) -> "FollowPath.Builder":
            """Flips the path when the driver station reports the red alliance."""
            self._should_flip_path_supplier = _default_should_flip_path
            return self

        def with_should_mirror(
            self, should_mirror_path_supplier: Callable[[], bool]
        ) -> "FollowPath.Builder":
            """Mirrors the path across the field width when the supplier returns True."""
            self._should_mirror_path_supplier = should_mirror_path_supplier
            return self

        def with_pose_reset(
            self, pose_reset_consumer: Callable[[Pose2d], None]
        ) -> "FollowPath.Builder":
            """Resets the robot's pose estimate to the path's start pose on initialize.

            Persists for later :meth:`build` calls; pass a no-op to turn it back off.
            """
            self._pose_reset_consumer = pose_reset_consumer
            return self

        def with_t_ratio_based_translation_handoffs(
            self, enabled: bool
        ) -> "FollowPath.Builder":
            """Hands off translation targets on projected segment progress rather
            than raw distance, which is more robust at speed. Defaults to False."""
            self._use_t_ratio_based_translation_handoffs = enabled
            return self

        def build(self, path: Path) -> "FollowPath":
            """Builds a command for ``path``.

            Returns the command itself rather than the C++ line's ``CommandPtr``:
            Python commands are ordinary objects and the scheduler holds a
            reference like anything else.
            """
            return FollowPath(
                path,
                self._drive_subsystem,
                self._pose_supplier,
                self._robot_relative_speeds_supplier,
                self._robot_relative_speeds_consumer,
                self._should_flip_path_supplier,
                self._should_mirror_path_supplier,
                self._pose_reset_consumer,
                self._use_t_ratio_based_translation_handoffs,
                self._translation_controller,
                self._rotation_controller,
                self._cross_track_controller,
            )

    # -------------------------------------------------------------------------
    # Process-wide configuration
    #
    # Every one of these is a process-global in the Java and C++ lines too.
    # -------------------------------------------------------------------------

    @staticmethod
    def register_event_trigger(
        key: str, action: Union[Callable[[], None], commands2.Command]
    ) -> None:
        """Registers an action for the ``lib_key`` of an EventTrigger in a path.

        ``action`` is either a callable, which runs inline from :meth:`execute`
        when the trigger's ``t_ratio`` is reached and so must be quick and must
        not block, or a ``commands2.Command``, which is scheduled instead. The
        same command instance is scheduled each time the trigger fires; it is not
        proxied and is not cancelled when the path ends.

        The C++ line needs two overloads here and has to park the command's
        ownership for the life of the process. Python does not: the closure below
        keeps the command alive, which is what Java gets from its collector.
        """
        if isinstance(action, commands2.Command):
            command = action
            FollowPath.register_event_trigger(
                key, lambda: commands2.CommandScheduler.get_instance().schedule(command)
            )
            return

        if not key or action is None or not callable(action):
            _alerts.raise_alert(
                "followpath-invalid-event-registration",
                _Level.MEDIUM,
                f"FollowPath: Ignoring invalid event trigger registration for key '{key}'",
            )
            return
        with _shared.lock:
            _shared.event_triggers[key] = action

    @staticmethod
    def clear_event_triggers() -> None:
        """Forgets every registered event trigger."""
        with _shared.lock:
            _shared.event_triggers.clear()

    @staticmethod
    def override_rotation(
        supplier: Callable[[], float],
        behavior: RotationOverrideBehavior = RotationOverrideBehavior.BYPASS_CONSTRAINTS,
    ) -> None:
        """Overrides the rotational output of every FollowPath command.

        The supplier is called once per :meth:`execute` and returns omega in
        radians per second.
        """
        if supplier is None or not callable(supplier):
            raise ValueError("Rotation override supplier must not be null")
        with _shared.lock:
            _shared.rotation_override_behavior = behavior
            _shared.rotation_override_supplier = supplier

    @staticmethod
    def clear_rotation_override() -> None:
        """Restores normal path rotation control."""
        with _shared.lock:
            _shared.rotation_override_supplier = None
            _shared.rotation_override_behavior = (
                RotationOverrideBehavior.BYPASS_CONSTRAINTS
            )

    @staticmethod
    def set_pose_logging_consumer(
        consumer: Optional[Callable[[str, Pose2d], None]],
    ) -> None:
        """Logging hook for poses. Pass None to disable."""
        with _shared.lock:
            _shared.pose_logging_consumer = consumer

    @staticmethod
    def set_translation_list_logging_consumer(
        consumer: Optional[Callable[[str, List[Translation2d]], None]],
    ) -> None:
        """Logging hook for translation lists. Pass None to disable."""
        with _shared.lock:
            _shared.translation_list_logging_consumer = consumer

    @staticmethod
    def set_double_logging_consumer(
        consumer: Optional[Callable[[str, float], None]],
    ) -> None:
        """Logging hook for numeric values. Pass None to disable."""
        with _shared.lock:
            _shared.double_logging_consumer = consumer

    @staticmethod
    def set_boolean_logging_consumer(
        consumer: Optional[Callable[[str, bool], None]],
    ) -> None:
        """Logging hook for boolean values. Pass None to disable."""
        with _shared.lock:
            _shared.boolean_logging_consumer = consumer

    @staticmethod
    def set_timestamp_supplier(supplier: Optional[Callable[[], float]]) -> None:
        """Replaces the time source used to compute loop ``dt``.

        Passing None restores ``wpilib.Timer.get_timestamp``. This exists so a
        test can drive the command deterministically without HAL timing, which is
        what makes the golden-trace harness possible.
        """
        with _shared.lock:
            _shared.timestamp_supplier = supplier

    # -------------------------------------------------------------------------
    # Construction
    # -------------------------------------------------------------------------

    def __init__(
        self,
        path: Path,
        drive_subsystem: Optional[commands2.Subsystem],
        pose_supplier: Callable[[], Pose2d],
        robot_relative_speeds_supplier: Callable[[], ChassisVelocities],
        robot_relative_speeds_consumer: Callable[[ChassisVelocities], None],
        should_flip_path_supplier: Callable[[], bool],
        should_mirror_path_supplier: Callable[[], bool],
        pose_reset_consumer: Callable[[Pose2d], None],
        use_t_ratio_based_translation_handoffs: bool,
        translation_controller: PIDController,
        rotation_controller: PIDController,
        cross_track_controller: PIDController,
    ) -> None:
        """Private in the C++ line; use :class:`Builder` rather than calling this."""
        super().__init__()

        self._translation_controller = translation_controller
        self._rotation_controller = rotation_controller
        self._cross_track_controller = cross_track_controller

        self._path = path.copy()
        self._pose_supplier = pose_supplier
        self._robot_relative_speeds_supplier = robot_relative_speeds_supplier
        self._robot_relative_speeds_consumer = robot_relative_speeds_consumer
        self._should_flip_path_supplier = should_flip_path_supplier
        self._should_mirror_path_supplier = should_mirror_path_supplier
        self._pose_reset_consumer = pose_reset_consumer
        self._use_t_ratio_based_translation_handoffs = (
            use_t_ratio_based_translation_handoffs
        )

        self._rotation_element_index = _NO_ACTIVE_ROTATION_INDEX
        self._translation_element_index = 0
        self._event_trigger_element_index = 0

        self._last_speeds = ChassisVelocities()
        self._last_timestamp = 0.0
        self._path_init_start_pose = Pose2d()
        self._previous_rotation_element_target_rad = 0.0
        self._previous_rotation_element_index = 0
        # Deliberately not reset in initialize(), matching both other lines: it
        # holds the last target across runs until execute() assigns it.
        self._current_rotation_target_rad = Rotation2d()
        self._current_rotation_target_init_rad = 0.0
        self._path_elements_with_constraints: List[Tuple[object, object]] = []

        self._log_counter = 0
        self._robot_translations: List[Translation2d] = []
        self._cached_remaining_distance = 0.0
        self._fired_event_trigger_indices: set = set()
        self._fired_event_trigger_count = 0

        self._configure_controllers()
        if drive_subsystem is not None:
            self.add_requirements(drive_subsystem)

    def _configure_controllers(self) -> None:
        self._translation_controller.set_tolerance(
            self._path.get_end_translation_tolerance_meters()
        )
        self._rotation_controller.set_tolerance(
            _to_radians(self._path.get_end_rotation_tolerance_deg())
        )
        self._cross_track_controller.set_tolerance(
            self._path.get_end_translation_tolerance_meters()
        )
        self._rotation_controller.enable_continuous_input(-math.pi, math.pi)

    # -------------------------------------------------------------------------
    # Initialize
    # -------------------------------------------------------------------------

    def initialize(self) -> None:
        """Resolves the path against the current flip/mirror state and starts tracking."""
        if not self._path.is_valid():
            _alerts.raise_alert(
                "followpath-invalid-path",
                _Level.HIGH,
                "FollowPath: Path invalid - skipping initialization",
            )
            return

        if self._should_flip_path_supplier and self._should_flip_path_supplier():
            self._path.flip()
        if self._should_mirror_path_supplier and self._should_mirror_path_supplier():
            self._path.mirror()
        self._path_elements_with_constraints = (
            self._path.get_path_elements_with_constraints_no_waypoints()
        )

        if not self._path_elements_with_constraints:
            raise RuntimeError("Path must contain at least one element")

        # Resolve and apply the start pose once, so every segment-relative
        # calculation afterwards shares one origin.
        start_pose = self._path.get_start_pose(self._pose_supplier().rotation())
        if self._pose_reset_consumer:
            self._pose_reset_consumer(start_pose)

        self._rotation_element_index = _NO_ACTIVE_ROTATION_INDEX
        self._translation_element_index = 0
        self._event_trigger_element_index = 0
        self._fired_event_trigger_indices.clear()
        self._fired_event_trigger_count = 0
        self._last_timestamp = _now()
        self._path_init_start_pose = self._pose_supplier()
        self._last_speeds = self._robot_relative_speeds_supplier().to_field_relative(
            self._path_init_start_pose.rotation()
        )
        self._previous_rotation_element_target_rad = (
            self._path_init_start_pose.rotation().radians()
        )
        self._previous_rotation_element_index = -1
        self._current_rotation_target_init_rad = (
            self._path_init_start_pose.rotation().radians()
        )
        self._rotation_controller.reset()
        self._translation_controller.reset()
        self._configure_controllers()

        path_translations: List[Translation2d] = []
        self._robot_translations.clear()
        self._log_counter = 0
        for element, _constraint in self._path_elements_with_constraints:
            if isinstance(element, TranslationTarget):
                path_translations.append(element.translation)
        _log_boolean(
            "FollowPath/useTRatioBasedTranslationHandoffs",
            self._use_t_ratio_based_translation_handoffs,
        )
        _log_translation_list("FollowPath/pathTranslations", path_translations)

    # -------------------------------------------------------------------------
    # Execute
    # -------------------------------------------------------------------------

    def execute(self) -> None:  # noqa: C901 - a literal port of one long method
        """Advances one control tick and writes the commanded chassis speeds."""
        if not self._path.is_valid():
            _alerts.raise_alert(
                "followpath-invalid-path",
                _Level.HIGH,
                "FollowPath: Path invalid - skipping execution",
            )
            self._stop_commanded_motion()
            return

        now = _now()
        dt = now - self._last_timestamp
        self._last_timestamp = now
        _log_double("FollowPath/dtSeconds", dt)

        current_pose = self._pose_supplier()

        # Phase 1: verify the translation cursor before doing any control math.
        if self._translation_element_index >= len(self._path_elements_with_constraints):
            _alerts.raise_alert(
                "followpath-translation-index-out-of-bounds",
                _Level.HIGH,
                "FollowPath: Translation element index out of bounds",
            )
            self._stop_commanded_motion()
            return
        if not self._is_translation_target_at(self._translation_element_index):
            _alerts.raise_alert(
                "followpath-expected-translation-target",
                _Level.HIGH,
                "FollowPath: Expected TranslationTarget at index "
                f"{self._translation_element_index}",
            )
            self._stop_commanded_motion()
            return

        # Phase 2: advance translation targets, possibly several in one cycle.
        previous_translation_index = self._translation_element_index
        self._advance_translation_targets(current_pose)
        translation_handoff_occurred = (
            self._translation_element_index != previous_translation_index
        )
        _log_boolean(
            "FollowPath/translationHandoffOccurred", translation_handoff_occurred
        )
        if translation_handoff_occurred:
            _log_double(
                "FollowPath/translationHandoffFromIndex",
                float(previous_translation_index),
            )
            _log_double(
                "FollowPath/translationHandoffToIndex",
                float(self._translation_element_index),
            )
        if self._translation_element_index >= len(
            self._path_elements_with_constraints
        ) or not self._is_translation_target_at(self._translation_element_index):
            _alerts.raise_alert(
                "followpath-invalid-target-after-handoff",
                _Level.HIGH,
                "FollowPath: Invalid translation target after handoff at index "
                f"{self._translation_element_index}",
            )
            self._stop_commanded_motion()
            return

        current_segment = self._get_current_translation_segment_state(current_pose)
        _log_double(
            "FollowPath/currentSegmentLengthMeters", current_segment.segment_length
        )
        _log_double(
            "FollowPath/currentSegmentProgress", current_segment.segment_progress
        )
        _log_boolean(
            "FollowPath/currentSegmentDegenerate", current_segment.is_degenerate()
        )

        # Phase 3: choose this cycle's rotation target. When the current segment
        # has none, selection deliberately looks ahead to later segments.
        last_rotation_element_index = self._rotation_element_index
        rotation_selection = self._select_rotation_target(current_segment)
        self._rotation_element_index = (
            rotation_selection.active_rotation_index
            if rotation_selection.active_rotation_index >= 0
            else _NO_ACTIVE_ROTATION_INDEX
        )

        # Keep the interpolation anchor synced to the most recently completed target.
        if (
            rotation_selection.previous_rotation_index >= 0
            and rotation_selection.previous_rotation_index
            != self._previous_rotation_element_index
            and self._is_rotation_target_at(rotation_selection.previous_rotation_index)
        ):
            self._previous_rotation_element_target_rad = (
                self._path_elements_with_constraints[
                    rotation_selection.previous_rotation_index
                ][0]
                .rotation.radians()
            )
            self._previous_rotation_element_index = (
                rotation_selection.previous_rotation_index
            )
            self._current_rotation_target_init_rad = current_pose.rotation().radians()
        if last_rotation_element_index != self._rotation_element_index:
            _log_double(
                "FollowPath/rotationElementIndex", float(self._rotation_element_index)
            )
        _log_boolean(
            "FollowPath/rotationHasActiveTarget",
            rotation_selection.active_rotation_index >= 0,
        )
        _log_double(
            "FollowPath/rotationPreviousElementIndex",
            float(rotation_selection.previous_rotation_index),
        )

        # Event triggers share the segment and t-ratio semantics of rotation targets.
        self._process_event_triggers(current_pose)

        # Phase 4: the translational command vector.
        if self._is_translation_target_at(self._translation_element_index):
            target_translation = self._path_elements_with_constraints[
                self._translation_element_index
            ][0].translation
        else:
            target_translation = current_pose.translation()
        remaining_distance = self._calculate_remaining_path_distance()
        angle_to_target = math.atan2(
            target_translation.y - current_pose.translation().y,
            target_translation.x - current_pose.translation().x,
        )

        translation_constraint = self._path_elements_with_constraints[
            self._translation_element_index
        ][1]
        if not isinstance(translation_constraint, TranslationTargetConstraint):
            _alerts.raise_alert(
                "followpath-expected-translation-constraint",
                _Level.HIGH,
                "FollowPath: Expected TranslationTargetConstraint at index "
                f"{self._translation_element_index}",
            )
            self._stop_commanded_motion()
            return

        # Clamped so the translation controller cannot overpower the cross-track
        # controller during the later velocity and acceleration limiting phase.
        raw_translation_controller_output = -self._translation_controller.calculate(
            remaining_distance, 0
        )
        clamped_translation_controller_output = _clamp(
            raw_translation_controller_output,
            -translation_constraint.max_velocity_meters_per_sec,
            translation_constraint.max_velocity_meters_per_sec,
        )
        should_apply_translation_minimum = (
            remaining_distance > self._path.get_end_translation_tolerance_meters()
        )
        translation_controller_output = _apply_minimum_magnitude(
            clamped_translation_controller_output,
            translation_constraint.min_velocity_meters_per_sec,
            translation_constraint.max_velocity_meters_per_sec,
            remaining_distance,
            should_apply_translation_minimum,
        )
        translation_minimum_applied = (
            abs(translation_controller_output)
            > abs(clamped_translation_controller_output) + 1e-9
        )
        _log_double(
            "FollowPath/rawTranslationControllerOutput",
            raw_translation_controller_output,
        )
        _log_double(
            "FollowPath/clampedTranslationControllerOutput",
            clamped_translation_controller_output,
        )
        _log_double(
            "FollowPath/translationControllerOutput", translation_controller_output
        )
        _log_double(
            "FollowPath/minTranslationVelocityMetersPerSec",
            translation_constraint.min_velocity_meters_per_sec,
        )
        _log_double(
            "FollowPath/maxTranslationVelocityMetersPerSec",
            translation_constraint.max_velocity_meters_per_sec,
        )
        _log_boolean(
            "FollowPath/translationMinimumApplied", translation_minimum_applied
        )

        self._cached_remaining_distance = remaining_distance
        vx = translation_controller_output * math.cos(angle_to_target)
        vy = translation_controller_output * math.sin(angle_to_target)

        cross_track_error = self._calculate_cross_track_error()

        # Deliberately unclamped: teams tune this controller to be aggressive.
        cross_track_controller_output = -self._cross_track_controller.calculate(
            cross_track_error, 0
        )
        _log_double(
            "FollowPath/crossTrackControllerOutput", cross_track_controller_output
        )

        # Rotate the cross-track correction into the field frame and add it in.
        vx += cross_track_controller_output * math.cos(angle_to_target - math.pi / 2)
        vy += cross_track_controller_output * math.sin(angle_to_target - math.pi / 2)

        target_rotation_rad = 0.0
        rotation_constraint = RotationTargetConstraint(0.0, 0.0)

        # Phase 5: the rotational command setpoint.
        if rotation_selection.active_rotation_index >= 0 and self._is_rotation_target_at(
            rotation_selection.active_rotation_index
        ):
            active_index = rotation_selection.active_rotation_index
            current_rotation_target = self._path_elements_with_constraints[
                active_index
            ][0]

            rotation_constraint_slot = self._path_elements_with_constraints[
                active_index
            ][1]
            if not isinstance(rotation_constraint_slot, RotationTargetConstraint):
                _alerts.raise_alert(
                    "followpath-expected-rotation-constraint",
                    _Level.HIGH,
                    "FollowPath: Expected RotationTargetConstraint at index "
                    f"{self._rotation_element_index}",
                )
                self._stop_commanded_motion()
                return
            rotation_constraint = rotation_constraint_slot
            self._current_rotation_target_rad = current_rotation_target.rotation

            if current_rotation_target.profiled_rotation:
                if rotation_selection.previous_rotation_index < 0:
                    rotation_start = self._path_init_start_pose.translation()
                else:
                    rotation_start = self._calculate_rotation_target_translation(
                        rotation_selection.previous_rotation_index
                    )
                rotation_end = self._calculate_rotation_target_translation(
                    rotation_selection.active_rotation_index
                )
                rotation_segment_length = _distance_between(rotation_start, rotation_end)
                segment_progress = (
                    1.0
                    if rotation_segment_length < _SEGMENT_EPSILON
                    else _calculate_segment_projection_t(
                        rotation_start, rotation_end, current_pose.translation()
                    )
                )

                # Snap the rotation to complete inside the end-translation
                # tolerance, so a translation that stops early does not leave the
                # heading short.
                end_translation_tolerance = (
                    self._path.get_end_translation_tolerance_meters()
                )
                if (
                    rotation_segment_length > _SEGMENT_EPSILON
                    and end_translation_tolerance > 0
                ):
                    effective_tolerance = min(
                        end_translation_tolerance, rotation_segment_length
                    )
                    tolerance_threshold = 1.0 - (
                        effective_tolerance / rotation_segment_length
                    )
                    if segment_progress >= tolerance_threshold:
                        segment_progress = 1.0

                _log_double("FollowPath/segmentProgress", segment_progress)

                end_rotation = current_rotation_target.rotation.radians()
                # Normalized to [-pi, pi] so interpolation takes the shortest way round.
                rotation_difference = _angle_modulus(
                    end_rotation - self._previous_rotation_element_target_rad
                )
                target_rotation_rad = (
                    self._previous_rotation_element_target_rad
                    + segment_progress * rotation_difference
                )
            else:
                target_rotation_rad = _angle_modulus(
                    current_rotation_target.rotation.radians()
                )
        else:
            # No rotation targets remain: hold the most recently completed heading.
            target_rotation_rad = self._previous_rotation_element_target_rad
            self._current_rotation_target_rad = Rotation2d(target_rotation_rad)
            globals_ = self._path.get_default_global_constraints()
            rotation_constraint = RotationTargetConstraint(
                globals_.max_velocity_deg_per_sec,
                globals_.max_acceleration_deg_per_sec2,
            )

        target_rotation_rad = _angle_modulus(target_rotation_rad)
        rotation_pid_output = self._rotation_controller.calculate(
            current_pose.rotation().radians(), target_rotation_rad
        )
        rotation_error_rad = _angle_modulus(
            target_rotation_rad - current_pose.rotation().radians()
        )
        raw_omega = rotation_pid_output
        max_omega_rad_per_sec = _to_radians(rotation_constraint.max_velocity_deg_per_sec)
        min_omega_rad_per_sec = _to_radians(rotation_constraint.min_velocity_deg_per_sec)
        clamped_omega = _clamp(raw_omega, -max_omega_rad_per_sec, max_omega_rad_per_sec)
        should_apply_rotation_minimum = abs(rotation_error_rad) > _to_radians(
            self._path.get_end_rotation_tolerance_deg()
        )
        omega = _apply_minimum_magnitude(
            clamped_omega,
            min_omega_rad_per_sec,
            max_omega_rad_per_sec,
            rotation_error_rad,
            should_apply_rotation_minimum,
        )
        rotation_minimum_applied = abs(omega) > abs(clamped_omega) + 1e-9

        with _shared.lock:
            active_rotation_override_supplier = _shared.rotation_override_supplier
            active_rotation_override_behavior = _shared.rotation_override_behavior
        rotation_override_active = active_rotation_override_supplier is not None
        rotation_override_bypasses_constraints = (
            rotation_override_active
            and active_rotation_override_behavior
            == RotationOverrideBehavior.BYPASS_CONSTRAINTS
        )
        rotation_override_omega_rad_per_sec = 0.0
        if rotation_override_active:
            rotation_override_omega_rad_per_sec = active_rotation_override_supplier()
            omega = rotation_override_omega_rad_per_sec
            rotation_minimum_applied = False

        # Phase 6: velocity and acceleration limiting, then output.
        target_speeds = ChassisVelocities(vx, vy, omega)
        target_speeds = chassis_rate_limiter.limit(
            target_speeds,
            self._last_speeds,
            dt,
            translation_constraint.max_acceleration_meters_per_sec2,
            _to_radians(rotation_constraint.max_acceleration_deg_per_sec2),
            translation_constraint.max_velocity_meters_per_sec,
            _to_radians(rotation_constraint.max_velocity_deg_per_sec),
        )
        if rotation_override_bypasses_constraints:
            target_speeds = ChassisVelocities(
                target_speeds.vx, target_speeds.vy, rotation_override_omega_rad_per_sec
            )

        if self._robot_relative_speeds_consumer:
            self._robot_relative_speeds_consumer(
                target_speeds.to_robot_relative(current_pose.rotation())
            )

        self._last_speeds = target_speeds

        if self._log_counter % 3 == 0:
            self._robot_translations.append(current_pose.translation())

            # Bound memory: keep the most recent points only.
            if len(self._robot_translations) > 300:
                del self._robot_translations[: len(self._robot_translations) - 250]

            _log_translation_list(
                "FollowPath/robotTranslations", self._robot_translations
            )
        self._log_counter += 1

        _log_double(
            "FollowPath/remainingPathDistanceMeters", self._cached_remaining_distance
        )
        _log_double(
            "FollowPath/translationElementIndex", float(self._translation_element_index)
        )
        _log_double(
            "FollowPath/rotationElementIndex", float(self._rotation_element_index)
        )
        _log_double("FollowPath/targetRotationDeg", _to_degrees(target_rotation_rad))
        _log_double("FollowPath/rawRotationControllerOutput", raw_omega)
        _log_double("FollowPath/clampedRotationControllerOutput", clamped_omega)
        _log_double("FollowPath/rotationControllerOutput", omega)
        _log_double("FollowPath/rotationPidOutputRadPerSec", rotation_pid_output)
        _log_boolean("FollowPath/rotationOverrideActive", rotation_override_active)
        _log_boolean(
            "FollowPath/rotationOverrideBypassesConstraints",
            rotation_override_bypasses_constraints,
        )
        _log_double(
            "FollowPath/rotationOverrideOmegaRadPerSec",
            rotation_override_omega_rad_per_sec,
        )
        _log_double("FollowPath/outputOmegaRadPerSec", target_speeds.omega)
        _log_double(
            "FollowPath/minRotationVelocityDegPerSec",
            rotation_constraint.min_velocity_deg_per_sec,
        )
        _log_double(
            "FollowPath/maxRotationVelocityDegPerSec",
            rotation_constraint.max_velocity_deg_per_sec,
        )
        _log_boolean("FollowPath/rotationMinimumApplied", rotation_minimum_applied)
        _log_double(
            "FollowPath/rotationErrorDeg",
            _to_degrees(
                (self._current_rotation_target_rad - current_pose.rotation()).radians()
            ),
        )
        _log_double(
            "FollowPath/currentRotationTargetInitRad",
            self._current_rotation_target_init_rad,
        )
        _log_double(
            "FollowPath/eventTriggerElementIndex",
            float(self._event_trigger_element_index),
        )
        _log_double(
            "FollowPath/eventTriggersFiredCount", float(self._fired_event_trigger_count)
        )

    # -------------------------------------------------------------------------
    # Traversal helpers
    # -------------------------------------------------------------------------

    def _stop_commanded_motion(self) -> None:
        zero_speeds = ChassisVelocities()
        if self._robot_relative_speeds_consumer:
            self._robot_relative_speeds_consumer(zero_speeds)
        self._last_speeds = zero_speeds

    def _is_translation_target_at(self, index: int) -> bool:
        return 0 <= index < len(self._path_elements_with_constraints) and isinstance(
            self._path_elements_with_constraints[index][0], TranslationTarget
        )

    def _is_rotation_target_at(self, index: int) -> bool:
        return 0 <= index < len(self._path_elements_with_constraints) and isinstance(
            self._path_elements_with_constraints[index][0], RotationTarget
        )

    def _find_next_translation_target_index(self, start_index: int) -> int:
        for i in range(
            max(start_index, 0), len(self._path_elements_with_constraints)
        ):
            if self._is_translation_target_at(i):
                return i
        return -1

    def _find_previous_translation_target_index(self, start_index: int) -> int:
        for i in range(
            min(start_index, len(self._path_elements_with_constraints) - 1), -1, -1
        ):
            if self._is_translation_target_at(i):
                return i
        return -1

    def _get_translation_at_index(self, translation_index: int) -> Translation2d:
        if self._is_translation_target_at(translation_index):
            return self._path_elements_with_constraints[translation_index][0].translation
        return self._path_init_start_pose.translation()

    def _advance_translation_targets(self, current_pose: Pose2d) -> None:
        # Deliberately drains through several targets in one cycle, which avoids
        # a one-cycle stall on a chain of tiny or degenerate segments.
        while True:
            if not self._is_translation_target_at(self._translation_element_index):
                return

            next_translation_index = self._find_next_translation_target_index(
                self._translation_element_index + 1
            )
            if next_translation_index < 0:
                return

            current_translation_target = self._path_elements_with_constraints[
                self._translation_element_index
            ][0]
            handoff_radius = current_translation_target.intermediate_handoff_radius_meters
            if handoff_radius is None:
                handoff_radius = (
                    self._path.get_default_global_constraints().intermediate_handoff_radius_meters
                )

            current_segment = self._get_current_translation_segment_state(current_pose)
            if not self._should_handoff_translation_target(
                current_pose, current_translation_target, current_segment, handoff_radius
            ):
                return

            self._translation_element_index = next_translation_index

    def _should_handoff_translation_target(
        self,
        current_pose: Pose2d,
        current_translation_target: TranslationTarget,
        current_segment: _TranslationSegmentState,
        handoff_radius: float,
    ) -> bool:
        distance_to_target = _distance_between(
            current_pose.translation(), current_translation_target.translation
        )

        # A degenerate segment always hands off, or a zero-length segment deadlocks.
        if current_segment.is_degenerate():
            return True

        if not self._use_t_ratio_based_translation_handoffs:
            return distance_to_target <= handoff_radius

        handoff_threshold = 1.0 - (handoff_radius / current_segment.segment_length)
        handoff_threshold = max(0.0, min(1.0, handoff_threshold))
        return (
            current_segment.segment_progress >= handoff_threshold
            or distance_to_target <= handoff_radius
        )

    def _get_current_translation_segment_state(
        self, current_pose: Pose2d
    ) -> _TranslationSegmentState:
        if not self._is_translation_target_at(self._translation_element_index):
            # An invalid cursor yields a degenerate segment at the robot, so
            # every caller can take one error path.
            current_translation = current_pose.translation()
            return _TranslationSegmentState(
                -1,
                self._translation_element_index,
                current_translation,
                current_translation,
                0.0,
                1.0,
            )

        start_translation_index = self._find_previous_translation_target_index(
            self._translation_element_index - 1
        )
        start_translation = (
            self._get_translation_at_index(start_translation_index)
            if start_translation_index >= 0
            else self._path_init_start_pose.translation()
        )
        end_translation = self._get_translation_at_index(
            self._translation_element_index
        )
        segment_length = _distance_between(start_translation, end_translation)
        segment_progress = (
            1.0
            if segment_length < _SEGMENT_EPSILON
            else _calculate_segment_projection_t(
                start_translation, end_translation, current_pose.translation()
            )
        )

        return _TranslationSegmentState(
            start_translation_index,
            self._translation_element_index,
            start_translation,
            end_translation,
            segment_length,
            segment_progress,
        )

    def _select_rotation_target(
        self, current_segment: _TranslationSegmentState
    ) -> _RotationSelection:
        # Selection rule:
        #   1. Candidates on the current segment are chosen by segment progress.
        #   2. On a degenerate segment, the highest t_ratio candidate wins.
        #   3. With no candidate on the current segment, look ahead to later ones.
        previous_rotation_index = -1
        active_rotation_index = -1
        max_t_ratio_on_current_segment = self._get_max_t_ratio_on_segment(
            current_segment.end_translation_index
        )

        for i in range(len(self._path_elements_with_constraints)):
            if not self._is_rotation_target_at(i):
                continue

            bounds = self._get_rotation_segment_bounds(i)
            if bounds is None:
                previous_rotation_index = i
                continue

            if bounds.end_translation_index < current_segment.end_translation_index:
                previous_rotation_index = i
                continue

            if bounds.end_translation_index > current_segment.end_translation_index:
                active_rotation_index = i
                break

            rotation_target = self._path_elements_with_constraints[i][0]
            target_t_ratio = _clamp_t_ratio(rotation_target.t_ratio)
            if current_segment.is_degenerate():
                if target_t_ratio + _TRATIO_EPSILON < max_t_ratio_on_current_segment:
                    previous_rotation_index = i
                    continue
                active_rotation_index = i
                break

            if target_t_ratio <= current_segment.segment_progress + _TRATIO_EPSILON:
                previous_rotation_index = i
                continue

            active_rotation_index = i
            break

        return _RotationSelection(active_rotation_index, previous_rotation_index)

    def _get_max_t_ratio_on_segment(self, segment_end_translation_index: int) -> float:
        max_t_ratio = -math.inf
        for i in range(len(self._path_elements_with_constraints)):
            if not self._is_rotation_target_at(i):
                continue
            bounds = self._get_rotation_segment_bounds(i)
            if (
                bounds is None
                or bounds.end_translation_index != segment_end_translation_index
            ):
                continue
            clamped_t_ratio = _clamp_t_ratio(
                self._path_elements_with_constraints[i][0].t_ratio
            )
            max_t_ratio = _java_max(max_t_ratio, clamped_t_ratio)
        return max_t_ratio

    def _get_rotation_segment_bounds(
        self, rotation_index: int
    ) -> Optional[_RotationSegmentBounds]:
        if not self._is_rotation_target_at(rotation_index):
            return None

        start_translation_index = self._find_previous_translation_target_index(
            rotation_index - 1
        )
        end_translation_index = self._find_next_translation_target_index(
            rotation_index + 1
        )
        if end_translation_index < 0:
            return None

        start_translation = (
            self._get_translation_at_index(start_translation_index)
            if start_translation_index >= 0
            else self._path_init_start_pose.translation()
        )
        end_translation = self._get_translation_at_index(end_translation_index)
        return _RotationSegmentBounds(
            start_translation_index,
            end_translation_index,
            start_translation,
            end_translation,
        )

    def _calculate_rotation_target_translation(self, index: int) -> Translation2d:
        if not self._is_rotation_target_at(index):
            _alerts.raise_alert(
                "followpath-invalid-rotation-index",
                _Level.MEDIUM,
                f"FollowPath: Invalid rotation target index: {index}",
            )
            return Translation2d()

        bounds = self._get_rotation_segment_bounds(index)
        if bounds is None:
            _alerts.raise_alert(
                "followpath-missing-rotation-bounds",
                _Level.MEDIUM,
                "FollowPath: Missing translation bounds for rotation target at "
                f"index {index}",
            )
            return Translation2d()

        rotation_target = self._path_elements_with_constraints[index][0]
        t_ratio = _clamp_t_ratio(rotation_target.t_ratio)
        point_on_segment = Translation2d(
            bounds.start_translation.x
            + (bounds.end_translation.x - bounds.start_translation.x) * t_ratio,
            bounds.start_translation.y
            + (bounds.end_translation.y - bounds.start_translation.y) * t_ratio,
        )
        _log_pose(
            "FollowPath/rotationTargetPose",
            Pose2d(point_on_segment, rotation_target.rotation),
        )
        return point_on_segment

    def _calculate_remaining_path_distance(self) -> float:
        # Reads the pose supplier again rather than taking the tick's pose as an
        # argument. That is Java's call count and it is preserved: a supplier
        # backed by a live pose estimator can return a different answer here.
        previous_translation = self._pose_supplier().translation()
        remaining_distance = 0
        for i in range(
            self._translation_element_index, len(self._path_elements_with_constraints)
        ):
            if self._is_translation_target_at(i):
                translation = self._path_elements_with_constraints[i][0].translation
                remaining_distance += _distance_between(
                    previous_translation, translation
                )
                previous_translation = translation
        return remaining_distance

    def _calculate_cross_track_error(self) -> float:
        target_translation = self._path_elements_with_constraints[
            self._translation_element_index
        ][0].translation
        prev_translation = self._get_current_translation_segment_start()

        current_pose = self._pose_supplier()
        robot_position = current_pose.translation()

        closest_point = _calculate_projected_point_on_segment(
            prev_translation, target_translation, robot_position
        )

        path_vector_x = target_translation.x - prev_translation.x
        path_vector_y = target_translation.y - prev_translation.y
        robot_vector_x = robot_position.x - prev_translation.x
        robot_vector_y = robot_position.y - prev_translation.y

        # Cross product decides which side: positive is left, negative is right.
        cross_product = (
            path_vector_x * robot_vector_y - path_vector_y * robot_vector_x
        )

        signed_error = _distance_between(robot_position, closest_point)
        if cross_product < 0:
            signed_error = -signed_error

        _log_pose(
            "FollowPath/closestPoint", Pose2d(closest_point, current_pose.rotation())
        )
        _log_double("FollowPath/crossTrackError", signed_error)

        return signed_error

    def _get_current_translation_segment_start(self) -> Translation2d:
        previous_translation_index = self._find_previous_translation_target_index(
            self._translation_element_index - 1
        )
        return (
            self._get_translation_at_index(previous_translation_index)
            if previous_translation_index >= 0
            else self._path_init_start_pose.translation()
        )

    # -------------------------------------------------------------------------
    # Event triggers
    # -------------------------------------------------------------------------

    def _process_event_triggers(self, current_pose: Pose2d) -> None:
        while self._event_trigger_element_index < len(
            self._path_elements_with_constraints
        ):
            element = self._path_elements_with_constraints[
                self._event_trigger_element_index
            ][0]
            if not isinstance(element, EventTrigger):
                self._event_trigger_element_index += 1
                continue
            if self._event_trigger_element_index in self._fired_event_trigger_indices:
                self._event_trigger_element_index += 1
                continue
            if not self._is_event_trigger_t_ratio_reached(
                self._event_trigger_element_index, current_pose
            ):
                break

            with _shared.lock:
                action = _shared.event_triggers.get(element.lib_key)
            if action is not None:
                # Invoked outside the lock: the action is arbitrary user code and
                # may register triggers or schedule commands of its own.
                action()
            else:
                _alerts.raise_alert(
                    "followpath-unregistered-event-trigger",
                    _Level.MEDIUM,
                    f"FollowPath: Unregistered event trigger key: {element.lib_key}",
                )
            self._fired_event_trigger_indices.add(self._event_trigger_element_index)
            self._fired_event_trigger_count += 1
            self._event_trigger_element_index += 1

    def _is_event_trigger_t_ratio_reached(
        self, event_index: int, current_pose: Pose2d
    ) -> bool:
        if event_index >= len(self._path_elements_with_constraints) or not isinstance(
            self._path_elements_with_constraints[event_index][0], EventTrigger
        ):
            return False
        if self._is_event_trigger_next_segment(event_index):
            return False
        if self._is_event_trigger_previous_segment(event_index):
            return True

        translation_a = None
        translation_b = None
        for i in range(event_index - 1, -1, -1):
            if self._is_translation_target_at(i):
                translation_a = self._path_elements_with_constraints[i][0].translation
                break
        for i in range(event_index + 1, len(self._path_elements_with_constraints)):
            if self._is_translation_target_at(i):
                translation_b = self._path_elements_with_constraints[i][0].translation
                break
        if translation_a is None or translation_b is None:
            _alerts.raise_alert(
                "followpath-missing-event-bounds",
                _Level.MEDIUM,
                "FollowPath: Missing translation bounds for event trigger at "
                f"index {event_index}",
            )
            return False

        segment_length = _distance_between(translation_a, translation_b)
        if segment_length < _SEGMENT_EPSILON:
            return True

        segment_progress = _calculate_segment_projection_t(
            translation_a, translation_b, current_pose.translation()
        )

        target_t_ratio = self._path_elements_with_constraints[event_index][0].t_ratio
        return segment_progress >= target_t_ratio

    def _is_event_trigger_previous_segment(self, event_index: int) -> bool:
        if event_index > self._translation_element_index:
            return False
        for i in range(event_index, self._translation_element_index):
            if self._is_translation_target_at(i):
                return True
        return False

    def _is_event_trigger_next_segment(self, event_index: int) -> bool:
        return event_index > self._translation_element_index

    # -------------------------------------------------------------------------
    # Completion
    # -------------------------------------------------------------------------

    def is_finished(self) -> bool:
        """True once the final element is within the end tolerances."""
        if not self._path.is_valid():
            _alerts.raise_alert(
                "followpath-invalid-path",
                _Level.HIGH,
                "FollowPath: Path invalid - finishing early",
            )
            return True

        # Completion needs both traversals to be on their final targets.
        is_last_rotation_element = (
            self._rotation_element_index == _NO_ACTIVE_ROTATION_INDEX
        )
        if not is_last_rotation_element:
            is_last_rotation_element = True
            for i in range(
                self._rotation_element_index + 1,
                len(self._path_elements_with_constraints),
            ):
                if self._is_rotation_target_at(i):
                    is_last_rotation_element = False
                    break
        is_last_translation_element = True
        for i in range(
            self._translation_element_index + 1,
            len(self._path_elements_with_constraints),
        ):
            if self._is_translation_target_at(i):
                is_last_translation_element = False
                break
        translation_at_setpoint = self._translation_controller.at_setpoint()
        rotation_at_setpoint = abs(
            (
                self._current_rotation_target_rad - self._pose_supplier().rotation()
            ).radians()
        ) < _to_radians(self._path.get_end_rotation_tolerance_deg())
        finished = (
            is_last_rotation_element
            and is_last_translation_element
            and translation_at_setpoint
            and rotation_at_setpoint
        )

        _log_boolean("FollowPath/finished", finished)
        _log_boolean("FollowPath/finishedIsLastRotationElement", is_last_rotation_element)
        _log_boolean(
            "FollowPath/finishedIsLastTranslationElement", is_last_translation_element
        )
        _log_boolean("FollowPath/finishedTranslationAtSetpoint", translation_at_setpoint)
        _log_boolean("FollowPath/finishedRotationAtSetpoint", rotation_at_setpoint)
        return finished

    def end(self, interrupted: bool) -> None:
        """Commands zero speeds, whether the path finished or was interrupted."""
        self._stop_commanded_motion()

    # -------------------------------------------------------------------------
    # Introspection
    # -------------------------------------------------------------------------

    def get_current_rotation_element_index(self) -> int:
        """The rotation target currently being tracked, or -1 when none remains.

        Indices count waypoint halves and standalone targets together, over the
        expanded element list.
        """
        return self._rotation_element_index

    def get_current_translation_element_index(self) -> int:
        """The translation target currently being tracked.

        .. seealso:: :meth:`get_current_rotation_element_index`
        """
        return self._translation_element_index

    def get_remaining_path_distance_meters(self) -> float:
        """Remaining path distance in meters, on the same basis the translation
        controller uses. Zero when the command is not in a valid traversal state."""
        if (
            not self._path.is_valid()
            or not self._path_elements_with_constraints
            or not self._is_translation_target_at(self._translation_element_index)
        ):
            return 0.0
        return self._calculate_remaining_path_distance()
