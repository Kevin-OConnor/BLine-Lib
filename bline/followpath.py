"""Point-to-point following through RobotPy's commands2.

The Python line of ``bline.commands.FollowPathV2``.

**This is a thin adapter, not a port.** Upstream split the tracking engine away
from the command frameworks, so everything that decides motion lives in
``bline.following.FollowerSession`` -- which is the C++ code, wrapped. This
module only wires that engine to a ``commands2.Command`` and owns the event
queue, because RobotPy's commands2 is pure Python and has no C++ library for
the C++ adapter to link against.

That is a large change from the previous season's bindings, which had to
re-implement the whole 1,400-line loop in Python and keep it honest against the
golden traces by hand. The loop is now shared with the C++ line, so the traces
pin one implementation rather than two.

::

    builder = bline.FollowPath.Builder(
        drive,                                     # the subsystem to require
        bline.following.DriveType.SWERVE,
        drive.get_pose,
        drive.reset_pose,
        drive.get_robot_relative_speeds,
        drive.drive_robot_relative,
        PIDController(5.0, 0.0, 0.0),              # translation
        PIDController(3.0, 0.0, 0.0),              # rotation
        PIDController(2.0, 0.0, 0.0),              # cross-track
    )
    builder.with_default_should_flip()

    auto_command = builder.build(bline.Path("myPath"))
"""

from __future__ import annotations

import logging
from collections import deque
from typing import Callable, Deque, Dict, List, Optional, Union

import commands2
from wpimath import ChassisVelocities, PIDController, Pose2d

from ._bline import Path
from ._bline.following import DriveType, FollowerSession

__all__ = ["FollowPath", "RotationOverrideBehavior"]

_logger = logging.getLogger(__name__)

#: Re-exported so callers need not reach into the extension module for it.
RotationOverrideBehavior = FollowerSession.RotationOverrideBehavior


class _Execution:
    """One run's handle. Cancelling drops only that run's queued events."""

    __slots__ = ("cancelled",)

    def __init__(self) -> None:
        self.cancelled = False


class _PendingEvents:
    """The scheduler-thread queue that dispatches reached events.

    The Python line of ``bline.commands.PendingEvents``. Dispatch happens
    outside the follower, so an action is free to schedule or cancel commands --
    including the path command itself -- without re-entering the tracking loop.
    """

    def __init__(self) -> None:
        self._registry: Dict[str, Callable[[], None]] = {}
        self._pending: Deque[tuple[_Execution, Callable[[], None]]] = deque()
        self._clear_generation = 0

    def begin(self) -> FollowerSession.EventRun:
        execution = _Execution()
        return FollowerSession.EventRun(
            enqueue=lambda key: self._enqueue(execution, key),
            cancel=lambda: self._cancel(execution),
        )

    def register(self, key: str, action: Callable[[], None]) -> None:
        if not key or not key.strip() or action is None or not callable(action):
            _logger.warning("FollowPath: Ignoring invalid event trigger registration")
            return
        self._registry[key] = action

    def clear(self) -> None:
        self._pending.clear()
        self._clear_generation += 1

    def clear_registry(self) -> None:
        self._registry.clear()
        self.clear()

    def dispatch(self) -> None:
        # Snapshot the batch: callbacks may enqueue more events, which belong to
        # the next poll rather than this one.
        generation = self._clear_generation
        batch = list(self._pending)
        self._pending.clear()
        for owner, action in batch:
            # A cleanup action may clear events during this poll, including this
            # detached batch.
            if generation != self._clear_generation:
                break
            if owner.cancelled:
                continue
            try:
                action()
            except Exception:  # noqa: BLE001 - one bad action must not stop the rest
                _logger.exception("FollowPath: Event trigger failed")

    def _enqueue(self, owner: _Execution, key: str) -> None:
        action = self._registry.get(key)
        if action is None:
            _logger.warning("FollowPath: Unregistered event trigger key: %s", key)
            return
        if not owner.cancelled:
            self._pending.append((owner, action))

    def _cancel(self, owner: _Execution) -> None:
        owner.cancelled = True
        self._pending = deque(
            entry for entry in self._pending if entry[0] is not owner
        )


class _EventPump(commands2.Subsystem):
    """Drives the queue from the scheduler, every cycle.

    A subsystem rather than a button loop binding: robot code can replace the
    default button loop, and event dispatch has to continue regardless of what
    it does with its controls.
    """

    def __init__(self, events: _PendingEvents) -> None:
        super().__init__()
        self._events = events

    def periodic(self) -> None:
        self._events.dispatch()


_events = _PendingEvents()
_pump: Optional[_EventPump] = None


def _ensure_pump() -> _PendingEvents:
    # Registered on first use rather than at import, so merely importing bline
    # does not touch the scheduler.
    global _pump
    if _pump is None:
        _pump = _EventPump(_events)
        commands2.CommandScheduler.get_instance().register_subsystem(_pump)
    return _events


class FollowPath(commands2.Command):
    """The path-tracking command. Build it with :class:`FollowPath.Builder`."""

    RotationOverrideBehavior = RotationOverrideBehavior

    class Builder:
        """Holds the robot wiring once and produces a command per path.

        Mutable and stateful, matching the other lines: a setting configured
        through a ``with_...`` method persists for every later :meth:`build`.
        """

        def __init__(
            self,
            drive_subsystem: Optional[commands2.Subsystem],
            drive_type: DriveType,
            pose_supplier: Callable[[], Pose2d],
            pose_reset_consumer: Callable[[Pose2d], None],
            robot_relative_speeds_supplier: Callable[[], ChassisVelocities],
            robot_relative_speeds_consumer: Callable[[ChassisVelocities], None],
            translation_controller: PIDController,
            rotation_controller: PIDController,
            cross_track_controller: PIDController,
        ) -> None:
            self._drive_subsystem = drive_subsystem
            self._config = FollowerSession.Config(
                drive_type=drive_type,
                pose=pose_supplier,
                reset_pose=pose_reset_consumer,
                measured_velocity=robot_relative_speeds_supplier,
                output=robot_relative_speeds_consumer,
                translation=translation_controller,
                rotation=rotation_controller,
                cross_track=cross_track_controller,
            )
            self._should_flip: Callable[[], bool] = lambda: False

        def with_should_flip(
            self, should_flip: Callable[[], bool]
        ) -> "FollowPath.Builder":
            """Flips the path when the supplier returns True, once per execution."""
            if should_flip is None or not callable(should_flip):
                raise TypeError("should_flip must be callable")
            self._should_flip = should_flip
            return self

        def with_default_should_flip(self) -> "FollowPath.Builder":
            """Flips for the red alliance; an unknown alliance means unflipped."""
            return self.with_should_flip(FollowerSession.red_alliance)

        def build(self, path: Path) -> "FollowPath":
            """Builds a command for ``path``. Later builder changes do not affect it."""
            events = _ensure_pump()
            return FollowPath(
                self._drive_subsystem,
                FollowerSession(path, self._config, self._should_flip, events.begin),
            )

    # -------------------------------------------------------------------------
    # Process-wide event registry
    # -------------------------------------------------------------------------

    @staticmethod
    def register_event_trigger(
        key: str, action: Union[Callable[[], None], commands2.Command]
    ) -> None:
        """Registers what an EventTrigger's ``lib_key`` should do.

        ``action`` is either a callable, which runs on the scheduler's next
        cycle, or a ``commands2.Command``, which is scheduled instead. The same
        command instance is scheduled each time; completing the path does not
        cancel it.
        """
        events = _ensure_pump()
        if isinstance(action, commands2.Command):
            command = action
            events.register(
                key,
                lambda: commands2.CommandScheduler.get_instance().schedule(command),
            )
            return
        events.register(key, action)

    @staticmethod
    def clear_pending_event_triggers() -> None:
        """Drops queued events without cancelling already scheduled commands."""
        _events.clear()

    @staticmethod
    def clear_event_triggers() -> None:
        """Forgets every registered trigger and drops anything queued."""
        _events.clear_registry()

    # -------------------------------------------------------------------------
    # Process-wide follower configuration, delegated to the engine
    # -------------------------------------------------------------------------

    @staticmethod
    def override_rotation(
        supplier: Callable[[], float],
        behavior: RotationOverrideBehavior = RotationOverrideBehavior.BYPASS_CONSTRAINTS,
    ) -> None:
        """Overrides the rotational output of every running follower."""
        FollowerSession.override_rotation(supplier, behavior)

    @staticmethod
    def clear_rotation_override() -> None:
        FollowerSession.clear_rotation_override()

    @staticmethod
    def set_timestamp_supplier(supplier: Optional[Callable[[], float]]) -> None:
        """Replaces the time source used to compute loop ``dt``.

        None restores the FPGA timestamp. This is what lets a test drive the
        follower deterministically with no HAL.
        """
        FollowerSession.set_timestamp_supplier(supplier)

    @staticmethod
    def set_pose_logging_consumer(consumer) -> None:
        FollowerSession.set_pose_logging_consumer(consumer)

    @staticmethod
    def set_translation_list_logging_consumer(consumer) -> None:
        FollowerSession.set_translation_list_logging_consumer(consumer)

    @staticmethod
    def set_double_logging_consumer(consumer) -> None:
        FollowerSession.set_double_logging_consumer(consumer)

    @staticmethod
    def set_boolean_logging_consumer(consumer) -> None:
        FollowerSession.set_boolean_logging_consumer(consumer)

    # -------------------------------------------------------------------------
    # Command
    # -------------------------------------------------------------------------

    def __init__(
        self,
        drive_subsystem: Optional[commands2.Subsystem],
        follower: FollowerSession,
    ) -> None:
        """Private in the other lines; use :class:`Builder`."""
        super().__init__()
        self._follower = follower
        if drive_subsystem is not None:
            self.add_requirements(drive_subsystem)

    def with_pose_reset(self) -> "FollowPath":
        """Resets the pose to the authored start on every execution."""
        self._follower.with_pose_reset()
        return self

    def with_should_flip(self, should_flip: Callable[[], bool]) -> "FollowPath":
        """Overrides only this command's flip policy."""
        self._follower.with_should_flip(should_flip)
        return self

    def with_should_mirror(self, should_mirror: Callable[[], bool]) -> "FollowPath":
        """Sets only this command's reflection policy."""
        self._follower.with_should_mirror(should_mirror)
        return self

    def with_tank_drive_direction(self, direction) -> "FollowPath":
        """Overrides this command's tank travel direction."""
        self._follower.with_tank_drive_direction(direction)
        return self

    def get_current_rotation_element_index(self) -> int:
        return self._follower.get_current_rotation_element_index()

    def get_current_translation_element_index(self) -> int:
        return self._follower.get_current_translation_element_index()

    def get_remaining_path_distance_meters(self) -> float:
        return self._follower.get_remaining_path_distance_meters()

    def initialize(self) -> None:
        # end(True) on a fault, so a half-initialized run releases its events
        # and stops the drivetrain rather than leaving both latched.
        try:
            self._follower.initialize()
        except BaseException:
            self._follower.end(True)
            raise

    def execute(self) -> None:
        try:
            self._follower.execute()
        except BaseException:
            self._follower.end(True)
            raise

    def is_finished(self) -> bool:
        return self._follower.is_finished()

    def end(self, interrupted: bool) -> None:
        self._follower.end(interrupted)
