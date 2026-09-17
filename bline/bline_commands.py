"""Command composition helpers that proxy their children before delegating.

The Python line of ``frc.robot.lib.BLine.BLineCommands``. Each of these mirrors a
``commands2.cmd`` factory, wrapping every child in ``as_proxy()`` first. That
keeps the returned composition from holding its children's requirements for its
whole lifetime, while still letting the scheduler claim each child's
requirements normally when that child actually runs.

It matters when a path carries event triggers::

    from bline import bline_commands as bc

    auto_command = bc.sequence(
        shooter.shoot().with_timeout(2.0),
        pathing.follow_path("intakethroughdepot"),
        shooter.shoot(),
    )

A path's event command can require a subsystem that the surrounding sequence
also uses, without the sequence being cancelled out from under it. Real conflicts
still exist: two *scheduled* commands requiring the same subsystem at the same
time are resolved by the scheduler as usual.

This is Python for the same reason :class:`bline.FollowPath` is; see
README-python.md. It is thinner than either of the other two lines, because
``commands2.cmd``'s factories are variadic and ``as_proxy()`` is a method on
every command, so there is no array to build and no move semantics to arrange.
"""

from typing import Callable, Dict, Hashable, Iterable, List

import commands2
from commands2 import Command

__all__ = [
    "proxy_all",
    "either",
    "select",
    "defer",
    "deferred_proxy",
    "sequence",
    "repeating_sequence",
    "parallel",
    "race",
    "deadline",
]


def _proxy(command: Command, what: str = "command") -> Command:
    """``command.as_proxy()``, with Java's null check.

    The Java line runs every child through ``Objects.requireNonNull(command,
    "command")`` first. Without the equivalent, a None child would surface as
    ``AttributeError: 'NoneType' object has no attribute 'as_proxy'`` from
    somewhere inside a list comprehension, which says nothing about which
    argument was wrong.
    """
    if command is None:
        raise TypeError(f"{what} must not be None")
    return command.as_proxy()


def proxy_all(commands: "Iterable[Command]") -> "List[Command]":
    """Proxies every command in ``commands``.

    Public here and in the C++ line, private in the Java one. C++ exposes it
    because a caller assembling a group dynamically cannot spell the loop with a
    move-only element type; Python does not have that problem, but the function
    is still the obvious thing to reach for when the children come from a list
    comprehension rather than from an argument list.
    """
    return [_proxy(command) for command in commands]


def either(on_true: Command, on_false: Command, selector: Callable[[], bool]) -> Command:
    """Runs one of two commands, proxied, based on a boolean selector.

    .. seealso:: ``commands2.cmd.either``
    """
    return commands2.cmd.either(
        _proxy(on_true, "on_true"), _proxy(on_false, "on_false"), selector
    )


def select(
    commands: "Dict[Hashable, Command]", selector: Callable[[], Hashable]
) -> Command:
    """Runs one of several commands, proxied, based on a selector.

    ::

        select({"left": left_auto(), "right": right_auto()}, choose_auto)

    .. seealso:: ``commands2.cmd.select``
    """
    # dict preserves insertion order, which is what Java's LinkedHashMap is for.
    return commands2.cmd.select(
        {key: _proxy(command) for key, command in commands.items()}, selector
    )


def defer(
    supplier: Callable[[], Command], *requirements: commands2.Subsystem
) -> Command:
    """Runs the command the supplier returns, proxied, when initialized.

    ``requirements`` belongs to the returned deferred command, matching WPILib's
    contract; the supplied command's own requirements are claimed only when the
    scheduler runs the proxy.

    Java takes a ``Set<Subsystem>`` here; this takes varargs, matching
    ``commands2.DeferredCommand`` and every other requirements argument in
    commands2.

    .. seealso:: ``commands2.DeferredCommand``
    """
    if supplier is None:
        raise TypeError("supplier must not be None")
    return commands2.DeferredCommand(lambda: _proxy(supplier()), *requirements)


def deferred_proxy(supplier: Callable[[], Command]) -> Command:
    """Schedules the command the supplier returns when initialized, and ends when
    it is no longer scheduled.

    Not proxied again: a deferred proxy already proxies, so wrapping it would
    only add a layer. This exists so the whole surface reads from one place,
    matching the other two lines.
    """
    if supplier is None:
        raise TypeError("supplier must not be None")
    return commands2.DeferredCommand(lambda: commands2.ProxyCommand(supplier()))


def sequence(*commands: Command) -> Command:
    """Runs proxied commands in series. .. seealso:: ``commands2.cmd.sequence``"""
    return commands2.cmd.sequence(*proxy_all(commands))


def repeating_sequence(*commands: Command) -> Command:
    """Runs proxied commands in series, restarting.

    .. seealso:: ``commands2.cmd.repeating_sequence``
    """
    return commands2.cmd.repeating_sequence(*proxy_all(commands))


def parallel(*commands: Command) -> Command:
    """Runs proxied commands together until all finish.

    .. seealso:: ``commands2.cmd.parallel``
    """
    return commands2.cmd.parallel(*proxy_all(commands))


def race(*commands: Command) -> Command:
    """Runs proxied commands until the first finishes.

    .. seealso:: ``commands2.cmd.race``
    """
    return commands2.cmd.race(*proxy_all(commands))


def deadline(deadline_command: Command, *commands: Command) -> Command:
    """Runs proxied commands until the proxied deadline finishes.

    .. seealso:: ``commands2.cmd.deadline``
    """
    return commands2.cmd.deadline(
        _proxy(deadline_command, "deadline_command"), *proxy_all(commands)
    )
