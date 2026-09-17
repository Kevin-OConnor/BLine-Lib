"""The proxying composition helpers.

The point of every one of these is the same: the returned composition must not
hold its children's requirements, so a path's event command can require a
subsystem the surrounding sequence also uses without cancelling it.
"""

import commands2
import pytest

from bline import bline_commands as bc


@pytest.fixture
def subsystem():
    return commands2.Subsystem()


@pytest.fixture
def requiring(subsystem):
    """A command that requires the subsystem, fresh each call.

    A command may only belong to one composition, so each helper under test
    needs its own.
    """

    def make():
        command = commands2.InstantCommand(lambda: None, subsystem)
        return command

    return make


def test_proxy_all_proxies_each_command(requiring, subsystem):
    proxied = bc.proxy_all([requiring(), requiring()])
    assert len(proxied) == 2
    for command in proxied:
        assert not command.has_requirement(subsystem)


def test_sequence_does_not_inherit_its_children_requirements(requiring, subsystem):
    composed = bc.sequence(requiring(), requiring())
    assert not composed.has_requirement(subsystem)

    # The unproxied factory is what it is being contrasted with.
    plain = commands2.cmd.sequence(requiring(), requiring())
    assert plain.has_requirement(subsystem)


@pytest.mark.parametrize(
    "factory", [bc.sequence, bc.repeating_sequence, bc.parallel, bc.race]
)
def test_the_variadic_groups_all_proxy(factory, requiring, subsystem):
    assert not factory(requiring(), requiring()).has_requirement(subsystem)


def test_deadline_proxies_the_deadline_too(requiring, subsystem):
    assert not bc.deadline(requiring(), requiring()).has_requirement(subsystem)


def test_either_proxies_both_branches(requiring, subsystem):
    composed = bc.either(requiring(), requiring(), lambda: True)
    assert not composed.has_requirement(subsystem)


def test_select_proxies_every_branch(requiring, subsystem):
    """Takes a dict then a selector, matching commands2.cmd.select and the Java
    line -- the C++ line has to take the selector first because WPILib's C++
    factory does."""
    composed = bc.select({"a": requiring(), "b": requiring()}, lambda: "a")
    assert not composed.has_requirement(subsystem)


def test_defer_keeps_its_own_requirements_only(requiring, subsystem):
    other = commands2.Subsystem()
    composed = bc.defer(requiring, other)
    assert composed.has_requirement(other)
    assert not composed.has_requirement(subsystem)


def test_deferred_proxy_does_not_inherit_requirements(requiring, subsystem):
    composed = bc.deferred_proxy(requiring)
    assert not composed.has_requirement(subsystem)


def test_a_composed_group_still_runs_its_children(subsystem):
    order = []

    def marker(name):
        # ignoring_disable on each child, not just on the composition: a proxy
        # schedules its child separately, and there is no HAL here so the
        # scheduler sees a disabled robot and would cancel it.
        return commands2.InstantCommand(
            lambda: order.append(name), subsystem
        ).ignoring_disable(True)

    composed = bc.sequence(marker("first"), marker("second"))

    scheduler = commands2.CommandScheduler.get_instance()
    try:
        composed.ignoring_disable(True).schedule()
        for _ in range(8):
            scheduler.run()
        assert order == ["first", "second"]
    finally:
        scheduler.cancel_all()


# ---------------------------------------------------------------------------
# The null contract
#
# The Java line runs every child through Objects.requireNonNull(command,
# "command") and every supplier through requireNonNull(supplier, "supplier").
# These pin the Python equivalent, which is a TypeError naming the argument
# rather than an AttributeError from inside a comprehension.
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "factory", [bc.sequence, bc.repeating_sequence, bc.parallel, bc.race]
)
def test_the_variadic_groups_reject_a_none_child(factory, requiring):
    with pytest.raises(TypeError, match="command must not be None"):
        factory(requiring(), None)


def test_either_names_the_branch_that_was_none(requiring):
    with pytest.raises(TypeError, match="on_false must not be None"):
        bc.either(requiring(), None, lambda: True)


def test_select_rejects_a_none_branch(requiring):
    with pytest.raises(TypeError, match="command must not be None"):
        bc.select({"a": requiring(), "b": None}, lambda: "a")


def test_deadline_names_the_deadline(requiring):
    with pytest.raises(TypeError, match="deadline_command must not be None"):
        bc.deadline(None, requiring())


def test_proxy_all_rejects_a_none_child(requiring):
    with pytest.raises(TypeError, match="command must not be None"):
        bc.proxy_all([requiring(), None])


@pytest.mark.parametrize("factory", [bc.defer, bc.deferred_proxy])
def test_the_deferred_factories_reject_a_none_supplier(factory):
    with pytest.raises(TypeError, match="supplier must not be None"):
        factory(None)


def test_defer_rejects_a_supplier_that_returns_none():
    """The check happens when the deferred command initializes, not before."""
    command = bc.defer(lambda: None)
    with pytest.raises(TypeError, match="command must not be None"):
        command.initialize()


def test_select_preserves_insertion_order(requiring):
    """Java uses a LinkedHashMap for this; a Python dict already does it."""
    keys = ["c", "a", "b"]
    composed = bc.select({key: requiring() for key in keys}, lambda: "a")
    assert list(composed._commands.keys()) == keys


def test_the_surface_matches_the_java_line():
    """Every public entry point of BLineCommands.java, snake_cased.

    proxy_all is the one addition: private in Java, public in the C++ line
    because a move-only element type cannot be looped over at the call site.
    """
    java_surface = {
        "either",
        "select",
        "defer",
        "deferred_proxy",
        "sequence",
        "repeating_sequence",
        "parallel",
        "race",
        "deadline",
    }
    assert java_surface <= set(bc.__all__)
    assert set(bc.__all__) - java_surface == {"proxy_all"}
