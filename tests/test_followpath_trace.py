"""The Python half of the FollowPath golden-trace harness.

The Java line records every per-tick intermediate of a scripted run into
``src/test/resources/parity/followpath-*.trace``; ``FollowPathTraceTest.cpp``
replays those inputs through the C++ command, and this replays the identical
inputs through the Python one and asserts the identical numbers.

That is the whole reason to trust a hand port of a 1400-line tracking loop. The
pose sequence in a trace is prescribed rather than simulated, so each tick is an
independent comparison at identical inputs and a divergence cannot compound into
later ticks -- which means a failure names the tick and the field where the two
lines actually part company.
"""

import math
import pathlib
from typing import Dict, List, NamedTuple, Optional

import pytest
from wpimath import ChassisVelocities, PIDController, Pose2d, Rotation2d

import bline
from bline import json_utils
from bline.followpath import FollowPath

#: The same tolerance the Catch2 harness uses.
PARITY_TOLERANCE = 1e-12

_REPO_ROOT = pathlib.Path(__file__).parent.parent
_TRACE_DIR = _REPO_ROOT / "src" / "test" / "resources" / "parity"


def _parse_value(token: str) -> Optional[float]:
    """A value recorded in a trace: a number, or explicitly absent.

    Numbers are hexadecimal doubles, which ``float.fromhex`` reads back exactly.
    """
    if token == "absent":
        return None
    if token == "NaN":
        return math.nan
    if token == "Infinity":
        return math.inf
    if token == "-Infinity":
        return -math.inf
    return float.fromhex(token)


def _require_value(token: str) -> float:
    value = _parse_value(token)
    assert value is not None, f"expected a number, got {token!r}"
    return value


class Tick(NamedTuple):
    pose_x: float
    pose_y: float
    pose_rad: float
    out_vx: float
    out_vy: float
    out_omega: float
    finished: bool
    values: List[Optional[float]]


class Trace(NamedTuple):
    scenario: str
    path_fixture: str
    t_ratio_handoffs: bool
    globals_: bline.DefaultGlobalConstraints
    translation_pid: "tuple[float, float, float]"
    rotation_pid: "tuple[float, float, float]"
    cross_track_pid: "tuple[float, float, float]"
    keys: List[str]
    ticks: List[Tick]


def read_trace(path: pathlib.Path) -> Trace:
    scenario = ""
    path_fixture = ""
    t_ratio_handoffs = False
    globals_ = None
    translation_pid = rotation_pid = cross_track_pid = (0.0, 0.0, 0.0)
    keys: List[str] = []
    ticks: List[Tick] = []

    for line in path.read_text().splitlines():
        fields = line.split()
        if not fields or fields[0].startswith("#"):
            continue

        tag = fields[0]
        if tag == "SCENARIO":
            scenario = fields[1]
        elif tag == "PATH":
            path_fixture = fields[1]
        elif tag == "TRATIO_HANDOFFS":
            t_ratio_handoffs = fields[1] == "1"
        elif tag == "GLOBALS":
            assert len(fields) == 8
            globals_ = bline.DefaultGlobalConstraints(
                *[_require_value(f) for f in fields[1:8]]
            )
        elif tag == "PID_TRANSLATION":
            translation_pid = tuple(_require_value(f) for f in fields[1:4])
        elif tag == "PID_ROTATION":
            rotation_pid = tuple(_require_value(f) for f in fields[1:4])
        elif tag == "PID_CROSSTRACK":
            cross_track_pid = tuple(_require_value(f) for f in fields[1:4])
        elif tag == "KEYS":
            keys = fields[1:]
        elif tag == "TICK":
            assert len(fields) == 8 + len(keys)
            ticks.append(
                Tick(
                    pose_x=_require_value(fields[1]),
                    pose_y=_require_value(fields[2]),
                    pose_rad=_require_value(fields[3]),
                    out_vx=_require_value(fields[4]),
                    out_vy=_require_value(fields[5]),
                    out_omega=_require_value(fields[6]),
                    finished=fields[7] == "1",
                    values=[_parse_value(f) for f in fields[8:]],
                )
            )

    assert globals_ is not None, "trace has no GLOBALS line"
    return Trace(
        scenario,
        path_fixture,
        t_ratio_handoffs,
        globals_,
        translation_pid,
        rotation_pid,
        cross_track_pid,
        keys,
        ticks,
    )


def assert_matches_java(what: str, expected: float, actual: float) -> None:
    """NaN matches NaN, signed zeros must agree in sign, everything else is
    within PARITY_TOLERANCE relatively or absolutely.

    The signed-zero check is not pedantry: bline/_javamath.py exists precisely
    because -0.0 is where the builtin min/max part company with Java's.
    """
    if math.isnan(expected):
        assert math.isnan(actual), f"{what}: expected NaN, got {actual!r}"
        return
    assert not math.isnan(actual), f"{what}: expected {expected!r}, got NaN"
    if expected == actual:
        assert math.copysign(1.0, expected) == math.copysign(
            1.0, actual
        ), f"{what}: signed zero mismatch, expected {expected!r}, got {actual!r}"
        return
    assert actual == pytest.approx(
        expected, rel=PARITY_TOLERANCE, abs=PARITY_TOLERANCE
    ), f"{what}: expected {expected!r}, got {actual!r}"


def replay(scenario: str) -> None:
    trace = read_trace(_TRACE_DIR / f"followpath-{scenario}.trace")
    assert trace.scenario == scenario
    assert trace.ticks
    assert trace.keys

    bline.Path.set_default_global_constraints(trace.globals_)

    # Captured per tick, then compared against what Java logged for the same tick.
    logged: Dict[str, float] = {}
    FollowPath.set_double_logging_consumer(
        lambda key, value: logged.__setitem__(key, value)
    )
    FollowPath.set_pose_logging_consumer(None)
    FollowPath.set_boolean_logging_consumer(None)
    FollowPath.set_translation_list_logging_consumer(None)
    FollowPath.clear_rotation_override()
    FollowPath.clear_event_triggers()

    fired_events = 0

    def on_event() -> None:
        nonlocal fired_events
        fired_events += 1

    FollowPath.register_event_trigger("behavior-parity-marker", on_event)

    state = {"timestamp": 0.0, "pose": Pose2d(), "commanded": ChassisVelocities()}
    state["pose"] = Pose2d(
        trace.ticks[0].pose_x, trace.ticks[0].pose_y, Rotation2d(trace.ticks[0].pose_rad)
    )
    measured_speeds = ChassisVelocities()

    FollowPath.set_timestamp_supplier(lambda: state["timestamp"])

    # Read the document and hand it the trace's globals, exactly as the generator
    # does. Going through load_path(dir, name) would also pull a config.json out
    # of the fixture directory, which is not what the recorded run did.
    document = (_REPO_ROOT / trace.path_fixture).read_text()
    path = json_utils.load_path_from_json_string(document, trace.globals_)

    builder = FollowPath.Builder(
        None,
        lambda: state["pose"],
        lambda: measured_speeds,
        lambda speeds: state.__setitem__("commanded", speeds),
        PIDController(*trace.translation_pid),
        PIDController(*trace.rotation_pid),
        PIDController(*trace.cross_track_pid),
    )
    builder.with_t_ratio_based_translation_handoffs(trace.t_ratio_handoffs)

    command = builder.build(path)
    command.initialize()

    dt = 0.02
    try:
        for index, tick in enumerate(trace.ticks):
            where = f"scenario {scenario} tick {index}"

            state["pose"] = Pose2d(tick.pose_x, tick.pose_y, Rotation2d(tick.pose_rad))
            state["timestamp"] += dt
            logged.clear()
            command.execute()
            finished = command.is_finished()

            # The logged intermediates are checked before the outputs on purpose.
            # They are computed earlier in the tick and in a known order, so the
            # first failure names the earliest point where the two lines part
            # company rather than the end of the pipeline where everything
            # downstream is already wrong.
            for key, expected in zip(trace.keys, tick.values):
                if expected is None:
                    # Java did not log this key on this tick, so neither may this
                    # line. A key that appears on only one side is a real
                    # behavioral difference -- it means a branch was taken here
                    # that was not taken there.
                    assert key not in logged, f"{where}: {key} should have been absent"
                    continue
                assert key in logged, f"{where}: {key} was not logged"
                assert_matches_java(f"{where} {key}", expected, logged[key])

            assert_matches_java(f"{where} outVx", tick.out_vx, state["commanded"].vx)
            assert_matches_java(f"{where} outVy", tick.out_vy, state["commanded"].vy)
            assert_matches_java(
                f"{where} outOmega", tick.out_omega, state["commanded"].omega
            )
            assert finished == tick.finished, f"{where}: finished"
    finally:
        FollowPath.set_timestamp_supplier(None)
        FollowPath.set_double_logging_consumer(None)
        FollowPath.clear_event_triggers()


def test_a_straight_run_on_the_line_matches_the_java_trace(global_constraints):
    replay("straight-on-line")


def test_a_run_bowing_off_the_line_matches_the_java_trace(global_constraints):
    """Drives the cross-track controller through a full sign change rather than
    only its zero, which is where a sign convention error would hide."""
    replay("straight-cross-track")


def test_t_ratio_based_handoffs_match_the_java_trace(global_constraints):
    replay("straight-tratio-handoffs")


def test_rotation_targets_and_event_triggers_match_the_java_trace(global_constraints):
    """The richest scenario: waypoints expanded into halves, a profiled rotation
    target, a non-profiled one, an event trigger, and ranged constraints."""
    replay("behavior-parity-rotation-and-events")
