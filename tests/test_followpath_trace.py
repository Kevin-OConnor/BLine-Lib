"""The Python half of the FollowPath golden-trace harness.

The Java line records every per-tick intermediate of a scripted run into
``src/test/resources/parity/followpath-*.trace``; ``FollowPathTraceTest.cpp``
replays those inputs through the C++ line and this replays the identical inputs
through the Python one.

What this proves changed with the alpha-7 re-port. There is no longer a hand
port of the tracking loop to keep honest -- the loop is the wrapped C++ engine,
and ``FollowPathTraceTest.cpp`` already pins it against Java. What these tests
pin is the *binding*: that a path loaded through ``json_path_codec``, project
defaults set through ``Path``, a ``FollowerSession.Config`` built from Python
callables and a Python event sink all carry the same values across the boundary
that the C++ harness hands the engine directly. A caster that silently rounded
a double, dropped an optional or reordered a ``Config`` field would show up here
and nowhere else.

The pose sequence in a trace is prescribed rather than simulated, so each tick
is an independent comparison at identical inputs and a divergence cannot
compound into later ticks -- a failure names the tick and the field where the
two lines actually part company.
"""

import math
import pathlib
from typing import Dict, List, NamedTuple, Optional

import pytest
from wpimath import ChassisVelocities, PIDController, Pose2d, Rotation2d

import bline
from bline import json_path_codec
from bline.following import DriveType, FollowerSession

#: The same tolerance the Catch2 harness uses.
PARITY_TOLERANCE = 1e-12

#: The loop period every trace was recorded at.
DT = 0.02

_REPO_ROOT = pathlib.Path(__file__).parent.parent
_TRACE_DIR = _REPO_ROOT / "src" / "test" / "resources" / "parity"

#: Every scenario the Java generator writes. Kept explicit rather than globbed
#: so that a generator that silently stops emitting one is a failure here.
SCENARIOS = [
    "straight-on-line",
    "straight-cross-track",
    "straight-tratio-handoffs",
    "behavior-parity-rotation-and-events",
    "tank-straight-forward",
    "tank-straight-backward",
    "tank-rotation-and-events",
    "mecanum-straight-on-line",
]

_DRIVE_TYPES = {
    "SWERVE": DriveType.SWERVE,
    "TANK": DriveType.TANK,
    "MECANUM": DriveType.MECANUM,
}
_HANDOFF_MODES = {
    "RADIUS": bline.HandoffMode.RADIUS,
    "PROGRESS": bline.HandoffMode.PROGRESS,
}
_DIRECTIONS = {
    "FORWARD": bline.DriveDirection.FORWARD,
    "BACKWARD": bline.DriveDirection.BACKWARD,
}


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
    events_fired: int
    values: List[Optional[float]]


class Trace(NamedTuple):
    scenario: str
    path_fixture: str
    handoff_mode: object
    drive_type: object
    direction: object
    globals_: bline.DefaultGlobalConstraints
    translation_p: float
    rotation_p: float
    cross_track_p: float
    keys: List[str]
    ticks: List[Tick]
    events_after_end: int
    event_keys: List[str]


def read_trace(file: pathlib.Path) -> Trace:
    assert file.is_file(), f"missing trace fixture: {file}"

    scenario = path_fixture = ""
    handoff_mode = _HANDOFF_MODES["RADIUS"]
    drive_type = _DRIVE_TYPES["SWERVE"]
    direction = _DIRECTIONS["FORWARD"]
    globals_ = bline.DefaultGlobalConstraints()
    translation_p = rotation_p = cross_track_p = 0.0
    keys: List[str] = []
    ticks: List[Tick] = []
    events_after_end = 0
    event_keys: List[str] = []

    for line in file.read_text(encoding="utf-8").splitlines():
        f = line.split()
        if not f or f[0].startswith("#"):
            continue
        tag = f[0]
        if tag == "SCENARIO":
            scenario = f[1]
        elif tag == "PATH":
            path_fixture = f[1]
        elif tag == "HANDOFF_MODE":
            handoff_mode = _HANDOFF_MODES[f[1]]
        elif tag == "DRIVE_TYPE":
            drive_type = _DRIVE_TYPES[f[1]]
        elif tag == "DRIVE_DIRECTION":
            direction = _DIRECTIONS[f[1]]
        elif tag == "GLOBALS":
            assert len(f) == 8, line
            globals_ = bline.DefaultGlobalConstraints(
                max_velocity_meters_per_sec=_require_value(f[1]),
                max_acceleration_meters_per_sec2=_require_value(f[2]),
                max_velocity_deg_per_sec=_require_value(f[3]),
                max_acceleration_deg_per_sec2=_require_value(f[4]),
                end_translation_tolerance_meters=_require_value(f[5]),
                end_rotation_tolerance_deg=_require_value(f[6]),
                intermediate_handoff_radius_meters=_require_value(f[7]),
            )
        elif tag == "PID_TRANSLATION":
            translation_p = _require_value(f[1])
        elif tag == "PID_ROTATION":
            rotation_p = _require_value(f[1])
        elif tag == "PID_CROSSTRACK":
            cross_track_p = _require_value(f[1])
        elif tag == "KEYS":
            keys = f[1:]
        elif tag == "EVENTS_AFTER_END":
            events_after_end = int(f[1])
        elif tag == "EVENT_KEYS":
            event_keys = f[1:]
        elif tag == "TICK":
            assert len(f) == 9 + len(keys), line
            ticks.append(
                Tick(
                    pose_x=_require_value(f[1]),
                    pose_y=_require_value(f[2]),
                    pose_rad=_require_value(f[3]),
                    out_vx=_require_value(f[4]),
                    out_vy=_require_value(f[5]),
                    out_omega=_require_value(f[6]),
                    finished=f[7] == "1",
                    events_fired=int(f[8]),
                    values=[_parse_value(tok) for tok in f[9:]],
                )
            )

    return Trace(
        scenario,
        path_fixture,
        handoff_mode,
        drive_type,
        direction,
        globals_,
        translation_p,
        rotation_p,
        cross_track_p,
        keys,
        ticks,
        events_after_end,
        event_keys,
    )


def _assert_matches(expected: float, actual: float, what: str) -> None:
    if math.isnan(expected):
        assert math.isnan(actual), f"{what}: expected NaN, got {actual!r}"
        return
    assert actual == pytest.approx(
        expected, rel=PARITY_TOLERANCE, abs=PARITY_TOLERANCE
    ), f"{what}: expected {expected!r}, got {actual!r}"


@pytest.fixture
def _engine_state():
    """The follower's hooks are process-global; leave them as they were found."""
    yield
    FollowerSession.set_timestamp_supplier(None)
    FollowerSession.set_double_logging_consumer(None)
    FollowerSession.set_pose_logging_consumer(None)
    FollowerSession.set_boolean_logging_consumer(None)
    FollowerSession.set_translation_list_logging_consumer(None)
    FollowerSession.clear_rotation_override()


@pytest.mark.parametrize("scenario", SCENARIOS)
def test_the_python_bindings_reproduce_the_java_trace(scenario, _engine_state):
    trace = read_trace(_TRACE_DIR / f"followpath-{scenario}.trace")
    assert trace.scenario == scenario
    assert trace.ticks, "a trace with no ticks proves nothing"
    assert trace.keys, "a trace with no logged keys proves nothing"

    bline.Path.set_project_defaults(
        bline.ProjectDefaults(trace.globals_, trace.handoff_mode)
    )

    # Read the document and hand it the trace's globals, exactly as the
    # generator does. Going through the directory loader would also pull a
    # config.json out of the fixture directory, which is not what the recorded
    # run did.
    contents = (_REPO_ROOT / trace.path_fixture).read_text(encoding="utf-8")
    path = json_path_codec.load_path_from_json_string(contents, trace.globals_)
    path.set_handoff_mode(trace.handoff_mode)
    path.set_tank_drive_direction(trace.direction)

    logged: Dict[str, float] = {}
    FollowerSession.set_double_logging_consumer(logged.__setitem__)
    FollowerSession.set_pose_logging_consumer(None)
    FollowerSession.set_boolean_logging_consumer(None)
    FollowerSession.set_translation_list_logging_consumer(None)
    FollowerSession.clear_rotation_override()

    clock = {"t": 0.0}
    FollowerSession.set_timestamp_supplier(lambda: clock["t"])

    state = {
        "pose": Pose2d(
            trace.ticks[0].pose_x,
            trace.ticks[0].pose_y,
            Rotation2d(trace.ticks[0].pose_rad),
        ),
        "commanded": ChassisVelocities(),
    }
    measured = ChassisVelocities()
    fired: List[str] = []

    config = FollowerSession.Config(
        drive_type=trace.drive_type,
        pose=lambda: state["pose"],
        reset_pose=lambda pose: None,
        measured_velocity=lambda: measured,
        output=lambda speeds: state.__setitem__("commanded", speeds),
        translation=PIDController(trace.translation_p, 0.0, 0.0),
        rotation=PIDController(trace.rotation_p, 0.0, 0.0),
        cross_track=PIDController(trace.cross_track_p, 0.0, 0.0),
    )

    session = FollowerSession(
        path,
        config,
        lambda: False,
        lambda: FollowerSession.EventRun(
            enqueue=fired.append,
            cancel=lambda: None,
        ),
    )
    session.with_tank_drive_direction(trace.direction)
    session.initialize()

    for t, tick in enumerate(trace.ticks):
        where = f"{scenario} tick {t}"
        state["pose"] = Pose2d(tick.pose_x, tick.pose_y, Rotation2d(tick.pose_rad))
        clock["t"] += DT
        logged.clear()
        session.execute()
        finished = session.is_finished()

        # The logged intermediates are checked before the outputs on purpose.
        # They are computed earlier in the tick and in a known order, so the
        # first failure names the earliest point where the lines part company
        # rather than the end of the pipeline, where everything downstream is
        # already wrong.
        for key, expected in zip(trace.keys, tick.values):
            if expected is None:
                # Java did not log this key on this tick, so neither may this
                # line. A key on only one side is a real behavioral difference.
                assert key not in logged, f"{where}: {key} should be absent"
                continue
            assert key in logged, f"{where}: {key} was not logged"
            _assert_matches(expected, logged[key], f"{where} key {key}")

        commanded = state["commanded"]
        _assert_matches(tick.out_vx, commanded.vx, f"{where} out_vx")
        _assert_matches(tick.out_vy, commanded.vy, f"{where} out_vy")
        _assert_matches(tick.out_omega, commanded.omega, f"{where} out_omega")
        assert finished == tick.finished, f"{where}: is_finished"
        assert len(fired) == tick.events_fired, f"{where}: events fired"

    # end() dispatches any final-segment events that completing inside the
    # endpoint tolerance left unreached, so the total is taken after it.
    session.end(False)
    assert len(fired) == trace.events_after_end
    if trace.event_keys:
        assert fired == trace.event_keys


def test_every_recorded_scenario_is_replayed():
    """A generator that adds a scenario must not be able to add it silently."""
    on_disk = sorted(
        p.stem.removeprefix("followpath-") for p in _TRACE_DIR.glob("followpath-*.trace")
    )
    assert on_disk == sorted(SCENARIOS)
