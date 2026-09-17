import pathlib

import pytest

import bline

_RESOURCES = pathlib.Path(__file__).parent.parent / "src" / "test" / "resources"


@pytest.fixture(scope="session")
def parity_autos_dir():
    """The autos directory the Java and Catch2 suites load their fixtures from.

    Reusing it means these tests exercise the same documents both other lines
    do, rather than a third hand-written schema that could drift.
    """
    return _RESOURCES / "behavior-parity" / "autos"


@pytest.fixture(scope="session")
def trace_paths_dir():
    """Where the golden-trace path fixtures live.

    There is no config.json beside these, so a path loaded from here has to be
    given its global constraints by the caller.
    """
    return _RESOURCES / "parity" / "paths"


@pytest.fixture
def global_constraints():
    """A known set of global constraints, installed process-wide.

    Constructing a Path writes whatever defaults it is handed into a
    process-global, so a test that does not pin them can be affected by whatever
    ran before it.
    """
    constraints = bline.DefaultGlobalConstraints(
        max_velocity_meters_per_sec=5.0,
        max_acceleration_meters_per_sec2=6.0,
        max_velocity_deg_per_sec=700.0,
        max_acceleration_deg_per_sec2=1400.0,
        end_translation_tolerance_meters=0.05,
        end_rotation_tolerance_deg=2.0,
        intermediate_handoff_radius_meters=0.2,
    )
    bline.Path.set_default_global_constraints(constraints)
    return constraints


@pytest.fixture(autouse=True)
def _clear_alerts():
    """The library's diagnostics are process-global and persist once raised."""
    bline.clear_alerts()
    yield
    bline.clear_alerts()
