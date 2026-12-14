"""Loading paths from JSON through the Python bindings.

The documents used here are the same fixtures the Java and Catch2 suites load,
so a schema change that breaks one line breaks this too.
"""

import json

import pytest

import bline
from bline import json_path_codec


def test_fallback_global_constraints_are_the_documented_values():
    fallback = json_path_codec.fallback_global_constraints()
    assert fallback.max_velocity_meters_per_sec == pytest.approx(4.5)
    assert fallback.max_acceleration_meters_per_sec2 == pytest.approx(7.0)
    assert fallback.intermediate_handoff_radius_meters == pytest.approx(0.2)


def test_load_global_constraints_from_a_config_document(parity_autos_dir):
    """std::filesystem::path parameters accept a pathlib.Path."""
    constraints = json_path_codec.load_global_constraints(parity_autos_dir)
    assert constraints.max_velocity_meters_per_sec == pytest.approx(4.8)
    assert constraints.max_acceleration_meters_per_sec2 == pytest.approx(6.4)
    assert constraints.end_rotation_tolerance_deg == pytest.approx(2.25)
    assert constraints.intermediate_handoff_radius_meters == pytest.approx(0.28)


def test_load_global_constraints_accepts_a_string_path(parity_autos_dir):
    constraints = json_path_codec.load_global_constraints(str(parity_autos_dir))
    assert constraints.max_velocity_meters_per_sec == pytest.approx(4.8)


def test_load_path_from_the_behavior_parity_fixture(parity_autos_dir):
    path = json_path_codec.load_path(parity_autos_dir, "behavior-parity.json")

    assert path.is_valid()
    names = [bline.path_element_type_name(e) for e in path]
    assert names[0] == "Waypoint"
    assert "EventTrigger" in names
    assert "RotationTarget" in names

    first = path[0]
    assert first.translation_target.translation.x == pytest.approx(1.25)
    assert first.translation_target.translation.y == pytest.approx(2.5)
    assert first.translation_target.intermediate_handoff_radius_meters == pytest.approx(
        0.3
    )
    assert first.rotation_target.profiled_rotation is False

    trigger = next(e for e in path if isinstance(e, bline.EventTrigger))
    assert trigger.lib_key == "behavior-parity-marker"
    assert trigger.t_ratio == pytest.approx(0.45)


def test_path_constructor_appends_the_json_extension_for_you(parity_autos_dir):
    """Path(autosDir, name) takes a bare name; JsonPathCodec.load_path takes the file."""
    from_constructor = bline.Path(parity_autos_dir, "behavior-parity")
    from_loader = json_path_codec.load_path(parity_autos_dir, "behavior-parity.json")
    assert from_constructor.get_translations() == from_loader.get_translations()


def test_load_path_reads_ranged_constraints(global_constraints, trace_paths_dir):
    # The trace fixtures ship paths without a config.json beside them, so the
    # globals come from the caller rather than from disk.
    document = (trace_paths_dir / "straight.json").read_text()
    path = json_path_codec.load_path_from_json_string(document, global_constraints)

    assert path.is_valid()
    assert [(t.x, t.y) for t in path.get_translations()] == [
        (0.0, 0.0),
        (2.0, 0.0),
        (4.0, 0.0),
    ]

    constraints = path.get_path_constraints()
    velocity = constraints.get_max_velocity_meters_per_sec()
    assert velocity[0].value == pytest.approx(3.0)
    assert (velocity[0].start_ordinal, velocity[0].end_ordinal) == (0, 2)
    assert constraints.get_end_translation_tolerance_meters() == pytest.approx(0.05)


def test_load_path_from_a_json_string(global_constraints, trace_paths_dir):
    document = (trace_paths_dir / "straight.json").read_text()
    path = json_path_codec.load_path_from_json_string(document, global_constraints)

    assert path.is_valid()
    assert len(path.get_translations()) == 3


def test_load_path_from_an_already_parsed_document(
    global_constraints, trace_paths_dir
):
    """The wpi::util::json type caster: a Python dict goes straight in."""
    document = json.loads((trace_paths_dir / "straight.json").read_text())
    path = json_path_codec.load_path(document, global_constraints)

    assert path.is_valid()
    assert len(path.get_translations()) == 3


def test_parse_path_components_separates_parsing_from_construction(
    global_constraints, trace_paths_dir
):
    document = json.loads((trace_paths_dir / "straight.json").read_text())
    components = json_path_codec.parse_path_components(document, global_constraints)

    assert len(components.elements) == 3
    assert all(isinstance(e, bline.TranslationTarget) for e in components.elements)
    assert components.default_global_constraints == global_constraints
    assert components.to_path().is_valid()


def test_parse_default_global_constraints_from_a_document(parity_autos_dir):
    document = json.loads((parity_autos_dir / "config.json").read_text())
    constraints = json_path_codec.parse_default_global_constraints(document)
    assert constraints.max_velocity_meters_per_sec == pytest.approx(4.8)


def test_missing_file_raises_runtime_error(parity_autos_dir):
    with pytest.raises(RuntimeError):
        json_path_codec.load_path(parity_autos_dir, "there-is-no-such-path.json")


def test_project_root_is_the_autos_directory_of_the_deploy_directory():
    root = json_path_codec.project_root()
    assert root.name == "autos"
