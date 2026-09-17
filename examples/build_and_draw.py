#!/usr/bin/env python3
"""Build paths, flip them by alliance, and draw them on a Field2d.

The path model, the JSON loader, the flip/mirror helpers and the Field2d
drawing. For the tracking command, see follow_path.py next to this file.

Deliberately a plain script rather than a `wpilib.TimedRobot`: it runs anywhere
`bline` is installed, with no HAL and no simulator, so it doubles as a check
that an install works.

    python examples/build_and_draw.py
"""

import pathlib

import wpilib
from wpimath import Pose2d, Rotation2d

import bline
from bline import bline_field, flipping_util, json_utils

# Where the repository keeps the documents the Java and C++ test suites load.
AUTOS_DIR = (
    pathlib.Path(__file__).parent.parent
    / "src"
    / "test"
    / "resources"
    / "behavior-parity"
    / "autos"
)


def main() -> None:
    # The global defaults are process-wide and every path resolves against
    # them, so set them once at startup. A robot with an `autos/config.json` in
    # its deploy directory can skip this; the loader reads them from there.
    bline.Path.set_default_global_constraints(
        bline.DefaultGlobalConstraints(
            max_velocity_meters_per_sec=4.5,
            max_acceleration_meters_per_sec2=7.0,
            max_velocity_deg_per_sec=720.0,
            max_acceleration_deg_per_sec2=1500.0,
            end_translation_tolerance_meters=0.03,
            end_rotation_tolerance_deg=2.0,
            intermediate_handoff_radius_meters=0.2,
        )
    )

    # A path built in code. An EventTrigger only says *when* something should
    # happen; the action itself is looked up by lib_key by whichever line does
    # the following, so the path round-trips unchanged.
    leave = bline.Path(
        [
            bline.Waypoint(Pose2d(1.4, 5.5, Rotation2d.from_degrees(0.0))),
            bline.EventTrigger(0.6, "raise-elevator"),
            bline.TranslationTarget(3.2, 5.5, 0.3),
            bline.Waypoint(Pose2d(5.0, 5.5, Rotation2d.from_degrees(180.0))),
        ]
    )

    # The same path the path editor would have written. The constructor appends
    # ".json"; json_utils.load_path takes the full file name instead.
    scored = bline.Path(AUTOS_DIR, "behavior-parity")

    for name, path in (("Leave", leave), ("Score", scored)):
        describe(name, path)

    print(f"\nfield is {flipping_util.get_field_size_x()} x "
          f"{flipping_util.get_field_size_y()} m, "
          f"{flipping_util.get_symmetry_type()}")

    # Flip is latched: calling it twice does nothing, and undo_flip returns the
    # path. That is what makes "flip when we are on red" safe to call every
    # loop rather than only on a change.
    leave.flip()
    print(f"\nflipped: {[(round(t.x, 2), round(t.y, 2)) for t in leave.get_translations()]}")
    leave.undo_flip()

    # Drawing. Explicit names keep each path in its own display slot across
    # redraws, and draw_path appends "Trajectory" so a dashboard connects the
    # points into a line rather than drawing loose arrows.
    field = wpilib.Field2d()
    print()
    print("drew:", bline_field.draw_path(field, "Leave", leave))
    print("drew:", bline_field.draw_path(field, "Score", scored))

    # And the global constraints the loader would fall back on, for comparison
    # when a config.json does not seem to be taking effect.
    print("\nfallback globals:", json_utils.fallback_global_constraints())


def describe(name: str, path: bline.Path) -> None:
    print(f"\n{name}: {len(path)} elements, valid={path.is_valid()}")

    for index, element in enumerate(path):
        # PathElement is a std::variant in C++, so each element arrives as
        # whichever Python type it actually is.
        kind = bline.path_element_type_name(element)
        print(f"  [{index}] {kind:<18} {element!r}")

    start = path.get_start_pose()
    print(f"  start   ({start.x:.2f}, {start.y:.2f}) "
          f"facing {start.rotation().degrees():.1f} deg")
    print(f"  modules {path.get_initial_module_direction().degrees():.1f} deg")

    # Every element paired with the limits resolved for it. An EventTrigger has
    # no constraint, so std::nullopt arrives as None.
    for element, constraint in path.get_path_elements_with_constraints():
        if constraint is None:
            print(f"  {bline.path_element_type_name(element)}: no constraint")


if __name__ == "__main__":
    main()
