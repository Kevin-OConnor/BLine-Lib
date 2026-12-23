# BLine-Lib for RobotPy

Python bindings for the C++ line of BLine-Lib, generated with
[semiwrap](https://github.com/robotpy/semiwrap) — the same tool RobotPy uses for
its own vendordep wrappers. The layout follows
[robotpy-rev](https://github.com/robotpy/robotpy-rev): a hatchling build with the
semiwrap and meson hooks, one YAML file per wrapped header under `semiwrap/`,
and a thin `bline` package that re-exports the generated extension module.

The one structural difference is where the C++ comes from. robotpy-rev downloads
REVLib from a Maven repository because REVLib is somebody else's binary; BLine's
C++ line lives in this repository, so `meson.build` compiles
`src/main/native/cpp` straight into the extension module and there is no
`maven_lib_download` hook at all.

## What is and is not wrapped

| C++ header | Python | |
|---|---|---|
| `bline/path/Path.hpp` | `bline.Path`, `bline.Waypoint`, … | wrapped |
| `bline/path/PreparedPath.hpp` | `bline.PreparedPath` | wrapped |
| `bline/path/ProjectDefaults.hpp` | `bline.ProjectDefaults` | wrapped |
| `bline/path/JsonPathCodec.hpp` | `bline.json_path_codec` | wrapped |
| `bline/path/HandoffMode.hpp` | `bline.HandoffMode` | wrapped |
| `bline/path/DriveDirection.hpp` | `bline.DriveDirection` | wrapped |
| `bline/field/FlippingUtil.hpp` | `bline.flipping_util` | wrapped |
| `bline/field/BLineField.hpp` | `bline.bline_field` | wrapped |
| `bline/following/FollowerSession.hpp` | `bline.following.FollowerSession` | wrapped |
| `bline/following/DriveType.hpp` | `bline.following.DriveType` | wrapped |
| `bline/following/HolonomicRateLimiter.hpp` | `bline.following.holonomic_rate_limit` | wrapped |
| `bline/following/TankRateLimiter.hpp` | `bline.following.TankRateLimiter` | wrapped |
| `bline/Alerts.hpp` | `bline.clear_alerts`, `bline.ALERT_GROUP` | hand-bound |
| `bline/commands/FollowPathV2.hpp` | `bline.FollowPath` | **adapter in Python** |
| `bline/commands/BLineCommandsV2.hpp` | `bline.bline_commands` | **ported to Python** |

### Commands v2: adapted, not wrapped

The two command-framework pieces are Python source rather than bindings, and
the reason is not about BLine.

Both are built on `wpi::cmd` — `FollowPathV2` *is* a `wpi::cmd::Command`, and
every `BLineCommandsV2` factory takes and returns `wpi::cmd::CommandPtr`.
Wrapping them would mean compiling against `<wpi/commands2/...>` and linking the
commandsv2 shared library. RobotPy's commands2 is
[robotpy-commands-v2](https://pypi.org/project/robotpy-commands-v2/), which is a
**pure-Python** implementation — its wheel is `py3-none-any`, it contains no
extension module, and there is no `robotpy-native-commandsv2` package. So there
is no C++ commands runtime to compile or link against, and no shared pybind11
type registry that would let a C++ `CommandPtr` and a Python `commands2.Command`
be the same object.

#### Why this is now a hundred lines instead of a thousand

Upstream's alpha-7 rearchitecture split the tracking engine away from the
command frameworks. Everything that decides motion lives in
`bline::following::FollowerSession`, which the C++ line and the Java line both
drive, and which this package wraps directly. The Commands v2 classes on top of
it are adapters: they own a scheduler-facing event queue and forward
`initialize` / `execute` / `isFinished` / `end`.

That is what [`bline/followpath.py`](bline/followpath.py) is — about a hundred
lines over the wrapped engine. The previous season's bindings had to
re-implement the whole 1,400-line tracking loop in Python and keep it honest
against the golden traces by hand. **The loop is now shared, so the traces pin
one implementation rather than three.**

#### How the bindings are trusted

Not by inspection. The Java suite records every per-tick intermediate of eight
scripted runs into `src/test/resources/parity/followpath-*.trace`;
`src/test/native/cpp/FollowPathTraceTest.cpp` replays them through the C++ line
and [`tests/test_followpath_trace.py`](tests/test_followpath_trace.py) replays
the identical inputs through this one, to the same `1e-12` tolerance — 20
recorded fields per tick plus the three output speeds, the finished flag and
the running event count.

Since the engine is no longer duplicated, what the Python traces pin is the
*binding*: that a path loaded through `json_path_codec`, project defaults set
through `Path`, a `FollowerSession.Config` built from Python callables and a
Python event sink all carry the same values across the boundary that the C++
harness hands the engine directly. A caster that rounded a double, dropped an
optional or reordered a `Config` field shows up there and nowhere else.

The eight scenarios cover a straight run, a run bowing off the line through a
full cross-track sign change, progress-based handoffs, the rich case with
waypoints expanded into halves plus a profiled rotation target, a non-profiled
one, an event trigger and ranged constraints, then tank forward, tank backward,
tank with rotation and events, and mecanum.

The pose sequence in a trace is prescribed rather than simulated, so every tick
is an independent comparison at identical inputs and a divergence cannot compound
into later ticks.

One thing the adapter does not share with the other lines, deliberately:

- **Registering a command as an event trigger is simpler.** The C++ line has to
  park the `CommandPtr` for the life of the process and schedule by raw pointer;
  Python holds a reference in the closure, which is what Java gets from its
  collector.

## Installing

```bash
pip install robotpy-bline
```

## Using it

The geometry types are the ordinary `wpimath` ones, so a path built here drops
straight into existing robot code.

```python
import bline
from bline import bline_field, flipping_util, json_path_codec
from wpimath import Pose2d, Rotation2d

# Global defaults are process-wide in every line of this library. Set them once
# at startup, before any path is built.
bline.Path.set_default_global_constraints(
    bline.DefaultGlobalConstraints(
        max_velocity_meters_per_sec=5.0,
        max_acceleration_meters_per_sec2=6.0,
        max_velocity_deg_per_sec=700.0,
        max_acceleration_deg_per_sec2=1400.0,
        end_translation_tolerance_meters=0.05,
        end_rotation_tolerance_deg=2.0,
        intermediate_handoff_radius_meters=0.2,
    )
)

path = bline.Path(
    [
        bline.Waypoint(Pose2d(1.0, 1.0, Rotation2d.from_degrees(0.0))),
        bline.TranslationTarget(3.0, 1.0),
        bline.RotationTarget(Rotation2d.from_degrees(90.0), 0.5),
        bline.EventTrigger(0.75, "shoot"),
        bline.Waypoint(Pose2d(5.0, 2.0, Rotation2d.from_degrees(90.0))),
    ]
)

# Or load one the path editor wrote. The constructor appends ".json"; pass the
# full file name to json_path_codec.load_path instead.
path = bline.Path("myPath")
path = json_path_codec.load_path(autos_dir, "myPath.json")

# Flipping uses rotational symmetry whatever flipping_util is set to; set the
# symmetry type when the season's field is mirrored and you intend to mirror.
# set_flipped is latched: asking for a state the path is already in does
# nothing, so this is safe to call every cycle.
path.set_flipped(is_red_alliance())

bline_field.draw_path(field, "Leave", path)
```

### Following a path

`FollowPath.Builder` holds the robot-specific configuration once and produces a
command per path. The result is an ordinary `commands2.Command`.

```python
import bline
from bline import bline_commands as bc
from wpimath import PIDController

builder = bline.FollowPath.Builder(
    drive,                                          # the subsystem to require
    bline.following.DriveType.SWERVE,               # SWERVE, TANK or MECANUM
    drive.get_pose,
    drive.reset_pose,
    drive.get_robot_relative_speeds,
    drive.drive_robot_relative,
    PIDController(5.0, 0.0, 0.0),                   # translation
    PIDController(3.0, 0.0, 0.0),                   # rotation
    PIDController(2.0, 0.0, 0.0),                   # cross-track
)
builder.with_default_should_flip()

auto_command = builder.build(bline.Path("myPath"))
```

Event triggers are registered once, by the `lib_key` the path element carries.
Either a callable or a command, which is scheduled. Both run from the scheduler
on the cycle after the trigger is reached, never from inside `execute()`, so an
action is free to schedule or cancel commands — the path command included:

```python
bline.FollowPath.register_event_trigger("raise-elevator", elevator.raise_)
bline.FollowPath.register_event_trigger("shoot", shooter.shoot())
```

Compose autos with `bline_commands` rather than `commands2.cmd`. Each factory
proxies its children first, so a path's event command can require a subsystem
the surrounding sequence also uses without cancelling it:

```python
auto_command = bc.sequence(
    shooter.shoot().with_timeout(2.0),
    builder.build(bline.Path("intakethroughdepot")),
    shooter.shoot(),
)
```

To take over the heading — aiming at a target while the path drives — install a
rotation override. It is process-wide and affects every `FollowPath`:

```python
bline.FollowPath.override_rotation(
    lambda: aim_controller.calculate(...),
    bline.RotationOverrideBehavior.BYPASS_CONSTRAINTS,
)
...
bline.FollowPath.clear_rotation_override()
```

### How the C++ maps onto Python

Names are `snake_case` and enum values are `CAPS_CASE`, matching RobotPy's own
2027 bindings: `FlipFieldPosition` is `flip_field_position`,
`FieldSymmetry::kRotational` is `FieldSymmetry.ROTATIONAL`.

The C++ namespaces become submodules rather than a flat pile of names, and
both `import bline.following` and `from bline.following import ...` work:

| C++ | Python |
|---|---|
| `bline::field::FlippingUtil::FlipFieldPose` | `bline.flipping_util.flip_field_pose` |
| `bline::path::JsonPathCodec::LoadPath` | `bline.json_path_codec.load_path` |
| `bline::field::BLineField::DrawPath` | `bline.bline_field.draw_path` |
| `bline::following::FollowerSession` | `bline.following.FollowerSession` |
| `bline::following::TankRateLimiter::Limit` | `bline.following.TankRateLimiter.limit` |
| `bline::following::HolonomicRateLimiter::Limit` | `bline.following.holonomic_rate_limit` |

Everything in namespace `bline::path` — `Path`, the four element types, the
constraint types, `PreparedPath`, `HandoffMode`, `DriveDirection` — sits at
the top of the package.

That last row is the one place a Python name is not the C++ name
transliterated. `HolonomicRateLimiter` is a *namespace* of free functions in C++
while `TankRateLimiter` beside it is a class, and a bare `following.limit` would
not say which drivetrain model it limits. (`following.holonomic_rate_limiter` as
a submodule would read better still, but pybind11-stubgen rejects a dotted
subpackage name.)

A few specific mappings worth knowing:

- **`PathElement` is a `std::variant`**, so it arrives in Python as whichever of
  `Waypoint`, `TranslationTarget`, `RotationTarget` or `EventTrigger` it
  actually holds. Use `isinstance`, or `bline.path_element_type_name(element)`
  for the same string Java's `getClass().getSimpleName()` returns. `Path`
  supports `len()`, indexing (including negative) and iteration.
- **`std::optional` is `None`.** An unset handoff radius is
  `target.intermediate_handoff_radius_meters is None`, not `0.0`; an
  `EventTrigger`'s resolved constraint in
  `get_path_elements_with_constraints()` is `None`.
- **Setters chain.** `PathConstraints.set_*` and `Path.add_path_element` return
  the same object, not a copy, so `PathConstraints().set_a(1).set_b(2)` works.
- **The aggregate structs take keyword arguments.** `DefaultGlobalConstraints`,
  `WaypointConstraint`, `RangedConstraint` and the rest have constructors taking
  every field, with the same trailing defaults the C++ member initializers give.
- **Exceptions map the usual way.** `std::invalid_argument` becomes
  `ValueError`, `std::out_of_range` becomes `IndexError`, `std::runtime_error`
  becomes `RuntimeError`. A path that fails validation is *not* an exception:
  `is_valid()` returns `False`, the accessors return empty results, and only
  `get_start_pose()` raises.
- **`std::filesystem::path` accepts a `pathlib.Path` or a string.**
- **`wpi::util::json` accepts an already-parsed Python object**, so
  `json_path_codec.load_path(json.loads(text), globals)` works alongside
  `load_path_from_json_string(text, globals)`.
- **Process-global state is still process-global.** The default global
  constraints, `FlippingUtil`'s symmetry and field size, and `BLineField`'s
  auto-name registry are shared across the whole interpreter, exactly as in the
  C++ and Java lines. `bline_field.clear_auto_names()` matters more from Python
  than from C++: the registry keys on addresses and is never collected, and a
  `Path` built in a loop is exactly the temporary whose address gets reused.

## Building from source

Needs a C++23 compiler (MSVC 19.4x, GCC 13+, or Clang 17+), because the C++ line
uses `std::expected` and `std::format`.

```bash
pip wheel . --no-deps -w dist
```

pip's build isolation installs semiwrap, hatch-meson, meson, ninja and
`wpilib==2027.1.0b1` into a throwaway environment, so nothing needs installing
first. To iterate without paying for that every time, install those yourself and
add `--no-build-isolation`:

```bash
pip install "semiwrap~=0.10.1" hatch-meson meson ninja "wpilib==2027.1.0b1"
pip wheel . --no-build-isolation --no-deps -w dist
```

On Windows, run either from a Developer Command Prompt (or after
`vcvars64.bat`) so meson can find the compiler.

The meson build directory defaults to `build/cp3XX`, which shares the `build/`
directory Gradle uses. They do not collide, but `./gradlew clean` will delete the
meson build directory and force a full Python rebuild. Pass
`--config-settings=build-dir=...` to put it somewhere else.

To run the tests, install the built wheel first — they import `bline`, not the
source directory:

```bash
pip install dist/robotpy_bline-*.whl
pytest tests/
```

### Regenerating the YAML

semiwrap's YAML files describe what to do with each declaration it finds. After
a change to a wrapped header, refresh them with:

```bash
semiwrap update-yaml --write
```

That adds entries for new declarations and reports ones that have disappeared.
It does not remove hand-written customization.

### Regenerating the `__init__.py` import list

```bash
semiwrap create-imports bline bline._bline
```

The submodule imports at the top of `bline/__init__.py` are not part of what
that tool generates; leave them in place.
