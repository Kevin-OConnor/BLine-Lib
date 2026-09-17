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

| Header | Python | |
|---|---|---|
| `bline/Path.hpp` | `bline.Path`, `bline.Waypoint`, … | wrapped |
| `bline/JsonUtils.hpp` | `bline.json_utils` | wrapped |
| `bline/FlippingUtil.hpp` | `bline.flipping_util` | wrapped |
| `bline/ChassisRateLimiter.hpp` | `bline.chassis_rate_limiter` | wrapped |
| `bline/BLineField.hpp` | `bline.bline_field` | wrapped |
| `bline/Alerts.hpp` | `bline.clear_alerts`, `bline.ALERT_GROUP` | hand-bound |
| `bline/FollowPath.hpp` | `bline.FollowPath` | **ported to Python** |
| `bline/BLineCommands.hpp` | `bline.bline_commands` | **ported to Python** |

### Commands v2: ported, not wrapped

`FollowPath` and `BLineCommands` are the only two pieces that are Python source
rather than bindings, and the reason is not about BLine.

Both are built on `wpi::cmd` — `FollowPath` *is* a `wpi::cmd::Command`, and every
`BLineCommands` factory takes and returns `wpi::cmd::CommandPtr`. Wrapping them
would mean compiling against `<wpi/commands2/...>` and linking the commandsv2
shared library. RobotPy's commands2 is
[robotpy-commands-v2](https://pypi.org/project/robotpy-commands-v2/), which is a
**pure-Python** implementation — its wheel is `py3-none-any`, it contains no
extension module, and there is no `robotpy-native-commandsv2` package. So there
is no C++ commands runtime to compile or link against, and no shared pybind11
type registry that would let a C++ `CommandPtr` and a Python `commands2.Command`
be the same object.

So the tracking loop is ported instead, in
[`bline/followpath.py`](bline/followpath.py). Everything it operates on still
comes from the extension module: the path model, the resolved constraints, and
`ChassisRateLimiter` are all the C++ code, and only the loop around them is
Python. `bline.FollowPath` is an ordinary `commands2.Command` and composes with
everything else in commands2.

#### How the port is trusted

Not by inspection. The Java suite records every per-tick intermediate of four
scripted runs into `src/test/resources/parity/followpath-*.trace`, and
[`tests/test_followpath_trace.py`](tests/test_followpath_trace.py) replays the
identical inputs through the Python command and asserts the identical numbers,
to the same `1e-12` tolerance the Catch2 harness uses — 271 ticks, 19 recorded
fields each, plus the three output speeds and the finished flag. The four
scenarios cover a straight run, a run bowing off the line through a full
cross-track sign change, t_ratio-based handoffs, and the rich case with
waypoints expanded into halves, a profiled rotation target, a non-profiled one,
an event trigger and ranged constraints.

The pose sequence in a trace is prescribed rather than simulated, so every tick
is an independent comparison at identical inputs and a divergence cannot compound
into later ticks.

Two things the port does not share with the other lines, both deliberate:

- **`bline/_javamath.py`** exists for the same reason `bline/detail/JavaMath.hpp`
  does. Python's `min`/`max` disagree with Java's about signed zeros and NaN,
  and Python has no `clamp` at all. Every case is pinned in
  [`tests/test_javamath.py`](tests/test_javamath.py).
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
from bline import bline_field, flipping_util, json_utils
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
# full file name to json_utils.load_path instead.
path = bline.Path("myPath")
path = json_utils.load_path(autos_dir, "myPath.json")

# Flipping uses rotational symmetry whatever flipping_util is set to; set the
# symmetry type when the season's field is mirrored and you intend to mirror.
if is_red_alliance():
    path.flip()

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
    lambda: drive.get_pose(),
    lambda: drive.get_robot_relative_speeds(),
    lambda speeds: drive.drive_robot_relative(speeds),
    PIDController(5.0, 0.0, 0.0),                   # translation
    PIDController(3.0, 0.0, 0.0),                   # rotation
    PIDController(2.0, 0.0, 0.0),                   # cross-track
)
builder.with_default_should_flip()

auto_command = builder.build(bline.Path("myPath"))
```

Event triggers are registered once, by the `lib_key` the path element carries.
Either a callable, which runs inline from `execute()` and so must be quick, or a
command, which is scheduled:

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

The four C++ namespaces of free functions become submodules rather than a flat
pile of names, so `chassis_rate_limiter.limit` says what it limits:

| C++ | Python |
|---|---|
| `bline::ChassisRateLimiter::Limit` | `bline.chassis_rate_limiter.limit` |
| `bline::FlippingUtil::FlipFieldPose` | `bline.flipping_util.flip_field_pose` |
| `bline::JsonUtils::LoadPath` | `bline.json_utils.load_path` |
| `bline::BLineField::DrawPath` | `bline.bline_field.draw_path` |

Everything in namespace `bline` itself — `Path`, the four element types, the
constraint types — sits at the top of the package.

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
  `json_utils.load_path(json.loads(text), globals)` works alongside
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
`wpilib==2027.0.0a7` into a throwaway environment, so nothing needs installing
first. To iterate without paying for that every time, install those yourself and
add `--no-build-isolation`:

```bash
pip install semiwrap hatch-meson meson ninja "wpilib==2027.0.0a7"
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
