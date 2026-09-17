<h1 align="center">BLine-Lib</h1>

<p align="center">
  <a href="BLine-Lib-2027.json"><img src="https://img.shields.io/badge/version-0.9.1--wpilib2027.alpha07.01-2563eb" alt="Compatibility version 0.9.1-wpilib2027.alpha07.01"></a>
  <a href="BLine-Lib-2027.json"><img src="https://img.shields.io/badge/WPILib-2027.0.0--alpha--7-c1121f" alt="WPILib 2027.0.0 Alpha 7"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-BSD--3--Clause-0f766e" alt="BSD 3-Clause License"></a>
</p>

**BLine** is a rapid point-to-point autonomous path planning and tracking
library for FIRST Robotics Competition. It is made by students for students and
built around practical tuning, quick iteration, and rapid empirical testing in
time-constrained build-season environments.

> [!IMPORTANT]
> This is the `wpilib-2027` compatibility line for WPILib 2027.0.0-alpha-7 and
> Commands v2. Read the [WPILib 2027 installation, migration, and validation
> guide](WPILIB_2027.md) before using it. The `main` branch remains the stable
> WPILib 2026 release line.

**Quick links**

🚀 **[Open the hosted editor](https://bline-web.pages.dev/)** — create, tune, preview, and export BLine paths in the browser.

🖥️ **[BLine Web](https://github.com/edanliahovetsky/BLine-Web)** — current web and desktop editor.

💬 **[Chief Delphi Thread](https://www.chiefdelphi.com/t/introducing-bline-a-new-rapid-polyline-autonomous-path-planning-suite/509778)** — discussion, feedback, and announcements.

📚 **[Documentation](https://bline-docs.pages.dev/)** — stable WPILib 2026 guides, tutorials, and reference.

<p align="center">
  <img src="docs/readme/bline-web-demo.gif" alt="BLine Web editor GUI demo" width="900">
  <br><br>
  <img src="docs/cone-demo.gif" alt="BLine robot cone demo" width="900">
</p>

## Installation

Use the year-specific `BLine-Lib-2027.json`, not the stable `BLine-Lib.json`.
The [WPILib 2027 guide](WPILIB_2027.md) gives the Tagged candidate URL,
dependency provenance, Commands v2 requirement, and migration steps. The
immutable compatibility tag exists for Human acceptance, but no GitHub Formal
Release exists yet.

This line no longer installs from JitPack. Artifacts come from BLine's own Maven
repository and the coordinate is now `org.bline:BLine-Lib-java`; the manifest
also declares a C++ half, `org.bline:BLine-Lib-cpp`. One install serves both
languages — GradleRIO resolves only the half matching the robot project — so the
steps are the same whether the project is Java or C++.

BLine also needs the **Commands v2** vendordep, which the manifest now declares
as a requirement. If it is missing, the robot project fails at configure time
naming it, rather than at link time with unresolved symbols. Install it from
**WPILib: Manage Vendor Libraries → Install new libraries (offline) →
CommandsV2**.

## Quick Start

For BLine API setup after the compatibility vendordep is installed, see the
**[getting started guide](https://bline-docs.pages.dev/getting-started/)**. Its
installation steps and WPILib imports target stable WPILib 2026; use the
[WPILib 2027 guide](WPILIB_2027.md) for those year-specific steps.

The snippets below are Java. Every one of them has a C++ counterpart in
[C++](#c) further down.

### Basic Setup

```java
import frc.robot.lib.BLine.*;
import org.wpilib.math.controller.PIDController;

// 1. Set global constraints
Path.setDefaultGlobalConstraints(new Path.DefaultGlobalConstraints(
    4.0,    // maxVelocityMetersPerSec
    3.0,    // maxAccelerationMetersPerSec2
    360.0,  // maxVelocityDegPerSec
    720.0,  // maxAccelerationDegPerSec2
    0.05,   // endTranslationToleranceMeters
    2.0,    // endRotationToleranceDeg
    0.3     // intermediateHandoffRadiusMeters
));

// 2. Create a reusable path builder
FollowPath.Builder pathBuilder = new FollowPath.Builder(
    driveSubsystem,
    driveSubsystem::getPose,
    driveSubsystem::getChassisSpeeds,
    driveSubsystem::drive,
    new PIDController(5.0, 0.0, 0.0),  // translation
    new PIDController(3.0, 0.0, 0.0),  // rotation
    new PIDController(2.0, 0.0, 0.0)   // cross-track
).withDefaultShouldFlip()
 .withPoseReset(driveSubsystem::resetPose);

// 3. Load and follow a path
Path myPath = new Path("myPathFile");  // loads deploy/autos/paths/myPathFile.json
Command followCommand = pathBuilder.build(myPath);
```

### Rotation Override

For paths that need another system to own robot heading temporarily, such as
vision aiming while translating along a path, override the path follower's
rotational output:

```java
FollowPath.overrideRotation(
    () -> shooterAimController.getOmegaRadiansPerSecond()
);

// Later, when normal path rotation should resume:
FollowPath.clearRotationOverride();
```

The default override behavior bypasses BLine's rotational velocity and
acceleration constraints so the caller owns the final path-follower omega
command. If the supplied omega should still respect BLine's rotation limits,
use the explicit constrained mode:

```java
FollowPath.overrideRotation(
    () -> shooterAimController.getOmegaRadiansPerSecond(),
    FollowPath.RotationOverrideBehavior.RESPECT_CONSTRAINTS
);
```

### Command-Based Autos With Event Triggers

When a BLine path contains event triggers that schedule WPILib commands, prefer
`BLineCommands` for the surrounding command composition:

```java
import static frc.robot.lib.BLine.BLineCommands.sequence;
import org.wpilib.command2.Command;

Command auto = sequence(
    shooter.shoot().withTimeout(2.0),
    pathing.followPath("intakethroughdepot"),
    shooter.shoot()
);
```

`BLineCommands` mirrors the WPILib `Commands` composition methods that accept
child commands, but proxies those children before building the group. This keeps
the outer auto from owning every child requirement for its whole lifetime, which
lets BLine event-trigger commands use normal WPILib scheduling. See the
`BLineCommands` Javadocs for method-by-method behavior and limitations. The API
intentionally contains only WPILib `Commands` counterparts: `either`, `select`,
`defer`, `deferredProxy`, `sequence`, `repeatingSequence`, `parallel`, `race`,
and `deadline`.

### Field2d Visualization

BLine paths are polylines, so visualizing them on a WPILib `Field2d` widget (in
Elastic or Glass) needs no simulation. `BLineField` provides small helpers for
drawing a BLine path directly as a connected field object:

```java
import frc.robot.lib.BLine.BLineField;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.TunableRegistry;

Field2d field = new Field2d();
// WPILib 2027 removed SmartDashboard. TunableRegistry.publish keeps the Field2d
// registered for the dashboard; Telemetry.log("Field", field) logs a snapshot.
TunableRegistry.publish("Field", field);

// Draw a planned path once. BLine assigns a stable unique field object name for
// this path instance and returns it if you want to inspect it.
String objectName = BLineField.drawPath(field, myPath);

// Or choose the display slot yourself. BLine appends "Trajectory" if needed.
BLineField.drawPath(field, "ScoreTwo", myPath);
```

The no-name overload generates names like `"BLinePath0Trajectory"` per
`Field2d`, reusing the same name when called again with the same `Path` instance.
Explicit names are treated as user-owned display slots, so reusing
`"ScoreTwo"` updates `"ScoreTwoTrajectory"`. If you only need the raw polyline
points, use `myPath.getTranslations()`.

## C++

The C++ line is a complete port of the library, not a subset: the same path
model, the same JSON loading, the same tracking algorithm, and the same
`BLineField` / `BLineCommands` helpers. The two implementations are held together
by shared fixtures and golden traces rather than by inspection — see
[CPP_PORT_PLAN.md](CPP_PORT_PLAN.md) for what that means and where the two
languages are allowed to differ.

Headers install under a `bline/` prefix, and everything lives in namespace
`bline`. `<bline/BLine.hpp>` is an umbrella header that pulls in the whole
library; robot code that needs one piece should include that piece instead.

```cpp
#include <bline/FollowPath.hpp>
#include <bline/Path.hpp>

// 1. Set global constraints
bline::Path::SetDefaultGlobalConstraints(bline::DefaultGlobalConstraints{
    4.0,    // maxVelocityMetersPerSec
    3.0,    // maxAccelerationMetersPerSec2
    360.0,  // maxVelocityDegPerSec
    720.0,  // maxAccelerationDegPerSec2
    0.05,   // endTranslationToleranceMeters
    2.0,    // endRotationToleranceDeg
    0.3     // intermediateHandoffRadiusMeters
});

// 2. Create a reusable path builder
bline::FollowPath::Builder pathBuilder{
    &m_drive,
    [this] { return m_drive.GetPose(); },
    [this] { return m_drive.GetChassisSpeeds(); },
    [this](const wpi::math::ChassisVelocities& speeds) { m_drive.Drive(speeds); },
    wpi::math::PIDController{5.0, 0.0, 0.0},   // translation
    wpi::math::PIDController{3.0, 0.0, 0.0},   // rotation
    wpi::math::PIDController{2.0, 0.0, 0.0}};  // cross-track
pathBuilder.WithDefaultShouldFlip()
    .WithPoseReset([this](const wpi::math::Pose2d& pose) { m_drive.ResetPose(pose); });

// 3. Load and follow a path
bline::Path myPath{"myPathFile"};  // loads deploy/autos/paths/myPathFile.json
wpi::cmd::CommandPtr followCommand = pathBuilder.Build(myPath);
```

`Build` returns a `wpi::cmd::CommandPtr`, not the concrete `FollowPath`, so
ownership moves cleanly into the scheduler and into command groups.

### Rotation Override

```cpp
bline::FollowPath::OverrideRotation(
    [this] { return m_shooterAim.GetOmegaRadiansPerSecond(); });

// Later, when normal path rotation should resume:
bline::FollowPath::ClearRotationOverride();
```

As in Java, the default bypasses BLine's rotational velocity and acceleration
limits so the caller owns the final omega. To keep those limits:

```cpp
bline::FollowPath::OverrideRotation(
    [this] { return m_shooterAim.GetOmegaRadiansPerSecond(); },
    bline::RotationOverrideBehavior::kRespectConstraints);
```

### Command-Based Autos With Event Triggers

```cpp
#include <bline/BLineCommands.hpp>

namespace bc = bline::BLineCommands;

wpi::cmd::CommandPtr autoCommand = bc::Sequence(
    m_shooter.Shoot().WithTimeout(2_s),
    m_pathing.FollowPath("intakethroughdepot"),
    m_shooter.Shoot());
```

**Call these qualified**, through a namespace alias as above or by full name.
The Java idiom transliterated as `using namespace bline::BLineCommands;` plus a
bare `Sequence(...)` does not compile: the arguments are `wpi::cmd::CommandPtr`,
so argument-dependent lookup also finds `wpi::cmd::Sequence` and neither overload
wins. Qualifying suppresses ADL and resolves it.

Because `CommandPtr` is move-only, composing a child consumes it — the "one
command in two compositions" mistake the Java scheduler has to detect at runtime
cannot be expressed here at all.

### Field2d Visualization

```cpp
#include <bline/BLineField.hpp>
#include <wpi/smartdashboard/Field2d.hpp>

wpi::Field2d field;

// Generated, stable name per (field, path) pair.
std::string objectName = bline::BLineField::DrawPath(&field, myPath);

// Or choose the display slot yourself. BLine appends "Trajectory" if needed.
bline::BLineField::DrawPath(&field, "ScoreTwo", myPath);
```

One difference from Java, forced by the language: the generated-name registry is
keyed on the path's address, where Java uses a `WeakHashMap`. Entries are
retained until `bline::BLineField::ClearAutoNames()`, and an address freed and
reused by another path inherits its display slot. The consequence is a lost
drawing rather than a wrong one — the same thing that happens when two paths are
given the same explicit name — but pass an explicit name, or keep paths in named
variables rather than temporaries, to avoid it entirely.

## Python

[RobotPy bindings](README-python.md) for the C++ line, generated with
[semiwrap](https://github.com/robotpy/semiwrap) and laid out the way
[robotpy-rev](https://github.com/robotpy/robotpy-rev) is.

```bash
pip install robotpy-bline
```

```python
import bline
from wpimath import PIDController

builder = bline.FollowPath.Builder(
    drive,
    lambda: drive.get_pose(),
    lambda: drive.get_robot_relative_speeds(),
    lambda speeds: drive.drive_robot_relative(speeds),
    PIDController(5.0, 0.0, 0.0),   # translation
    PIDController(3.0, 0.0, 0.0),   # rotation
    PIDController(2.0, 0.0, 0.0),   # cross-track
)
builder.with_default_should_flip()

auto_command = builder.build(bline.Path("myPath"))
```

The path model, the JSON loader, `FlippingUtil`, `ChassisRateLimiter` and
`BLineField` are bindings onto the C++ line. `FollowPath` and `BLineCommands`
are a Python port instead, because they are built on `wpi::cmd` and RobotPy's
commands2 is a pure-Python implementation with no C++ library to link against;
`bline.FollowPath` is an ordinary `commands2.Command`. The port is checked
against the same Java-generated golden traces the C++ line is. See
[README-python.md](README-python.md) for the full mapping and the details.

## Performance

BLine has been validated with randomized Monte Carlo trials in a WPILib physics
simulation, using Theta* for initial pathfinding and an Artificial Bee Colony
(ABC) optimizer to benchmark the system against PathPlanner.

| Measurement | Result |
| --- | --- |
| Path computation time | **97% reduction** |
| Cross-track error at waypoints | **66% reduction** |
| Total path tracking time | **2.6% decrease** compared to PathPlanner |

Read the **[full white paper](https://docs.google.com/document/d/1Tc87YKWHtsEMEvmVDBD1Ww4e7vIUO2FyK3lwwuf-ZL4/edit?usp=sharing)**.

## Build From Source

```bash
./gradlew build
```

This builds both languages: the Java library and its JUnit suite, and the native
`BLine` library and its Catch2 suite for every platform the local toolchain can
target. It needs JDK 25 and the WPILib 2027 Alpha 7 C++ toolchain.

**On Windows this requires Visual Studio 2026** (MSVC toolset 14.51 or newer), or
its Build Tools with the x64 C++ workload. Visual Studio 2022 is not sufficient
at any patch level: Alpha 7's prebuilt `catch2.lib` was compiled with MSVC
14.51 and calls standard-library helpers that no VS 2022 toolset provides, so the
native test executable will not link. The `BLine` library itself compiles and
links fine under VS 2022 — only its own test binary does not — so consuming
BLine is unaffected; this is a requirement for building BLine from source.

The native sources live in `src/main/native/{cpp,include}` and
`src/test/native/cpp`; no Java source moved. Cross-compiling a single platform,
as CI does:

```bash
./gradlew build -Ponlylinuxsystemcore
```

Check the staged Maven tree against the vendordep manifest, which is what CI does
on every platform leg:

```bash
./gradlew verifyMavenTree
```

Releasing is a separate checklist — see [RELEASE.md](RELEASE.md).

### API Reference

Generate the Java reference locally:

```bash
./gradlew javadoc
# Open build/docs/javadoc/index.html
```

Generate the C++ reference locally:

```bash
./gradlew doxygen
# Open build/docs/doxygen/html/index.html
```

`doxygen` needs [Doxygen](https://www.doxygen.nl/) on `PATH`; it is deliberately
not part of `./gradlew build`, because Doxygen is not part of the WPILib
toolchain and requiring it would stop a contributor who can compile the library
from building it. The configuration treats an undocumented public header entity
as an error, so the reference stays complete.

Published API reference: **[Javadoc](https://edanliahovetsky.github.io/BLine-Lib/)**
(stable WPILib 2026 only). GitHub Pages for this repository is served from
`main:/docs` and remains the stable surface; the 2027 line's Java and C++
references are generated by CI on every run and attached to the run as the
`api-reference` artifact. Compatibility artifacts also retain their own Java 25
Javadoc and sources jars, and the C++ half publishes headers and sources zips;
see the [WPILib 2027 guide](WPILIB_2027.md).

## Troubleshooting

If another robot repo consumes your local `BLine-Lib` checkout (for example via
`includeBuild`) and you run `./gradlew clean` in this repo, rebuild the jar
before the robot repo packages or runs simulation.

```bash
./gradlew jar
```

This regenerates `build/libs/BLine-Lib-<version>.jar` for downstream fat-jar
tasks.

## License

BSD 3-Clause License. See [LICENSE](LICENSE).
