# BLine-Lib for WPILib 2027 Alpha 7

The `wpilib-2027` branch adapts BLine-Lib 0.9.1 to
WPILib `2027.0.0-alpha-7` and Java 25. It is a compatibility line for the same
BLine path behavior, not an independent feature fork. The stable, default
release line remains [`main`](https://github.com/edanliahovetsky/BLine-Lib)
for WPILib 2026.

This line uses **Commands v2 only**. Commands v3 is not supported.

## Install the Tagged candidate

The current vendordep resolves the immutable Tagged candidate
`v0.9.1-wpilib2027.alpha07.01`. This candidate is available for exact public
installation and Human acceptance, but it is not yet a GitHub Formal Release.

1. Remove the stable BLine vendordep and any Commands v3 vendordep from the
   robot project.
2. Install the **Commands v2** vendordep if the project does not already have it:
   **WPILib: Manage Vendor Libraries → Install new libraries (offline) →
   CommandsV2**. BLine declares it under `requires`, so the build fails naming it
   otherwise.
3. In WPILib VS Code, run **WPILib: Manage Vendor Libraries** and choose
   **Install new libraries (online)**.
4. Install this compatibility manifest:

   ```text
   https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/wpilib-2027/BLine-Lib-2027.json
   ```

5. Confirm the project resolves BLine-Lib and
   `org.wpilib.commandsv2:commandsv2-java:2027.0.0-alpha-7` (or
   `commandsv2-cpp` in a C++ project), then compile the robot project.

Artifacts resolve from BLine's own Maven repository, served from the generated
`maven` branch of this repository:

```text
https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/maven/
```

JitPack is no longer an install path for this line. JitPack cannot build or
publish the native zips the C++ half needs, so the 2027 line publishes a real
Maven tree instead. The coordinates changed with it:

| Before | Now |
| --- | --- |
| `com.github.edanliahovetsky:BLine-Lib:v0.9.1-wpilib2027.alpha07.01` | `org.bline:BLine-Lib-java:0.9.1-wpilib2027.alpha07.01` |
| (none) | `org.bline:BLine-Lib-cpp:0.9.1-wpilib2027.alpha07.01` |

The leading `v` is gone from the dependency version because it was a JitPack tag
reference, not a Maven version. The Git tag keeps its `v` prefix. This rename is
breaking for anyone already consuming the 2027 line by Gradle coordinate; it is
not breaking for anyone installing through the vendordep, which is the supported
path. The 2027 line has no Formal Release yet, so this is the last point at
which the rename is free.

The manifest declares `wpilibYear` as `2027_alpha7`, matching the WPILib tooling
identifier and local installation directory of the Alpha 7 release. Alpha 6
required the mismatched `2027_alpha5` identifier; Alpha 7 does not, so the
manifest now names its own alpha. The 2026 and 2027 manifests retain the same
BLine UUID, so WPILib treats them as the same library and they cannot coexist in
one robot project.

Alpha 7 vendordeps are not compatible with Alpha 6, so
`v0.9.1-wpilib2027.alpha06.01` is superseded rather than supported in parallel.

The manifest resolves BLine-Lib at the exact immutable version
`0.9.1-wpilib2027.alpha07.01`, published by CI from the Git tag
`v0.9.1-wpilib2027.alpha07.01`. A separate Human acceptance pass installs this
same vendordep in a pristine project before any GitHub Formal Release is
authorized.

## Migrate from the stable line

Keep the same path JSON, BLine constraints, field-flipping choices, and
Commands v2 scheduling model. The compatibility work preserves BLine-owned
behavior and defaults; it does not add compatibility features or deliberate
behavior changes.

WPILib 2027 moves Java packages from `edu.wpi.first` to `org.wpilib`. Update
your robot-project WPILib imports accordingly. For example:

```java
import org.wpilib.math.controller.PIDController;
import org.wpilib.command2.Command;
```

BLine's public package remains `frc.robot.lib.BLine`. Review compiler errors
for other upstream WPILib type or package changes in your robot code, and keep
the robot project on Java 25.

### Moving a robot project from Alpha 6 to Alpha 7

Alpha 7 moved several symbols this line depends on. Robot code using the same
symbols needs the same edits:

| Alpha 6 | Alpha 7 |
| --- | --- |
| `org.wpilib.math.util.Pair` | `org.wpilib.util.Pair` (moved from wpimath to wpiutil) |
| `Rotation2d.kZero`, `Rotation2d.kPi` | `Rotation2d.ZERO`, `Rotation2d.PI` |
| `SmartDashboard.putData("Field", field)` | `TunableRegistry.publish("Field", field)`, or `Telemetry.log("Field", field)` for a snapshot |
| `Field2d` as `Sendable` / `NTSendable` | `Field2d` implements `TelemetryLoggable`, `ComplexTunable`, `AutoCloseable` |
| Jackson on the runtime classpath | `io.avaje:avaje-jsonb` |

WPILib Alpha 7 artifacts publish to
`https://frcmaven.wpi.edu/artifactory/release/`. The `release-2027` repository
stops at Alpha 6.

Note one naming inconsistency: the Gradle coordinate is
`org.wpilib.tunables:tunables-java` (plural) while the package is
`org.wpilib.tunable` (singular).

## Compatibility versioning

Compatibility releases retain the shared BLine base version and add a
zero-padded WPILib alpha and compatibility revision:

```text
v0.9.1-wpilib2027.alpha07.01       immutable Git tag
0.9.1-wpilib2027.alpha07.01        vendordep version
```

The leading `v` is omitted from the vendordep version because WPILib compares
that field as a version. A compatibility-only rebuild increments the final
two-digit revision. A later WPILib alpha increments the two-digit alpha field.
Failed candidate tags remain immutable, so a retry receives the next revision.

Alpha and beta GitHub Releases are prereleases. A tag, a CI publish to the
`maven` branch, or a development-branch push alone is not a Formal Release.

Java and C++ release together: one version, one tag, one vendordep manifest, one
CI release job. A C++ build failure on any of the five published platforms blocks
the Java release too. That coupling is deliberate, not incidental.

## The C++ line

The vendordep declares `cppDependencies` alongside `javaDependencies` under the
same UUID, so a single install serves both languages: GradleRIO resolves only the
half matching the robot project's language. The install steps above are the same
for a C++ project.

**The C++ library is complete at this version.** Every part of the Java library is
ported — the leaf utilities, the path model, JSON loading, the `FollowPath`
tracking command, and the `BLineField` / `BLineCommands` integration helpers — and
it builds, links, tests and publishes for all five platforms (`linuxsystemcore`,
`linuxarm64`, `linuxx86-64`, `windowsx86-64`, `osxuniversal`). `CPP_PORT_PLAN.md`
records how the two implementations are held to the same behavior: shared parity
fixtures, ported test suites, and golden traces the two languages replay against
each other.

What is outstanding is acceptance, not implementation. No C++ robot project has
installed this vendordep and deployed to Systemcore hardware; see
[Validation evidence](#validation-evidence).

The C++ headers install under the `bline/` prefix rather than the Java line's
`frc.robot.lib.BLine` package path, because vendordep headers land in a shared
include directory in the robot project and need a prefix that will not collide
with team code. Everything is in namespace `bline`. `<bline/BLine.hpp>` is an
umbrella header over the whole library.

The library is a **static** library (`sharedLibrary: false`, `libName: "BLine"`),
so its object code links into the robot program and nothing extra is deployed.
The manifest also names a `sources` classifier, so a debugger can step into BLine
in a robot project the same way it steps into WPILib.

### The Commands v2 requirement is now enforced

BLine's public API is built on Commands v2 in both languages, so the manifest
declares the Commands v2 vendordep under `requires`. Two consequences:

- A robot project without it fails at Gradle configure time, naming Commands v2.
  Before, a Java project silently received `commandsv2-java` transitively through
  BLine's POM, and a C++ project failed at link time with unresolved `wpi::cmd`
  symbols and no indication of why.
- Installing BLine through **Install new libraries (online)** may show a warning
  that it could not install the required dependency automatically. That is
  expected: Commands v2 ships with WPILib as an offline vendordep and has no
  online manifest URL to fetch. Install it from **Install new libraries
  (offline)** and build again.

This is a behavior change for a Java project that was relying on the transitive
jar without the vendordep installed. It is the one deliberate compatibility break
in this release beyond the coordinate rename.

### Building the C++ half from source

`./gradlew build` builds both languages. On Windows this requires **Visual Studio
2026** (MSVC toolset 14.51 or newer) — see the README's *Build From Source*. The
C++ API reference is generated by `./gradlew doxygen`, which needs Doxygen on
`PATH` and is deliberately outside the `build` lifecycle.

## Validation evidence

Both maintained lines run parity tests through BLine's public API using real
path JSON and the real Commands v2 scheduler. The coverage includes field
geometry and flipping, constraints, and defaults.

GitHub Actions builds `main` with Java 17 and WPILib 2026. On `wpilib-2027` it
runs the dual-language build on every push and pull request: Java 25 and WPILib
Alpha 7 plus the native library and its Catch2 suite, across all five published
platforms, followed by a combine job that fails the run if any platform is
missing from the merged Maven tree. A release tag additionally publishes that
tree to the `maven` branch. These workflows are informational, not required
protection checks.

The Alpha 6 candidate's pre-publication compatibility dependency was compiled
from exact source commit `4dd378b77a0ec73d4c89efb752756728d138801a` in a clean
consumer with no Maven Local, composite build, or project dependency. A
local-only real WPILib 2027 RobotCode project then loaded a deployed BLine path
and scheduled `FollowPath` with Commands v2. Its final deterministic run passed
all five numeric assertions: DriverStation autonomous-enabled, finite output,
overall verdict, endpoint error `0.038710 m` within the `0.08 m` limit, and
stopped output exactly `0`. It recorded 82 samples over 1.592 seconds.

That RobotCode evidence was produced against Alpha 6 and does **not** carry over
to `v0.9.1-wpilib2027.alpha07.01`. The Alpha 7 candidate currently has the
library's own test suite green on `2027.0.0-alpha-7` and nothing more; its
clean-consumer compile and RobotCode run are outstanding.

The C++ half adds a second outstanding acceptance pass: installing this
vendordep in a pristine WPILib 2027 **C++** robot project, compiling against
`<bline/BLine.hpp>`, and deploying to Systemcore hardware. Neither language's
acceptance pass has been run against Alpha 7. The Tagged candidate
is verified separately through its exact public coordinate before Human
acceptance.

What *has* been verified offline, without a network or hardware:

- The manifest's `wpilibYear` matches the literal GradleRIO 2027.0.0-alpha-7 pins
  (`2027_alpha7`), which NativeUtils compares by exact string equality.
- Every UUID in the manifest is well formed, and the Commands v3 conflict entry
  names the UUID `CommandsV3.json` actually declares. It previously did not.
- The staged Maven tree matches the manifest coordinate for coordinate, including
  classifiers and checksums. `./gradlew verifyMavenTree` performs this check and
  CI runs it on every platform leg; see [RELEASE.md](RELEASE.md).

What that cannot cover is the hosting itself: that
`https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/maven/` serves those
paths once the `maven` branch exists, and that GradleRIO resolves them from a
real robot project. Both are part of the acceptance pass.

## Validation limits

The RobotCode harness integrates commanded chassis velocity into pose feedback
at a fixed 20 ms step. It proves that the real dependency installs, a real path
loads, Commands v2 schedules BLine, finite output reaches the endpoint within
the timeout, and output stops afterward.

It does **not** model drivetrain or module dynamics, traction, latency, sensor
noise, closed-loop drivetrain controllers, Systemcore hardware, or a physical
robot. It is not drivetrain-performance or real-robot validation.

## Documentation and artifacts

The generated BLine documentation site and published Pages Javadocs remain the
stable WPILib 2026 documentation surface. GitHub Pages for this repository is
served from `main:/docs`, so the 2027 line does not publish a reference site of
its own.

The compatibility artifacts carry the reference instead. The Java half publishes
its Java 25 sources and Javadoc jars; the C++ half publishes headers and sources
zips. CI additionally generates both references on every run — Javadoc and
Doxygen — and attaches them to the run as the `api-reference` artifact, so the
exact API of any commit can be read without replacing the stable site.

Locally:

```bash
./gradlew javadoc   # build/docs/javadoc/index.html
./gradlew doxygen   # build/docs/doxygen/html/index.html
```
