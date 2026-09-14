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
2. In WPILib VS Code, run **WPILib: Manage Vendor Libraries** and choose
   **Install new libraries (online)**.
3. Install this compatibility manifest:

   ```text
   https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/wpilib-2027/BLine-Lib-2027.json
   ```

4. Confirm the project resolves BLine-Lib and
   `org.wpilib.commandsv2:commandsv2-java:2027.0.0-alpha-7`, then compile the
   robot project.

The manifest declares `wpilibYear` as `2027_alpha7`, matching the WPILib tooling
identifier and local installation directory of the Alpha 7 release. Alpha 6
required the mismatched `2027_alpha5` identifier; Alpha 7 does not, so the
manifest now names its own alpha. The 2026 and 2027 manifests retain the same
BLine UUID, so WPILib treats them as the same library and they cannot coexist in
one robot project.

Alpha 7 vendordeps are not compatible with Alpha 6, so
`v0.9.1-wpilib2027.alpha06.01` is superseded rather than supported in parallel.

The current manifest resolves BLine-Lib from exact immutable tag
`v0.9.1-wpilib2027.alpha07.01`. A separate Human acceptance pass installs this
same tagged vendordep in a pristine project before any GitHub Formal Release is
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

Alpha and beta GitHub Releases are prereleases. A tag, JitPack build, or
development-branch push alone is not a Formal Release.

## Validation evidence

Both maintained lines run parity tests through BLine's public API using real
path JSON and the real Commands v2 scheduler. The coverage includes field
geometry and flipping, constraints, and defaults. GitHub Actions also runs
`build publishToMavenLocal` on pushes and pull requests: Java 17 with WPILib
2026 on `main`, and Java 25 with WPILib Alpha 7 on `wpilib-2027`. These
informational workflows are not required protection checks.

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
clean-consumer compile and RobotCode run are outstanding. The Tagged candidate
is verified separately through its exact public coordinate before Human
acceptance.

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
stable WPILib 2026 documentation surface. Compatibility artifacts still include
their Java 25 sources and Javadoc jars so the exact compatibility API can be
inspected without replacing the stable site.
