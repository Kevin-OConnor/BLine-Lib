# BLine-Lib C++ Port Plan

Plan for implementing BLine-Lib in C++ against WPILib 2027, delivered from this
repository alongside the existing Java line.

**Status:** Phases 0-6 complete. **The port is functionally done.** The Java
line runs on `2027.0.0-alpha-7` with its full test suite green, the repository is
on the vendor-template build, and the `BLine` native library builds, tests and
publishes alongside the jar. Every class is ported -- `FlippingUtil`,
`ChassisRateLimiter`, `Path`, `JsonUtils`, `FollowPath`, `BLineField` and
`BLineCommands` -- so a C++ robot program can load a path, follow it, draw it and
compose it into an autonomous routine. Correspondence is held by a golden-trace
harness that replays 271 scripted ticks through both lines, a leaf-utility
fixture, and behavior suites on both sides for everything structural. Only
phase 7 remains: manifest finalization, Maven hosting verification, the hardware
acceptance pass, Doxygen and the C++ documentation.

**Verification provenance:** the WPILib 2027 API facts in this document were
checked against `wpilibsuite/allwpilib` `main` (at `v2027.0.0-alpha-7`) and the
`2027` branch of `wpilibsuite/vendor-template`, not against release
documentation. Alpha APIs move between releases. Re-verify every symbol named
here against the exact alpha the project pins before writing code.

## Settled decisions

1. **Same repository.** The existing Java build converts from `java-library` +
   JitPack to GradleRIO + Maven, and the C++ sources live beside the Java
   sources in this repo.
2. **Both lines move to `2027.0.0-alpha-7`.** The Java line does not stay on
   alpha-6.
3. **Java and C++ always release together.** One version, one tag, one
   vendordep manifest, one CI release job.

---

## 1. The 2027 C++ target

2027 reorganizes C++ considerably more than it reorganizes Java.

| Concern | 2026 C++ | 2027 C++ |
| --- | --- | --- |
| Header root | `frc/...h` | `wpi/...hpp` — extension *and* folder changed |
| Geometry / kinematics / control | `frc::` | `wpi::math::` under `wpi/math/{geometry,kinematics,controller}/` |
| Commands v2 | `frc2::` | `wpi::cmd::` under `wpi/commands2/*.hpp` |
| wpilibc (Field2d, Timer, Filesystem, alliance) | `frc::` | `wpi::` under `wpi/{smartdashboard,system,driverstation}/` |
| Chassis speeds | `frc::ChassisSpeeds` (doubles) | `wpi::math::ChassisVelocities`, unit-typed: `wpi::units::meters_per_second_t vx, vy`, `wpi::units::radians_per_second_t omega`; `ToRobotRelative()` / `ToFieldRelative()` |
| Units | `units::` | `wpi::units::`, with the literal operators in `wpi::units::literals` |
| PID | `frc::PIDController` | `wpi::math::PIDController` — still raw `double`, now `constexpr` |
| JSON | `wpi::json` | `wpi::util::json` (wpiutil) |
| Alliance | `frc::DriverStation::GetAlliance()` | `wpi::MatchState::GetAlliance()` returning `std::optional<wpi::Alliance>` |
| Robot platform | `linuxathena` | `linuxsystemcore` |

`wpi::util::json` in wpiutil removes the need for a third-party JSON library;
the Java line's `com.googlecode.json-simple` dependency has no C++ counterpart.

### Build scaffold

From `wpilibsuite/vendor-template` branch `2027`:

- Plugins: `org.wpilib.NativeUtils:2027.14.3`,
  `org.wpilib.WPILibRepositoriesPlugin:2027.0.0`,
  `org.wpilib.GradleJni:2027.0.0`, `org.wpilib.GradleVsCode:2027.0.0`,
  plus the `cpp`, `java` and `google-test` Gradle plugins. (BLine substitutes
  `java-library` for `java`; see section 3.)
- `nativeUtils.addWpiNativeUtils()`, `nativeUtils.withCrossSystemCore()`,
  `nativeUtils.withCrossLinuxArm64()`.
- Platform set: `linuxsystemcore`, `linuxarm64`, `linuxx86-64`,
  `windowsx86-64`, `osxuniversal`.
- Vendordep `cppDependencies` entries use `headerClassifier: "headers"` and
  `sharedLibrary: false` (static library) by default.
- Source layout: `src/main/native/cpp`, `src/main/native/include`,
  `src/test/native/cpp`.
- Java version 25.

This list is **not sufficient for a vendordep that exposes a Command.** Phase 5
found that NativeUtils defines no dependency set for commandsv2 and GradleRIO
does not mention it either, so the C++ half of Commands v2 has to be declared by
hand. See "What Phase 5 actually found".

---

## 2. Phase 0 prerequisite: the alpha-7 migration

Moving to alpha-7 is not a version bump. Alpha-7's release notes state that
alpha-6 vendordeps are incompatible with alpha-7, so the existing
`v0.9.1-wpilib2027.alpha06.01` candidate is superseded regardless of the C++
work.

### Confirmed break sites in this tree

| Break | Sites |
| --- | --- |
| `Pair` moved wpimath to wpiutil: `org.wpilib.math.util.Pair` becomes `org.wpilib.util.Pair` | `Path.java:10`, `FollowPath.java:4`, `BehavioralCompatibilityTest.java:18`, `FollowPathTest.java:9`, `PathConstraintsTest.java:6` |
| `Rotation2d` constants now ALL_CAPS: `kPi` becomes `PI`, `kZero` becomes `ZERO` | `FlippingUtil.java:54`, `FlippingUtil.java:55`, `BLineField.java:123` |
| `SmartDashboard` deleted, replaced by the Telemetry / Tunables APIs | `BLineField.java:24` (Javadoc only), `README.md:146`, `README.md:149`. No library code depends on it — docs-only fix. |
| `Field2d` is no longer `Sendable` / `NTSendable`; it now implements `TelemetryLoggable, ComplexTunable, AutoCloseable` | `build.gradle` — drop the `compileOnly` / `testCompileOnly` `ntcore-java` workaround, add `telemetry-java` and `tunables-java` |
| `wpilibYear` must become `2027_alpha7` | `BLine-Lib-2027.json`; the `WPILIB_2027.md` paragraph explaining `2027_alpha5` becomes obsolete |

Note a naming inconsistency to resolve at pin time: `Field2d` imports
`org.wpilib.tunable.ComplexTunable` (singular package) while vendor-template
declares the Gradle dependency as `org.wpilib.tunables:tunables-java` (plural
artifact).

### What Phase 0 actually found

The five break categories above were all real and were fixed as described. Two
facts the plan did not anticipate, both confirmed against the alpha-7 artifacts:

- **Alpha 7 publishes to `https://frcmaven.wpi.edu/artifactory/release/`,** not
  `artifactory/release-2027`, whose newest wpimath is alpha-6. The repository
  URL in `build.gradle` had to change, not just `wpiVersion`.
- **Alpha 7 replaced Jackson with avaje-jsonb** (`io.avaje.json.*` /
  `io.avaje.jsonb.*`) across wpimath, wpilibj and tunables. No WPILib alpha-7
  jar references `com.fasterxml.jackson` at all. The `jackson-annotations`
  compile-only pin turned out to be unnecessary and was dropped outright; the
  `jackson-databind` test-runtime pin became
  `io.avaje:avaje-jsonb:3.14`, the version WPILib itself ships. Without it,
  `Field2d` fails class initialization with
  `NoClassDefFoundError: io/avaje/json/JsonException`.

This matters for the C++ side too: §1's claim that `wpi::util::json` removes the
need for a third-party JSON library should be re-verified against alpha-7's C++
tree before Phase 4, since the Java half of that story changed.

*Re-verified in Phase 4 and the claim holds:* `wpi/util/json.hpp` is present in
alpha 7's wpiutil and is sufficient. The Java line's avaje-jsonb switch turned
out to have no C++ consequence at all.

Resolved from the open question above: the artifact is
`org.wpilib.tunables:tunables-java` (plural) and the package is
`org.wpilib.tunable` (singular). Both spellings are correct; they simply differ.

`Timer.getTimestamp()` confirmed to still return `double` seconds, so
`FollowPath`'s timestamp supplier is unaffected by the nanosecond change.
`FieldObject2d.setPoses(List<Pose2d>)` survived the Telemetry rewrite.
`Alliance.RED`, `AllianceStationID.RED_1` and `MatchState.getAlliance()` are
unchanged. The only ALL_CAPS casualties in this tree were `Rotation2d.kZero`
and `Rotation2d.kPi`; `FieldSymmetry.kRotational` / `kMirrored` are BLine's own
enum and were deliberately left alone.

### Verify, do not assume

- Raw integer timestamps moved from microseconds to nanoseconds in alpha-7.
  `Timer.getTimestamp()` returns `double` seconds, so `FollowPath`'s timestamp
  supplier is probably unaffected — confirm directly.
- `FieldObject2d.setPoses` must survive the Telemetry rewrite; `BLineField`
  depends on it.
- Alpha-7 applied an ALL_CAPS sweep to constants and enum values across WPILib.
  `Alliance.RED` was already conformant; audit for others.

`commandsv2` remains a top-level module at alpha-7, so the "Commands v2 only"
stance in `WPILIB_2027.md` holds unchanged.

### Sequencing

Land the alpha-7 API migration **before** the build conversion, as its own
phase. `wpiVersion` can be bumped to `2027.0.0-alpha-7` in the existing
`build.gradle` without touching the build system, since that file already
resolves from frcmaven. Landing the API migration and the GradleRIO rewrite
together would make any test failure ambiguous between the two.

---

## 3. Build conversion

Converting to the vendor-template layout means the Java line inherits a native
build. Consequences:

- **JitPack goes away.** It cannot build or publish native zips. This removes
  `implementation 'com.github.edanliahovetsky:BLine-Lib:v0.9.1'` as an install
  path and forces a real Maven host. Least-effort options: a `gh-pages` Maven
  tree published from CI, or R2 behind the existing BLine Metrics Worker.
- **GroupId and artifact rename.** `com.github.edanliahovetsky:BLine-Lib`
  becomes something like `org.bline:BLine-Lib-java` plus
  `org.bline:BLine-Lib-cpp`, following the template's
  `${groupId}:${artifactId}-{java,cpp}` convention. This is breaking for the
  2027 line — but that line has no Formal Release yet, so this is the last
  moment it is free.
- **Source layout is already compatible.** Java stays at
  `src/main/java/frc/robot/lib/BLine/`; C++ slots into
  `src/main/native/{cpp,include}` and `src/test/native/cpp`. No Java file moves.
- **The hand-rolled test-natives plumbing is deleted.** The
  `wpilibTestNatives` configuration, the `extractWpilibTestNatives` task, and
  the `java.library.path` system property in `build.gradle` are all handled by
  the template. Net simplification.
- **CI runners must be modern.** Alpha-7 requires C++23 with MSVC 2026 or
  G++ 14.x, implying `ubuntu-26.04` / `windows-2026` images.
- ~~**Local toolchain is missing.**~~ Resolved in Phase 1: the WPILib 2027
  alpha-7 install is at `C:\Users\Public\wpilib\2027_alpha7`, not under
  `~/wpilib`, and it carries both the JDK 25 and the cross toolchains.
  `linuxsystemcore` and `windowsx86-64` build locally from it.
- **`main` divergence widens.** `wpilib-2027` already differs from `main` in 21
  files; after this the two share essentially no build configuration. Decide
  explicitly whether `main` still receives cherry-picks from this line, or
  whether the 2027 line becomes trunk once WPILib 2027 stabilizes.

### What Phase 1 actually found

The conversion landed as described. Every consequence above proved real except
the `main`-divergence question, which is still open. What the plan did not
anticipate:

- **The native test framework is Catch2, not GoogleTest.** WPILib 2027 drives
  native tests through the Gradle `google-test` plugin's test-suite model but
  links `catch2_static`, in both `vendor-template` and `allwpilib`. Only the
  Gradle plugin is called google-test. Phases 2, 5 and §7 were reworded.
- **The MSVC 2026 requirement in §3 is confirmed, and it is Catch2 that forces
  it.** Alpha 7's prebuilt `catch2.lib` was compiled with MSVC toolset
  `14.51.36231` out of `Microsoft Visual Studio/18/Enterprise`
  — Visual Studio 2026 — as its own embedded header paths show. It calls STL
  vectorization helpers (`__std_find_last_not_ch_pos_1`,
  `__std_find_first_not_of_trivial_pos_1`, `__std_find_last_not_of_trivial_pos_1`,
  `__std_regex_transform_primary_char`) that are absent from the `vs-2022-17.14`
  tag of `microsoft/STL`, the newest VS 2022 release, and absent from every
  library in a local `14.44.35207` install. A static library links its object
  code into the consumer, so those calls must resolve against the *consumer's*
  STL; WPILib's own shared libraries do not have this problem because their STL
  calls resolve inside their DLLs. That is why `BLine` itself builds under
  VS 2022 and only the test executable fails to link.

  The right runner label is `windows-2025-vs2026`. This plan's `windows-2026` is
  not a label that exists, and vendor-template's `windows-2025` is a different,
  still-current image that ships Visual Studio Enterprise 2022 17.14 and fails
  this link exactly as a local VS 2022 install does. `actions/runner-images`
  keeps both alive: `Windows2025-Readme.md` (VS 2022 17.14.37614.0) and
  `Windows2025-VS2026-Readme.md` (VS 2026 18.9.12120.119, MSVC runtime
  `14.51.36247`), both refreshed on the same date. `windows-latest` is ambiguous
  while that migration is in flight, so it is not used either. This also implies
  vendor-template's own Windows leg is not currently linking its Catch2 suite.

  The practical consequence for contributors: building or running the native
  tests on Windows requires Visual Studio 2026, or its Build Tools, with the
  x64 C++ workload. VS 2022 is not sufficient at any patch level.

  Confirmed from both directions. Installing Visual Studio Community 2026
  (18.10, MSVC `14.51.36231` — the same toolset that built `catch2.lib`) put all
  four symbols into `msvcprt.lib` / `libcpmt.lib`, and the Windows native test
  executable then linked and ran clean in both debug and release.
- **Maven hosting is the `maven` branch over raw.githubusercontent**, not
  gh-pages. GitHub Pages is already live for this repository from `main:/docs`
  serving the Javadoc, so a gh-pages Maven tree would have meant repointing the
  Pages source and relocating the Javadoc publish. A dedicated orphan `maven`
  branch served at
  `https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/maven/` needs
  neither, and no external service. The groupId is `org.bline`.
- **The template's plain `java` plugin is not enough.** BLine exposes Commands
  v2 on its public API and `PublicationMetadataTest` asserts consumers receive
  it transitively, so the build keeps `java-library` and the java publication
  keeps `from components.java` rather than the template's bare `artifact jar`.
  The template's publication would have shipped a POM with no dependency block
  at all.
- **The vendordep manifest stays literal.** §4 assumed the template's
  `${version}` expansion. `BLine-Lib-2027.json` is the file consumers install
  from the branch by raw URL, so it can never contain unexpanded placeholders
  and is not generated from a template. `Vendordep2027Test` asserts that the
  manifest's Java and C++ halves carry the same group and version, so the two
  cannot drift apart; the Gradle project version is bumped alongside them by
  hand at release time. The C++ sources carry no version literal of their own —
  duplicating it there bought nothing the manifest does not already state.
- **`test.workingDir` had to stay at the project root.** The template points it
  at the native test install directory so Windows resolves dependent DLLs from
  the working directory. BLine's Java tests read repo-relative files, so the
  build prepends that directory to `PATH` instead.
- **The Java suite runs against the *debug* native install, and the HAL probe
  had to learn the debug naming.** WPILib's debug artifacts carry a `d` suffix
  on the core libraries — `wpiutild.dll`, `libwpiutild.so` — while the JNI shims
  keep undecorated names in both build types. `BLineCommandsTest` probed
  `java.library.path` for `wpiutil` before running its scheduler tests, so
  against the debug install it silently skipped six tests with "WPILib HAL
  runtime is not available" while the suite still reported zero failures.

  The build keeps vendor-template's debug binding, so that a JNI-level crash in
  the Java suite is debuggable, and `isLibraryOnPath` now accepts either
  spelling via `System.mapLibraryName(name + "d")`, which applies the platform
  prefix and extension correctly on all three platforms. Accepting both rather
  than only the debug name keeps the probe honest if the build is ever pointed
  at a release install.

  The wider lesson: this suite degrades to *skips*, not failures, when the
  natives are wrong. A green "0 failures" is not sufficient evidence that it
  ran — CI should watch the skip count too.
- **Java tests now require a working C++ toolchain.** Deleting the hand-rolled
  `wpilibTestNatives` plumbing means the Java `test` task takes its
  `java.library.path` from the native test install directory, so a contributor
  who cannot build the native test executable cannot run the Java suite either.
  This is the template's design and it is what makes the lockstep gate real, but
  it is a contribution-friction cost the plan did not price in.
- **`javaVersion` cannot be an `ext` property.** Inside a `JavaCompile`
  configuration closure the name resolves against the task and yields a
  `JavaVersion`, not an `int`, so `options.release` rejects it. It has to be a
  script-local, exactly as the template writes it.
- **No JNI means no driver half.** The template's `VendorDriver`
  `JniNativeLibrarySpec`, its symbols file, its `-driver` artifact and its
  `jniDependencies` entry are all dropped. `jniDependencies` stays an empty
  array, and a test asserts it.

Published-artifact shape, verified locally: the static library lands as
`windows/x86-64/static/BLine.lib` and `linux/systemcore/static/libBLine.a`,
matching `libName: "BLine"`; headers land at `bline/BLine.hpp`; and
NativeUtils emits four classifiers per platform — `<platform>`,
`<platform>debug`, `<platform>static`, `<platform>staticdebug`.

Verified locally on Windows with the full build and no task exclusions: the
`BLine` library, the Catch2 executable (linked and run, debug and release), the
Java suite at 79 tests with zero skips and zero failures against the debug
natives, and the complete Maven tree. `linuxsystemcore` cross-compiles and
links; its test binary cannot execute on a Windows host, so Gradle skips the
run.

Still unverified, and the reason Phase 1's exit criterion is only partly met:
`linuxx86-64` and `osxuniversal` have no host here, the `maven` branch does not
exist until CI runs on a release tag, and no pristine C++ robot project has
installed the vendordep. Those need a CI run and the Phase 7 acceptance pass.

---

## 4. Lockstep release mechanics

- One Git tag drives one CI release job producing: the Java jar, the C++
  headers / sources / binaries zips for all five platforms, and the vendordep
  JSON with `${version}` substituted (the template already performs this
  substitution).
- Extend `BLine-Lib-2027.json` with `cppDependencies` under the **same UUID**.
  GradleRIO resolves only the dependencies matching the robot project's
  language, so a single install serves both. Use `libName: "BLine"`,
  `headerClassifier: "headers"`, `sharedLibrary: false`, and
  `binaryPlatforms: ["linuxsystemcore", "linuxarm64", "linuxx86-64",
  "windowsx86-64", "osxuniversal"]`.
- **A release is invalid unless all five platforms built.** Make this a hard CI
  gate rather than a convention: lockstep means a C++ build failure blocks the
  Java release too.
- Versioning in `WPILIB_2027.md` becomes `v0.9.1-wpilib2027.alpha07.01`, and
  its "Validation evidence" section gains a C++ acceptance pass — installing
  the vendordep in a pristine C++ robot project and deploying to hardware —
  alongside the existing Java pass.
- Add C++ coverage to the `PublicationMetadataTest` / `Vendordep2027Test`
  equivalents so the two halves of the manifest cannot drift.

---

## 5. Port scope

| File | Java LOC | Difficulty | Why |
| --- | --- | --- | --- |
| `FlippingUtil` | 177 | Trivial | Pure math, no state |
| `ChassisRateLimiter` | 125 | Easy | One function; `ChassisVelocities` is now unit-typed |
| `BLineCommands` | 233 | Medium | The C++ `Commands` API shape differs substantially from Java's |
| `BLineField` | 160 | Medium | `WeakHashMap` has no C++ equivalent |
| `JsonUtils` | 735 | Medium | Rewrite onto `wpi::util::json`; drops the json-simple dependency |
| `Path` | 1654 | Hard | Sealed interfaces, records, `Optional`, static mutable defaults |
| `FollowPath` | 1584 | Hard | The tracking algorithm; parity-critical |
| Tests | 2218 | — | Port to Catch2 |

---

## 6. Port design decisions

**D1 — `PathElement` representation.** Java uses a sealed interface over four
records with `instanceof` pattern matching on nearly every line of
`FollowPath`. Model this as
`std::variant<TranslationTarget, RotationTarget, Waypoint, EventTrigger>` and
translate `instanceof X x` to `std::get_if<X>(&e)`. This mapping is close to
mechanical and preserves the control flow's readability. Inheritance plus
`dynamic_cast` would also work but is slower and less clear here.

**D2 — Units at the boundary only.** Keep every internal computation in raw
`double`, matching Java exactly (and `PIDController` is double-based anyway).
Convert only where `ChassisVelocities` is read or written: `.value()` on the
way in, `units::meters_per_second_t{x}` on the way out. Unit-typing the
internals would be more idiomatic C++ but would silently change rounding
behavior in places and make parity verification much harder.

**D3 — Static mutable state.** Three globals need a thread-safety story:
`Path::defaultGlobalConstraints`, the `FollowPath` event-trigger registry, and
the rotation-override supplier. Use function-local statics guarded by a
`wpi::mutex`. The override supplier needs a real mutex or atomic, since Java's
`volatile` means something C++'s `volatile` does not.

Note that `Path.defaultGlobalConstraints` is *assigned* inside the `Path`
instance constructor — any `Path` construction mutates process-global state.
Preserve this for parity, but document it as a hazard.

**D4 — `FollowPath` as a command.** Derive from
`wpi::cmd::CommandHelper<Command, FollowPath>` so ownership transfer works, and
have `Builder::Build(Path)` return `wpi::cmd::CommandPtr` rather than the
concrete type.

**D5 — `BLineField` identity map.** The Java code uses
`WeakHashMap<Field2d, WeakHashMap<Path, String>>` to auto-name field objects
without leaking. C++ has no weak-key map. Options: key on `Field2d*` / `Path*`
in a plain map (leaking a few bytes per path, bounded and acceptable for robot
lifetime), or drop the no-name overload and require explicit names.
Recommendation: the plain map plus a documented lifetime note. `Field2d` is now
`AutoCloseable` in 2027, which makes the lifetime question slightly sharper.

*Settled in Phase 6: the plain pointer-keyed map, plus a public
`ClearAutoNames()` to release it.* A third option -- keying on the path's
geometry, which can never dangle -- looked better until
`automaticallyNamedPathReusesNameForSamePathInstance` ruled it out: that test
mutates a path between draws and requires the same name back, which only identity
keying gives. See "What Phase 6 actually found".

**D6 — Diagnostics.** `java.util.logging` has no direct analog. Route the
roughly twenty warning sites through one internal `bline::detail::Warn(...)`
shim over `std::print` to stderr (2027 replaced `fmt::format` with
`std::format`) or `wpi::util::Alert`. Never throw from `Execute()`.

*Landed in Phase 3*, earlier than planned, because `Path` has warning sites. It
is `wpi::util::Alert`, in `bline/Alerts.hpp`; the `std::print`-to-stderr half of
this decision is withdrawn.

An earlier draft routed warnings to stderr behind an installable handler, on the
belief that `Alert` needed the NetworkTables stack up and so could not be used
from a `Path` constructor at startup. **That belief was wrong.** The alert
backend lives entirely in wpiutil (`WPI_CreateAlert` and friends in
`wpi/util/Alert.h`), needs nothing started first, and works in a bare Catch2
process -- which the suite now demonstrates rather than assumes. stderr was the
worse choice on its own merits too: it reaches a console nobody is watching
during a match, where an alert reaches the driver's dashboard ranked by urgency.

Two consequences worth carrying into phase 5. An alert is a *condition*, not an
event: it has a stable id, text that can change, and it persists until cleared.
So each diagnostic gets one alert keyed by id, repeating it updates the text
rather than accumulating duplicates, and `bline::ClearAlerts()` exists for a
program that rebuilds its paths between routines. And `Alert` forces a severity
choice that `java.util.logging` did not -- there is no "warning" level. Phase 3
maps a path that cannot be followed to HIGH and a constraint the library worked
around to MEDIUM, which is a distinction the Java line does not draw.

**D7 — Errors.** Java throws `IllegalArgumentException` /
`IllegalStateException` from constructors and from `getStartPose`. C++ robot
code should not throw across the scheduler. Keep throws in constructors and
builders, where failure is construction-time and therefore match-safe. Decide
deliberately about `getStartPose`, since `FollowPath::Initialize()` calls it.

*Closed in Phase 5.* `GetStartPose` keeps Java's throw. With `Initialize()`
written, the throw turns out to be reachable only for a path that is invalid --
which `Initialize()` already returns early on -- or one with elements but no
translation target, which is a construction-time mistake rather than a match-time
condition. Nothing in `Execute()` throws.

**D8 — Naming.** `namespace bline`, headers under `include/bline/`. The Java
package is `frc.robot.lib.BLine`, which is the robot project's own namespace;
do not replicate that in C++, because vendordep headers land in a shared
include directory and need a distinct prefix.

**D9 — Vendordep manifest.** One manifest, same UUID, both languages. See §4.

**D10 — Artifact hosting.** See §3.

### `BLineCommands` is not a mechanical port

The C++ Commands v2 API differs enough to change the signatures:

- `Commands::Select` is variadic over `std::pair<Key, CommandPtr>` rather than
  taking a `Map<K, Command>`.
- `Commands::Defer` takes `wpi::util::unique_function<CommandPtr()>`.
- `CommandPtr` is move-only, so `proxyAll` becomes a sequence of moves.
- The group factories already consume `CommandPtr&&`, so the C++ version
  collapses to a thin variadic template applying `.AsProxy()` to each argument.

The event-trigger registry also needs an ownership decision: Java holds a bare
`Command` reference and schedules it repeatedly. C++ must own a `CommandPtr`
and schedule the underlying `Command*`.

---

## 7. Parity strategy

This is the highest-value part of the project. `BehavioralCompatibilityTest`
and the `src/test/resources/behavior-parity/` fixture already exist; extend
them into a cross-language golden-trace harness.

1. Add a Java test-only mode that runs `FollowPath` against a scripted
   pose / velocity sequence and dumps every per-tick intermediate
   (`translationElementIndex`, `segmentProgress`, `crossTrackError`,
   `targetRotationRad`, output `vx` / `vy` / `omega`, and so on) as JSON. The
   existing logging consumers already expose almost all of these.
2. Commit those traces as fixtures.
3. The C++ Catch2 suite replays the same input sequence and asserts each
   field to a tight tolerance. Start at `1e-9` and loosen only where the cause
   can be named.

The existing JSON path fixtures should also be reused unchanged: the same files
must produce the same `Path` in both languages.

### Numeric hazards

- ~~`Math.clamp` (Java 21+) and `std::clamp` differ when `min > max` and in NaN
  propagation.~~ Resolved in Phase 2 with `bline/detail/JavaMath.hpp`, then
  **superseded in the alpha-7 re-port**: the header is gone and the library uses
  `std::clamp` / `std::min` / `std::max` directly. See "Reverting JavaMath"
  below.
- `SEGMENT_EPSILON = 1e-6` is compared against a *length* in some places and
  against a *squared* length in `calculateSegmentProjectionT`. This is arguably
  a latent bug; parity requires porting it exactly as-is. File it separately
  rather than fixing it during the port.
- `Math.signum` versus `std::copysign` or a manual sign in
  `applyMinimumMagnitude` — the zero case matters.
- `MathUtil.angleModulus`: confirm the C++ equivalent's name and its exact
  branch behavior at plus or minus pi.
- ~~`ChassisRateLimiter.limit` mutates the caller's `omega` through the parameter
  reference in Java.~~ Verified in Phase 2: taking it by `const&` is
  unobservable. See "What Phase 2 actually found" below.
- `FollowPath.execute()` calls `poseSupplier.get()` three separate times per
  tick. Preserve the call count: a supplier reading a live pose estimator can
  return different values across those calls.

### What Phase 2 actually found

The two leaf utilities ported almost mechanically. The parity work around them
did not, and it is where every finding below came from.

- **There were no Java tests to port.** The phase description says "with their
  Java tests ported to Catch2"; neither `FlippingUtil` nor `ChassisRateLimiter`
  had a dedicated test on the Java side. Their only coverage was incidental,
  through `BehavioralCompatibilityTest`'s field-default assertions and
  `FollowPathTest`'s flip and mirror cases. Phase 2 therefore wrote first-party
  tests for *both* lines rather than translating existing ones, and the "fixture
  vectors" the exit criterion refers to had to be built too.

- **The golden-trace harness starts here, not in phase 5.** The shape §7
  describes is already in place, scaled down to leaf utilities:
  `src/test/resources/parity/leaf-utilities.txt` records input vectors and the
  outputs the Java line produces for them, with every number written as a
  hexadecimal double so the file round-trips bit-exactly.
  `LeafUtilityParityFixtureGenerator` writes it, reachable as
  `./gradlew regenerateParityFixtures` and deliberately not wired into `build`;
  the Java `LeafUtilityParityTest` replays it and asserts bit-for-bit; the Catch2
  `LeafUtilityParityTest.cpp` replays the same file and asserts within a
  tolerance. The inputs live in exactly one place, so neither line can move
  without the other failing. Phase 5 should extend this file format rather than
  invent a second one.

  Deliberate asymmetry worth keeping: Java asserts bit-exact because Java
  generated the values, and only C++ gets a tolerance. Anything else would let a
  Java-side regression hide inside the tolerance meant for libm differences.

- **Measured agreement is far tighter than §7 budgeted for.** Re-run with the
  tolerance set to zero, exactly one of 1325 assertions fails: the diagonal
  acceleration case, where `Math.sin(atan2(5, 5))` and MSVC's `std::sin` of the
  same argument differ by two units in the last place, about 2.5e-16 relative.
  Every flip, every mirror, every clamp and every other rate-limiter case is
  bit-identical across the two languages. The tolerance is set at `1e-12` —
  tighter than the `1e-9` §7 proposes as a starting point, and roughly four
  thousand times the only disagreement actually observed.

- **The harness paid for itself before it was finished: MSVC at `/O2` breaks
  `Math.max`'s signed-zero contract.** Java writes `Math.max` as one signed-zero
  check followed by `(a >= b) ? a : b`. Transcribed literally, that compiles
  under `/O2` — and under the default `/fp:precise`, with no fast-math anywhere
  in WPILib's argument list — into a `maxsd`, which returns its *second* operand
  whenever the operands compare equal or either is NaN. The release build then
  answered `-0.0` where Java answers `+0.0`, while the debug build was correct.
  `bline::detail::Max` and `Min` now settle NaN and the both-zero case before any
  comparison, so what the optimizer does with the remainder cannot change the
  answer.

  The second half of this is the more transferable lesson. The hand-written unit
  tests for exactly this behavior **passed in release the whole time**, because
  their literal arguments let the compiler evaluate the calls through the
  constexpr interpreter, which is correct. They were testing the constant
  folder, not the emitted code. They now launder every operand through a
  `volatile` before the call. Any future test asserting a floating-point identity
  the optimizer is allowed to disturb needs the same treatment — and it was the
  cross-language fixture, not the unit tests, that caught this.

- **`Math.clamp` has no safe C++ spelling, so it was reimplemented.**
  `bline/detail/JavaMath.hpp` carried bit-exact `Min`, `Max`, `Clamp` and
  `Compare`. `std::clamp` is undefined behavior where `Math.clamp` throws, and
  `std::fmin` / `std::fmax` return the non-NaN operand where Java propagates the
  NaN. The header was `constexpr` throughout and folded away. *Superseded in the
  alpha-7 re-port; see "Reverting JavaMath" below.*

  The D7 tension is real but narrow: `Limit` is called from `FollowPath.execute()`,
  and this port keeps Java's throw on a negative acceleration cap rather than
  inventing a divergence. Constraint values are validated when a `Path` is built,
  so reaching it is a programming error rather than a match-time condition.

- **Alpha 7's Java `Rotation2d` no longer stores its radian value.** It carries
  `m_cos` and `m_sin` only, and `getRadians()` is `atan2(m_sin, m_cos)` — exactly
  what the C++ class has always done. In 2026 the Java class also kept the raw
  constructor argument and returned it unnormalized, which would have made the
  two lines disagree by multiples of 2*pi on any rotation handed in outside
  (-pi, pi]. They do not. The fixture records rotations as a cosine/sine pair
  *and* as radians and asserts all three, so a release that reintroduces the
  asymmetry fails here rather than during the phase 5 trace comparison.

- **Units are `wpi::units`, not `units`,** with the literal operators in
  `wpi::units::literals`. §1's table said otherwise and has been corrected. The
  `gcem` functions the geometry classes use for `constexpr` support dispatch to
  `std::` at run time, so they are not a separate source of divergence.

- **§7's aliasing question about `ChassisRateLimiter.limit` resolves to "safe".**
  Java writes the clamped omega back through its parameter. Taking the argument
  by `const&` in C++ agrees on the return value on every path: after the clamp
  the function only reads `desiredSpeeds`, and both the `dt <= 0` early return
  and the normal return carry the clamped value out. The one caller in
  `FollowPath` assigns the result back over the same variable, so the mutation
  was unobservable even in Java.

- **One divergence was chosen rather than inherited.** Under mirrored symmetry
  and a feedforward array whose length is neither 2 nor 4, Java's
  `flipFeedforwards` returns the caller's own array, and `flipFeedforwardYs` then
  negates it in place — mutating its input. The C++ signature takes
  `std::span<const double>` and returns a fresh `std::vector<double>`. Nothing in
  either line calls these functions and no trace can depend on them, so
  reproducing an aliasing bug in a brand-new API bought nothing. Both the header
  and a Catch2 case state it. The Java-side bug should be filed separately, like
  `SEGMENT_EPSILON`.

- **`FlippingUtil`'s three globals use atomics, not D3's mutex.** They are
  independent scalars read on every flip, and Java reads each of them separately
  too, so one lock spanning all three would impose an atomicity the Java line
  never had. D3's mutex still stands for the `Path` and `FollowPath` globals,
  which have genuine multi-field invariants.

- **Build changes, both small.** The test suite's source set gained
  `exportedHeaders` over `src/test/native/cpp` so the test translation units can
  share a support header instead of each redeclaring the global-state guard, and
  `regenerateParityFixtures` was added. The placeholder `bline::IsLinked()` is
  gone; `bline/BLine.hpp` is now an umbrella header and `LinkageTest` proves
  linkage by calling a real out-of-line symbol from each translation unit.

- **Contributor friction, carried over from phase 1 and worth writing down:**
  `JAVA_HOME` must point at `C:\Users\Public\wpilib\2027_alpha7\jdk`. With any
  older JDK the build fails at `:compileJava` with "release version 25 not
  supported" long before it reaches anything C++.

Verified locally on Windows with the full `build` and no task exclusions: the
Java suite at 82 tests with zero skips and zero failures, and the Catch2 suite at
32 cases and 1666 assertions in **both** debug and release — the release run
matters here, and running only one build type would have missed the `maxsd`
defect. `linuxsystemcore` cross-compiles and links. The published header zip
carries `bline/BLine.hpp`, `bline/ChassisRateLimiter.hpp` and
`bline/FlippingUtil.hpp`. (It carried `bline/detail/JavaMath.hpp` too until the
alpha-7 re-port removed it.)

### Reverting JavaMath

`bline/detail/JavaMath.hpp` was deleted during the alpha-7 re-port. Every call
site now uses `std::clamp`, `std::min` and `std::max`; `Math.signum` survives as
a file-local helper in `TranslationGuidance.cpp`, its only consumer.

The header existed to reproduce three `java.lang.Math` behaviors that the `std::`
spellings get wrong: an inverted-bound clamp (Java throws, `std::clamp` is
undefined), signed-zero ordering in `min` / `max`, and NaN propagation when the
NaN is the *second* argument. Auditing every call site showed none of the three
is reachable:

- **Inverted clamp bounds.** Every clamp in the library is either over a literal
  interval (`0.0, 1.0`), over a symmetric `[-limit, limit]` whose limit is
  validated positive when a `PreparedPath` is built, or guarded by an explicit
  `low > high` test immediately above. The one public entry point that took raw
  unvalidated caps, `HolonomicRateLimiter::Limit`, got relying-on-clamp-to-throw
  replaced with an explicit `NonNegativeCap` check, so its documented
  `std::invalid_argument` contract and the test pinning it are unchanged.
  `TankRateLimiter::Limit`'s public overload already validated its limits.
- **Signed zero and NaN.** `Follower` rejects any non-finite pose, velocity or
  `dt` before the controllers run, and `PreparedPath` rejects non-finite
  constraints, so no NaN reaches a `min` / `max`. The remaining signed-zero
  differences are on operands that are immediately added, subtracted or
  multiplied, where -0.0 and +0.0 are interchangeable.

The `CLAMP`, `MIN` and `MAX` records were dropped from the leaf-utility parity
fixture at the same time. They pinned Java's `Math` semantics, which the C++ line
no longer claims; three of those rows (`min(+0.0, -0.0)`, `max(-0.0, +0.0)` and
either operation with NaN second) are cases `std::min` / `std::max` genuinely
answer differently. The `FLIP_*`, `MIRROR_*` and `RATE_LIMIT` records, which pin
behavior the library does still promise, are untouched and still match.

### What Phase 3 actually found

D1 and D3 both held up. The surprises were in the parts the plan did not have a
decision for.

- **D1 is better than "close to mechanical".** `std::variant` plus `std::get_if`
  maps onto Java's sealed interface and `instanceof` pattern matching exactly as
  §6 predicted, but it also deleted code the plan expected to port: because every
  element is a value type, Java's four per-element `copy()` methods and the deep
  copy inside `Path.copy()` are all just copy construction. Nothing was written to
  replace them.

  One ergonomic note for phase 5: reading an element through `std::get_if` yields
  a pointer into the variant, so mutating a path in place -- which `Flip` and
  `Mirror` do -- is a field assignment rather than Java's rebuild-and-`set(i, ...)`.
  That is shorter, and it removes the risk of dropping a field while rebuilding,
  which Java's `flip()` guards against only by being careful.

- **D3's mutex is the smaller half of the problem.** The lock was
  straightforward. What the plan called a hazard in passing deserves promoting:
  *every* `Path` constructor assigns the process-global defaults, `Copy()` goes
  through a constructor, and so copying a path silently re-points the defaults
  that every other live path resolves against. It is asserted on both sides now
  rather than only described, because it is exactly the kind of thing a future
  cleanup would "fix" on one side.

  It also bites the test suite directly. Catch2 runs every case in one process,
  so a test that builds a path with its own globals corrupts every later test;
  `GlobalConstraintsGuard` exists for the same reason `FieldConfigGuard` does.
  There is deliberately no way to restore the "never set" state, because the
  library offers no such API and no robot program would want one.

- **The Java line had no tests for any of this either.** Phase 2 found the leaf
  utilities untested; the path model is the same story one level up. `PathTest`
  is two cases, both about `getTranslations`, and `PathConstraintsTest` is three.
  Nothing covered `flip`, `undoFlip`, `mirror`, `getStartPose`,
  `getInitialModuleDirection`, `copy`, the element accessors, validation, or
  waypoint expansion -- that is, nearly everything phase 3 had to port.

  So the C++ port was written against a *reading* of `Path.java`, and a reading is
  not evidence. `PathBehaviorTest.java` now asserts the same 32 behaviors on the
  Java side. It found no discrepancies, which is the useful outcome: the reading
  was right, and it is now checked rather than believed.

- **Path parity is asserted twice, not generated once, and that is a deliberate
  step down from phase 2.** The leaf fixture works because its inputs and outputs
  are flat lists of doubles. The path model's outputs are structural -- which
  constraint type landed on which element, in what order, with which ordinal --
  and encoding that in a line-oriented fixture would cost more than it catches.
  Phase 5's golden-trace harness is the right place to solve it, and it should
  cover the resolved-constraint stream rather than only per-tick numbers.

- **Two Java behaviors are odd enough to be worth naming**, both preserved and
  both now asserted on both sides:
  - A path consisting of a single `EventTrigger` passes validation. The
    single-element check rejects only `RotationTarget`.
  - `getInitialModuleDirection(Supplier)` calls the supplier *before* it checks
    `isValid()`, so an invalid path still queries the robot pose and then
    discards the answer. That matters because the supplier usually reads a live
    pose estimator.

- **D6 landed here rather than in phase 5, and it is `wpi::util::Alert`.**
  `Path` has warning sites, so diagnostics could not wait.

  The first attempt got this wrong and is worth recording, because the mistake
  was a plausible-sounding assumption that nobody had checked: it built a custom
  shim writing to stderr behind an installable handler, on the belief that
  `Alert` required NetworkTables and so was unusable from a `Path` constructor at
  startup. It does not. The backend is `WPI_CreateAlert` and friends in
  wpiutil's `wpi/util/Alert.h`, with no dependency on NT, the HAL, or a running
  robot program -- `AlertsTest.cpp` now proves it by raising and reading one back
  in a bare Catch2 process. The custom shim was deleted.

  The replacement is `bline/Alerts.hpp`: a registry of alerts keyed by id, one
  per condition, published under the `BLine` group. Three things about Alert's
  model shape the code and should be carried into phase 5:

  - **An alert is a condition, not an event.** It persists once raised. So the
    library keeps one alert per diagnostic and updates its text on repeat rather
    than accumulating duplicates -- which is also forced, since `WPI_CreateAlert`
    rejects a second alert with the same group and id. `bline::ClearAlerts()`
    drops them, for a program that rebuilds paths between routines.
  - **Alert forces a severity choice `java.util.logging` did not.** There is no
    "warning" level. A path that failed validation is never followed, so the
    routine depending on it silently does nothing: HIGH. A constraint conflict
    the library worked around still runs the path: MEDIUM. The Java line draws no
    such distinction, and collapsing everything to one level would have thrown
    away the triage the API exists for.
  - **Alerts are released through `wpi::util::detail::CloseAlertHandle`,** in
    `ClearAlerts()` and in the registry's destructor. It frees the backend alert
    *and* leaves the `Alert` object holding an invalid handle, so the destructor
    that follows is a no-op -- which is the point: every alert is released at one
    explicit place and nothing is left that could reach the backend afterwards.
    Note it is the opposite of its neighbour `ReleaseAlertHandle`, which
    relinquishes ownership *without* freeing and so genuinely leaks the backend
    entry. The test asserts `WPI_GetNumAlerts()` returns to its baseline, which
    distinguishes released from merely deactivated.

    The teardown question this raises -- can the registry's destructor still
    reach the backend during static destruction? -- is answered by the link
    shape: BLine is a static library living in the robot program's own image,
    while wpiutil is shared (`wpilib_shared`) and unloads only after the
    executable's static destructors run. A fully static WPILib build would
    invalidate that, and is the first place to look if teardown ever crashes.

  One C++ detail worth recording because it will recur: `RaiseAlert(id, level,
  "a literal")` is ambiguous between a `std::string_view` overload and a
  `std::format_string<>` one -- both are user-defined conversions from
  `const char[N]`, and neither is better. Constraining the formatting overload to
  `sizeof...(Args) > 0` resolves it, and has the side benefit that a message
  containing a stray brace can only reach the non-formatting overload.

- **The tests caught a lifetime bug that compiled clean and passed in debug.**
  Binding `const auto& x = std::get<T>(*path.GetPathElementsWithConstraints()[0].second)`
  dangles: lifetime extension does not reach through a subscript, so the returned
  vector dies at the end of the statement. It surfaced as garbage doubles in three
  cases. The same expression is safe when it appears as an argument inside a
  larger full-expression, which is why two sites in the same file are correct and
  three were not -- a distinction worth knowing before phase 5 writes a lot more
  of this shape.

- **Deferred to phase 4, and stated rather than stubbed.** The JSON-loading
  constructors `Path(File, String)` and `Path(String)` are not ported, and neither
  is the `config.json` fallback Java reaches when a constructor is handed null
  global constraints. That fallback is the *only* path in the Java constructor
  that phase 3 cannot reproduce, so the C++ constructor throws a message saying
  so. Resolving every constraint against silent zeros would have been the
  alternative, and it is worse.

- **`getStartPose` keeps Java's throw**, leaving §6 D7's open question exactly
  where it was. `FollowPath::Initialize()` is the caller that makes it awkward,
  and `Initialize()` does not exist yet. Phase 5 decides, with the benefit of
  seeing the call site; nothing here forecloses either answer.

- **Smaller mappings, recorded so phase 5 does not rediscover them.** Java's
  `Path.Waypoint` and friends flatten to `bline::Waypoint` -- nesting them inside
  the C++ `Path` would lengthen every `std::get_if` in the tracking loop for
  nothing. `t_ratio` becomes `tRatio`. The constraint records become aggregates,
  so Java's fewer-argument convenience constructors are just brace initialization
  stopping early, with no code to write. `Optional<ArrayList<RangedConstraint>>`
  getters return `const&` rather than Java's defensive copy; the guarantee is the
  same and the allocation is not. `wpi::util::mutex` is the 2027 spelling.

Verified locally on Windows with the full `build` and no task exclusions: the
Java suite at 114 tests with zero skips and zero failures, and the Catch2 suite
at 83 cases and 1850 assertions in both debug and release. `linuxsystemcore`
cross-compiles and links.

### What Phase 4 actually found

- **§1's JSON claim holds, and the Phase 0 doubt about it is resolved.** Phase 0
  found that alpha 7 replaced Jackson with avaje-jsonb on the Java side and
  flagged that `wpi::util::json` should be re-verified before this phase. It is
  there, in wpiutil, and it is enough: no third-party JSON library is needed and
  the Java line's `com.googlecode.json-simple` dependency has no C++ counterpart.

  It is not nlohmann, which is worth knowing before writing against it. It is a
  Mozilla implementation with a tagged-union `json` type, `parse` returning
  `std::expected<json, const char*>` rather than throwing, `lookup()` returning a
  raw pointer or null, and `get_number()` collapsing all four numeric
  representations to `double`. The pointer-returning `lookup` suits this code
  well: the fuzzy search hands candidate subtrees around, and a `const json*`
  says "found or not" without copying anything.

- **The fuzzy search cannot be made to agree between the two lines, and the
  reason is one line of wpiutil.** `wpi::util::StringMap` is
  `std::map<std::string, T, std::less<>>` -- sorted -- while json-simple's
  `JSONObject` extends `HashMap`. Both `findFirstValueByKey` and
  `collectJsonObjects` walk a JSON object's members, and both resolve ties by
  taking the first thing they reach, so on a document where more than one object
  could answer a lookup the two lines pick different answers. Deterministically:
  this is not flakiness, it is two different fixed orders.

  It is pinned rather than papered over. `{"bb": ..., "alpha": ...}` is a pair
  whose HashMap order is `[bb, alpha]` and whose sorted order is the reverse, so
  the C++ suite asserts one answer and the Java suite asserts the other, each
  naming the other. Most key pairs happen to agree, which is exactly why a
  demonstration case had to be searched for rather than assumed -- the first pair
  tried agreed by coincidence and would have made the test look like proof of
  parity.

  The practical exposure is nil: an ambiguous document is malformed input, not
  something either editor writes, and every unambiguous document loads
  identically. But a team hand-editing a config is the population that would hit
  it, so it is documented in the header rather than only in a test.

- **The committed fixtures load identically, which is what the exit criterion
  asked for.** `src/test/resources/behavior-parity/autos/` is now read by both
  suites: `BehavioralCompatibilityTest` on the Java side and three cases in
  `JsonUtilsTest.cpp` on the C++ side, asserting the same seven global
  constraints, the same three translations, the same five elements with their
  handoff radii and `t_ratio`s, and the same resolved per-element constraints.

- **The Java loader had more untested behavior than tested behavior, again.**
  `JsonUtilsTest` is five cases, all about global-constraint lookup. Nothing
  covered the numeric-string coercion, the per-element defaults, what counts as a
  malformed element, what a JSON null does, or the failure modes -- and those are
  most of what a port has to get right. `JsonUtilsBehaviorTest.java` now asserts
  14 of them alongside the C++ suite. As in phase 3 it found no discrepancies,
  which is the point: the reading is now checked rather than believed.

- **Three coercion details that would have been easy to get wrong**, all
  confirmed against the Java line rather than assumed:
  - An absent `t_ratio` is **0.5**, not 0 -- and an absent `profiled_rotation` is
    **false**, which is the opposite of the `RotationTarget` constructor's own
    default. The document's silence and the constructor's default disagree, and
    the document wins.
  - A numeric string is accepted and trimmed, but trailing garbage is not:
    `"3.5 m/s"` falls back rather than parsing as 3.5. Java's
    `Double.parseDouble` rejects it, so the C++ side checks that `strtod`
    consumed the whole token.
  - A JSON null counts as absent *and does not stop the recursive search*. Java
    checks `containsKey` and then the value, falling through into the children
    when the value is null, so a null at the obvious key does not shadow a real
    value further down.

- **One deliberate divergence, in the direction of not crashing.** Java reads a
  translation target's coordinates with an unchecked `((Number) obj).doubleValue()`,
  so a `translation` element missing `x_meters` throws a NullPointerException out
  of the path load. The C++ line skips the element instead. Every *other*
  malformed-element case -- an event trigger with no `lib_key`, a waypoint with no
  `rotation_target`, a non-object entry, an unrecognized type -- is already
  skipped by both lines, and those are asserted to match. This is the one place
  the C++ line is more forgiving, and a NullPointerException mid-path-load is not
  a behavior worth reproducing faithfully.

- **`Path`'s deferred pieces are now wired.** The two file-name constructors
  exist, and `std::nullopt` global constraints now load `config.json` through
  `JsonUtils` instead of throwing a "phase 4 will fix this" message. The header
  cycle that implies -- `Path.cpp` includes `JsonUtils.hpp`, which includes
  `Path.hpp` -- is the same one the Java line has and is fine, because only the
  implementation needs the other direction.

  `Path(File, String)` appends `.json` while `JsonUtils::LoadPath` takes the full
  file name; that asymmetry is Java's and is preserved, with a header note,
  because silently accepting both would make the two functions differ in a way no
  caller could see.

- **`wpi::filesystem::GetDeployDirectory()` needs no fallback.** Java wraps its
  equivalent in `catch (Throwable)` because the call can fail when the HAL is not
  loaded, falling back to `src/main/deploy/autos`. The C++ function is in
  wpilibc, returns a plain string, and on a desktop already answers
  `<cwd>/src/main/deploy` -- which is the same place Java's fallback points. So
  `ProjectRoot()` is one expression with no error path. It is a function rather
  than Java's `public static final File` because asking wpilibc anything during
  static initialization is not worth the risk.

- **The `System.err` writes became alerts.** `readDoubleConstraintValue` prints
  to stderr in Java when a constraint key is missing or non-numeric. On this line
  they go through the D6 mechanism, so a config that silently fell back to
  library defaults is visible on the dashboard instead of in a console nobody
  reads during a match. MEDIUM, since the path still runs.

Verified locally on Windows with the full `build` and no task exclusions: the
Java suite at 128 tests with zero skips and zero failures, and the Catch2 suite
at 107 cases and 1972 assertions in both debug and release. `linuxsystemcore`
cross-compiles and links.

### What Phase 5 actually found

- **The build scaffold could not express a C++ command at all, and that is a gap
  in WPILib's tooling rather than a choice this project made.** `native-utils`
  2027.14.3 defines dependency sets for wpilibc, wpimath, ntcore, hal, telemetry,
  tunables and the rest -- and none for commandsv2. GradleRIO does not mention
  commandsv2 anywhere either. So a C++ vendordep that exposes a `Command`, which
  is the entire point of `FollowPath`, has to declare the dependency by hand:

  ```groovy
  nativeUtils.nativeDependencyContainer {
      commandsv2_shared(WPISharedMavenDependency) { ... }
  }
  ```

  Three details cost time and are worth recording. `commandsv2-cpp` publishes
  shared binaries only -- there are no `static` classifiers -- so this cannot be
  a `WPIStaticMavenDependency`. The declaration has to live in `build.gradle`
  rather than `config.gradle`, because an applied script cannot resolve plugin
  classes in an `import` and the container needs the concrete subtype. And §1's
  build-scaffold list should be read as incomplete for any vendordep doing more
  than geometry.

- **D4 held, and the ownership question §6 left open resolved itself.** Deriving
  from `wpi::cmd::CommandHelper<Command, FollowPath>` and returning `CommandPtr`
  from `Builder::Build` worked as described. The open question was what to do
  about `registerEventTrigger(String, Command)`, where Java holds a bare
  `Command` reference and schedules it repeatedly -- which only works because a
  collector keeps it alive. The C++ registry takes the `CommandPtr` by value,
  parks it in a process-lifetime vector, and schedules the raw pointer. A
  registered command therefore outlives every path that references it, which is
  the same lifetime Java gives it.

- **The golden-trace harness is the deliverable, and it found nothing -- which
  took some work to trust.** Four scenarios, 271 ticks, 18 logged intermediates
  per tick plus the three output velocities and the finished flag: **27,056
  assertions, all matching within 1e-12**. Two design decisions did most of the
  work:

  - **The pose sequence is prescribed, not simulated.** Closing the loop -- using
    each tick's command to produce the next pose -- would let a one-ULP
    difference on tick 3 put the robot somewhere slightly different by tick 4,
    after which the two lines are solving different problems and divergence
    compounds. Prescribing the poses makes every tick an independent comparison
    at identical inputs, so the first failure names the tick where behavior
    actually parts company.
  - **The logged intermediates are asserted before the outputs.** They are
    computed earlier in the tick and in a known order, so a failure points at the
    earliest divergence rather than at the end of the pipeline where everything
    downstream is already wrong.

- **The harness caught two real bugs, both mine, and neither in the library.**
  That is the useful outcome to record, because it is what a harness is for:

  - The first replay reported a genuine-looking divergence in `outOmega` at tick
    90 of the rotation scenario. It was the C++ *test* loading the path through
    `LoadPath(dir, name)`, which also pulls that directory's `config.json` -- so
    the replay ran against different global constraints than the recording.
    A harness that only asserted the final output would have shown the same
    failure and taught nothing.
  - The Java half then failed by one ULP on its own trace. The trace recorded the
    pose rotation as `getRadians()`, which since alpha 7 is `atan2(sin, cos)` --
    so rebuilding a `Rotation2d` from it does not reproduce the original. The
    trace now records the radian value the pose was *constructed* from. **A
    golden trace has to round-trip its own inputs exactly, and a value read back
    out of a normalizing accessor does not.**

  Worth noting the C++ side passed that second one, because it has a 1e-12
  tolerance while the Java side demands exactness. The bit-exact Java half is
  what made the format bug visible at all.

- **Three of §7's named numeric hazards are now settled by measurement rather
  than argument.** `MathUtil.angleModulus` and `wpi::math::AngleModulus` are the
  same `InputModulus` algorithm with the same `int` truncation, so they agree at
  plus and minus pi. `Math.signum` is reimplemented rather than reached for via
  `std::copysign`, which would turn zero into one and break
  `applyMinimumMagnitude`'s zero case. And the three separate `poseSupplier`
  reads per tick are preserved, including the one inside
  `calculateRemainingPathDistance` that takes no pose argument.

  `SEGMENT_EPSILON` is ported exactly as-is, including that it is compared
  against a *squared* length in `calculateSegmentProjectionT` and against a plain
  length everywhere else. §7 says to file that rather than fix it during the
  port, and it stays filed.

- **All 32 `FollowPathTest` cases ported, and they passed first run.** That is
  weak evidence on its own -- they are hand-written assertions on both sides --
  but it is strong in combination with the traces, which had already pinned the
  numerics. The division of labor is worth keeping: the ported cases carry the
  structural claims (which cursor advanced, which target was selected, which
  event fired), and the traces carry the arithmetic.

  One Java case has no C++ counterpart: `rotationOverrideRejectsNullInputs` also
  checks a null `RotationOverrideBehavior`, and C++ takes an enum by value, so
  there is no null to pass.

- **`GetStartPose` keeps its throw, and D7 can now be closed.** `Initialize()`
  is the caller that made the question interesting, and having written it: the
  throw is reachable only when the path is invalid or has no translation target,
  and `Initialize()` already returns early on an invalid path before reaching it.
  A path with elements but no translation target is a construction-time mistake,
  not a match-time condition. Nothing in `Execute()` throws.

- **Smaller things, recorded so phase 6 does not rediscover them.** Logging
  consumers take `(std::string_view, T)` rather than Java's `Consumer<Pair<...>>`;
  `wpi::Timer::GetTimestamp()` returns `second_t`, not a bare double;
  `wpi::MatchState::GetAlliance()` returns `std::optional<wpi::Alliance>` with
  `RED`/`BLUE` spelled in caps. Passing `nullptr` for the drive subsystem is
  legal and skips `AddRequirements`, which is what lets the trace harness run
  without a `CommandScheduler`.

Verified locally on Windows with the full `build` and no task exclusions: the
Java suite at 130 tests with zero skips and zero failures, and the Catch2 suite
at 145 cases and 27,183 assertions in both debug and release. `linuxsystemcore`
cross-compiles and links -- and caught an unused-function warning that MSVC did
not, which is the second time the GCC leg has earned its place.

### What Phase 6 actually found

- **`BLineCommands` collapsed exactly as §6 predicted, and then grew one problem
  §6 did not.** The group factories already consume `CommandPtr&&`, so each
  helper really is a variadic template moving its arguments through `AsProxy()`.
  Move-only `CommandPtr` makes that safer than the Java original: a child cannot
  be silently composed twice.

  The problem is that **the names collide with `wpi::cmd`'s, and argument-dependent
  lookup finds both.** Java's idiom is
  `import static frc.robot.lib.BLine.BLineCommands.sequence;` and then a bare
  `sequence(...)`. The C++ transliteration -- `using namespace
  bline::BLineCommands;` then `Sequence(...)` -- does not compile: the arguments
  are `wpi::cmd::CommandPtr`, so ADL also finds `wpi::cmd::Sequence`, and neither
  overload is better. Callers must qualify, ideally through a namespace alias
  (`namespace bc = bline::BLineCommands;`). The header says so.

  This bit inside the library too: the variadic overloads delegate to their own
  `std::vector` overloads, and an unqualified call there reaches `wpi::cmd` by
  ADL for the same reason, because the vector's element type lives in that
  namespace. Those recursive calls are qualified.

- **`clearComposedCommands()` has no C++ counterpart, and does not need one.**
  Java's scheduler keeps a registry of composed commands to catch a command being
  used in two compositions. `CommandPtr` is move-only, so composing consumes the
  command and the mistake cannot be expressed. The scheduler guard in the C++
  suite is `CancelAll()` plus `Enable()`.

- **`CommandPtr`'s `nullptr` constructor is deleted,** so the Java test for a
  `defer` supplier returning null has no counterpart. The guard stays in `Defer`
  for the one empty state still reachable -- a moved-from `CommandPtr`.

- **D5's `WeakHashMap` question came down to one Java test.** The plan offered a
  plain pointer-keyed map or dropping the generated-name overload, and a third
  option looked better at first: key the registry on the path's *geometry*, which
  can never dangle. `automaticallyNamedPathReusesNameForSamePathInstance` rules
  that out -- it mutates a path between draws and requires the same name back.
  Geometry keying would have handed out a new name, so the registry has to key on
  identity, which in C++ means addresses.

  The cost is stated in the header rather than buried: entries are retained until
  `ClearAutoNames()` (a few dozen bytes per field/path pair), and an address can
  be reused if a path is destroyed and another lands at the same place, most
  plausibly with temporaries. The consequence of a collision is a *lost* drawing,
  not a wrong one -- the same thing that happens when two paths are given the
  same explicit name -- which is what makes the trade acceptable. `ClearAutoNames`
  is new public API with no Java counterpart, because a `WeakHashMap` needs no
  equivalent.

- **The scheduler tests were passing for the wrong reason, and nearly shipped
  that way.** A test process has no driver station, so the robot is disabled and
  only commands that opt in run at all. Every leaf opted in, but a composition
  derives its answer from its children and a proxy does not inherit it -- so the
  compositions never ran. Three tests failed outright, which is how it was
  caught; the fourth, which asserts that an unproxied sequence *is* cancelled,
  passed, because "the post-path command did not run" is trivially true of a
  command that never started. Every composition in that file now opts in
  explicitly, and the raw-versus-proxied contrast is real.

  Worth carrying into phase 7: a green scheduler test in a headless process
  proves nothing until you have checked that the thing under test actually ran.

- **`wpi::Field2d` needed no extra build wiring.** It derives from
  `wpi::telemetry::TelemetryLoggable` and `wpi::tunables::ComplexTunable`, and
  both were already reachable through `wpilib_shared` -- unlike commandsv2 in
  phase 5. It also constructs and stores poses without NetworkTables, so the
  tests read `FieldObject2d::GetPoses()` back directly.

- **Four more behaviors are now asserted on both sides.** `BLineFieldTest` never
  covered the per-field name counter, name trimming, an invalid path drawing
  nothing, or a single-point path keeping its default rotation.
  `BLineFieldBehaviorTest.java` asserts them alongside the C++ suite; as in
  phases 3 and 4, it found no discrepancies.

Verified locally on Windows with the full `build` and no task exclusions: the
Java suite at 134 tests with zero skips and zero failures, and the Catch2 suite
at 174 cases and 27,249 assertions in both debug and release. `linuxsystemcore`
cross-compiles and links. The published header zip carries the complete library.

### What Phase 7 actually found

Phase 7 splits cleanly into work that can be finished at a desk and work that
cannot. Everything below is the first half; the second half -- pushing the `maven`
branch, resolving over `raw.githubusercontent`, and the hardware acceptance pass --
is unchanged, and is now written down as a checklist in `RELEASE.md` rather than
carried in this plan.

- **The Commands v3 conflict entry never fired, and WPILib's own manifest is where
  the typo came from.** `BLine-Lib-2027.json` named Commands v3 as
  `4decdc05-a056-46cf-9561-39449bbb01306` -- 37 characters, one digit too many.
  `CommandsV3.json` in the Alpha 7 install declares
  `4decdc05-a056-46cf-9561-39449bbb0130`. Both the VS Code extension and
  NativeUtils' `validateDependencies` match these by string equality, so the entry
  was dead. Worse, it was dead in both directions: `CommandsV3.json`'s own
  `conflictsWith` names Commands v2, not BLine, so nothing anywhere would have
  stopped the two being installed together.

  The typo is verbatim from WPILib's `CommandsV2.json`, which names Commands v3
  with the same extra digit. WPILib gets away with it because `CommandsV3.json`
  names Commands v2 correctly and the check runs from whichever manifest is being
  installed; a third-party manifest that only declares one direction does not.

  The lesson generalizes past this one field: a UUID that is *almost* right fails
  silently everywhere in this ecosystem. `Vendordep2027Test` now checks that every
  UUID in the manifest is a well-formed 8-4-4-4-12 string, which is the assertion
  that would have caught it, and pins the Commands v3 UUID to the one
  `CommandsV3.json` declares.

- **The manifest was missing `sourcesClassifier`, and the publication had been
  building that zip all along.** `WPIVendorDepsExtension$CppArtifact` has both
  `headerClassifier` and `sourcesClassifier`, and `WPIVendorMavenDependency`
  resolves a SOURCES artifact root from the second exactly as it does headers from
  the first. Section 4 of this plan listed only `headerClassifier`, so the C++ half
  shipped a `-sources.zip` no consumer could receive. One line.

- **The C++ half had no way to say it needs Commands v2, and the Java half was
  getting it by accident.** BLine's `javaDependencies` names `commandsv2-java`
  directly, so a Java project resolves it transitively whether or not the Commands
  v2 vendordep is installed. The C++ half has no equivalent: `BLine.lib` is static
  and its `wpi::cmd` references resolve against the consumer's link line, which only
  carries commandsv2 if that vendordep is installed. The failure mode was unresolved
  symbols with nothing pointing at the cause.

  The schema already has the mechanism. `JsonDependency.requires` is an array of
  `{uuid, errorMessage, offlineFileName, onlineUrl}`, and NativeUtils'
  `validateDependencies` throws at Gradle configure time when a required UUID is not
  among the installed vendordeps. The manifest now requires Commands v2
  (`111e20f7-815e-48f8-9dd6-e675ce75b266`).

  Two costs, both stated in `WPILIB_2027.md` rather than left to be discovered.
  First, this is a real behavior change for a Java project that was relying on the
  transitive jar without the vendordep -- it now fails until Commands v2 is
  installed. That is the correct state for a library whose public API *is* Commands
  v2, but it is a break, and it is the one deliberate compatibility break in this
  release beyond the coordinate rename. Second, the VS Code extension tries to
  auto-install a `requires` entry from its `onlineUrl`, and Commands v2 is an
  offline vendordep with no online manifest, so an online install of BLine shows a
  non-fatal warning. The `errorMessage` is written to read as instructions for
  exactly that reason.

  Both costs are cheap to reverse -- one array in one file -- and the acceptance
  pass is what confirms the trade.

- **`wpilibYear` is compared by exact string equality against a literal compiled
  into GradleRIO.** `WPIExtension` pins `2027_alpha7`, and NativeUtils throws
  `InvalidVendorDepYearException` on any manifest that disagrees. BLine's value was
  already right; what is new is that it is verified against the artifact rather than
  against the installation directory's name, and asserted with the reason attached.

- **WPILib's shipped `vendorschema.json` is stale and cannot be used as a gate.**
  It still requires `isHeaderOnly`, `hasSources`, `skipOnUnknownClassifier` and
  `validClassifiers`, and knows nothing about `wpilibYear`, `binaryPlatforms`,
  `requires` or `skipInvalidPlatforms`. WPILib's own `CommandsV2.json` does not
  validate against it. The authority is `WPIVendorDepsExtension`'s nested classes in
  native-utils, which is what this phase read.

- **`maven-metadata.xml` was going to lose every past release on the second push.**
  Each platform leg publishes a tree describing only the version it built; `combine`
  merges them with `rsync -a`, and `publish-maven` rsyncs the result over the
  branch. Artifacts are additive under that scheme, but `maven-metadata.xml` is not
  -- it is one file per artifact and the newest copy wins, so after a second release
  the branch would have claimed the library had exactly one version.

  Nothing installing through the vendordep would notice, because GradleRIO resolves
  fixed versions and never reads the file. Anything using a dynamic version would.
  `publish-maven` now regenerates every `maven-metadata.xml` from the version
  directories present on the branch after the rsync, checksums included
  (`.github/scripts/regenerate-maven-metadata.sh`, tested against a simulated
  two-release tree).

- **`verifyMavenTree` is the offline half of "Maven hosting verification".** It
  reads the manifest and checks the staged tree against it: every coordinate at the
  path a consumer will GET, the classifiers the manifest's own fields imply, all
  four checksums recomputed against their files, the java POM still carrying
  Commands v2, and the headers zip containing every file under
  `src/main/native/include` plus the LICENSE. It runs on every CI platform leg.

  What it cannot do is the network hop. That the raw host serves those paths, and
  that GradleRIO resolves them, stays in the acceptance pass.

- **Doxygen found nineteen genuine documentation gaps and about a hundred and fifty
  false ones.** With `WARN_NO_PARAMDOC = YES` the run produced 180 warnings, nearly
  all about headers that document their parameters in prose and reach for `@param`
  only where the signature is not self-explanatory -- a deliberate style from phases
  2-6, not an omission. Turning that check off left 19 real gaps: `FollowPath`
  itself, its four `Command` overrides, and the defaulted `operator==` and aggregate
  constructors across `Path.hpp`. Those are documented now and the run is clean, so
  `WARN_AS_ERROR = FAIL_ON_WARNINGS` is set and a new gap fails CI.

  The `Doxyfile` is deliberately minimal -- every tag it does not name keeps its
  default. `doxygen -u` expands it to 361 lines and `-s` strips the comments
  explaining the non-default choices; the file says so at the top, because that is a
  one-keystroke mistake.

- **Doxygen is not wired into `build`, for the same reason the Windows toolchain
  note exists.** Phase 1 already made the Java suite depend on a working C++
  toolchain. Making the build also depend on a tool WPILib does not ship would mean
  a contributor who can compile the library still cannot build it. It is a
  `Documentation`-group task with an `onlyIf` that names the missing tool, plus a CI
  job that installs Doxygen and uploads both references as a run artifact.

- **The 2027 line cannot publish an API reference site without moving the stable
  one.** GitHub Pages for this repository is served from `main:/docs` and carries the
  WPILib 2026 Javadoc -- the same constraint that pushed the Maven tree onto its own
  branch in phase 1. So the references ship as artifacts instead: the Java half's
  sources and Javadoc jars and the C++ half's headers and sources zips in the Maven
  tree, plus an `api-reference` CI artifact per run. Repointing Pages is a decision
  for whenever the 2027 line becomes trunk, which is the same still-open question
  section 3 left about `main` divergence.

Verified locally on Windows with the full `build` and no task exclusions: the Java
suite at 138 tests with zero skips and zero failures (the four new manifest
assertions included), and the Catch2 suite unchanged at 174 cases and 27,249
assertions. `verifyMavenTree` passes against a full staged tree and was confirmed to
fail when the manifest and the tree are made to disagree. `doxygen` is clean at zero
warnings and carries the project version into the generated pages. The metadata
regeneration script was run against a simulated two-release tree and produced correct
version lists and checksums.

Not verified, and not verifiable here: anything requiring the `maven` branch to
exist, a public raw URL, a robot project, or hardware.


---

## 8. Phases

| Phase | Work | Estimate |
| --- | --- | --- |
| 0 ✅ | **Java alpha-7 migration.** Bump `wpiVersion`, fix the five break categories in §2, swap `ntcore-java` for `telemetry-java` / `tunables-java`, set `wpilibYear` to `2027_alpha7`, refresh `README.md` and `WPILIB_2027.md`. Existing build system untouched. *Exit: full Java test suite green on alpha-7.* | 3–5 days |
| 1 ✅ | **Build conversion and scaffold.** Fork vendor-template `2027` config into the repo, keep Java building and publishing, add an empty `bline` static library building for all five platforms, wire the native test suite, stand up Maven hosting, unify versioning, move CI to modern runner images. *Exit: CI publishes a placeholder dual-language artifact; a pristine C++ robot project installs the vendordep.* | 1–1.5 weeks |
| 2 ✅ | **Leaf utilities.** `FlippingUtil`, `ChassisRateLimiter`, plus `bline/detail/JavaMath.hpp` and the cross-language parity fixture, since neither utility had a Java test to port. *Exit met: both suites replay one shared fixture, agreeing bit-exactly everywhere but a single 2-ULP `sin` difference.* | 2–3 days |
| 3 ✅ | **Path model.** Variant-based element types, both constraint records, `PathConstraints` / `DefaultGlobalConstraints`, ranged-constraint resolution, `getPathElementsWithConstraints[NoWaypoints]`, `flip` / `mirror` / `undoFlip`, `getStartPose`, `getInitialModuleDirection`, `copy`, plus D6's diagnostics on `wpi::util::Alert`, which `Path`'s warning sites needed. D1 and D3 both held. *Exit met: `PathTest` and `PathConstraintsTest` ported and passing, and the behaviors neither Java test covered are now asserted on both sides.* | 1.5–2 weeks |
| 4 ✅ | **JSON loading.** `JsonUtils` rewritten on `wpi::util::json`, preserving the fuzzy behavior, plus the `Path` constructors and `config.json` fallback phase 3 deferred. *Exit met: `JsonUtilsTest` ported, the committed fixtures load identically in both languages, and the one case where they cannot agree is pinned on both sides.* | 1 week |
| 5 ✅ | **FollowPath and the parity harness.** The tracking algorithm, the golden-trace harness, and the commandsv2 build wiring NativeUtils does not provide. *Exit met: all 32 `FollowPathTest` cases ported and passing; four golden traces match across 27,056 assertions at 1e-12.* | 2–3 weeks |
| 6 ✅ | **Integration helpers.** `BLineField` (D5 resolved to pointer keying, forced by a Java test that mutates a path between draws) and `BLineCommands` (a thin variadic wrapper, with an ADL collision against `wpi::cmd` that callers must qualify around). *Exit: both ported with their suites; the library is functionally complete.* | 1 week |
| 7 ◐ | **Release.** Manifest finalization, Maven hosting verification, C++ acceptance pass on hardware, Doxygen, C++ sections in the docs. *Done: the manifest is finalized (three defects fixed), `verifyMavenTree` and the metadata regeneration close the offline half of hosting, Doxygen is wired and clean, and the C++ documentation is written. Outstanding: the first `maven`-branch push, resolution over the public raw URL, and both languages' acceptance passes -- see `RELEASE.md`.* | 1 week |

**Total: roughly 8–11 weeks part-time.** Phase 5 carries most of the technical
risk; phases 0 and 1 carry most of the scheduling risk, because they are
prerequisites that produce no visible C++ progress.

---

## 9. Open risks

- **Alpha churn.** Alpha-6 to alpha-7 moved `Pair`, renamed constants, and
  deleted `SmartDashboard`. Alpha-8 may do the same. Lockstep releasing means
  every alpha bump is a two-language migration. Consider whether to track
  alphas continuously or pin until beta.
- **Lockstep coupling.** A C++ build failure on any of five platforms blocks
  the Java release. This is the intended behavior per decision 3, but it should
  be a conscious trade rather than a surprise during build season.
- **Systemcore hardware access.** The Phase 7 acceptance pass needs real
  hardware running Systemcore image 14 and FIRST Driver Station Alpha 7. This is
  now the largest remaining item; the checklist is in `RELEASE.md`.
- **The Commands v2 `requires` entry is a deliberate break awaiting confirmation.**
  It is correct by design and cheap to revert, but no robot project has installed
  the manifest with it yet. See phase 7's findings.
- ~~**No local 2027 C++ toolchain.**~~ Resolved: see section 3. What remains is
  that the Windows half needs Visual Studio 2026, not 2022, to link Alpha 7's
  prebuilt Catch2.
