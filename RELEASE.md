# Releasing BLine-Lib (the `wpilib-2027` line)

Java and C++ release together: one version, one tag, one vendordep manifest, one
CI job chain. A C++ build failure on any of the five published platforms blocks
the Java release too. That coupling is deliberate — see `CPP_PORT_PLAN.md`
decision 3.

This document is the checklist for the pieces a release needs that the test suite
cannot assert on its own.

## 1. Bump the version in three places, together

The version literal is deliberately *not* generated from a template: the manifest
is the same file consumers install by raw URL, so it can never contain an
unexpanded placeholder. That makes the bump manual and the agreement asserted.

| File | What to change |
| --- | --- |
| `build.gradle` | `version = '...'` |
| `BLine-Lib-2027.json` | `version`, plus the `version` of the `org.bline` entries in `javaDependencies` and `cppDependencies` |
| `WPILIB_2027.md`, `README.md` | the version literals and badge |

`Vendordep2027Test` fails if the manifest's halves disagree with each other, and
`verifyMavenTree` fails if the manifest disagrees with the Gradle project version.

Versioning rules live in `WPILIB_2027.md` under *Compatibility versioning*. A
failed candidate tag stays immutable; a retry takes the next revision.

## 2. Verify locally before tagging

```bash
./gradlew build             # both languages, all locally buildable platforms
./gradlew verifyMavenTree   # the staged Maven tree against the manifest
./gradlew doxygen           # fails on any undocumented public header entity
```

`build` is not green until the Java suite reports **zero skips** as well as zero
failures. This suite degrades to skips, not failures, when the native libraries
are wrong — a green "0 failures" with six skipped scheduler tests means the HAL
probe did not find the natives, not that the tests passed.

On Windows this needs Visual Studio 2026; see the README.

## 3. Tag

```bash
git tag v<version>
git push origin v<version>
```

The tag drives `.github/workflows/ci.yml`:

1. Five platform legs build, test, publish to a staging Maven tree and run
   `verifyMavenTree` on it.
2. `docs` regenerates both API references and fails on a Doxygen warning. It does
   not gate the release: lockstep couples the two languages' binaries, not their
   prose.
3. `combine` merges the per-platform trees and **gates the release on all five
   platforms** being present, plus the headers and sources zips and the java and
   vendordep artifact groups.
4. `publish-maven` pushes the merged tree to the orphan `maven` branch and
   rebuilds every `maven-metadata.xml` from the version directories that exist
   there, because each run's tree names only its own version.

Artifacts on the `maven` branch are additive. Older released versions must keep
resolving; never delete a version directory.

## 4. Acceptance pass

Neither half of this line has a Beta 1 acceptance pass yet. A GitHub Formal
Release is not authorized until both are done and recorded in `WPILIB_2027.md`
under *Validation evidence*. A tag, a CI publish to the `maven` branch, or a
development-branch push alone is not a Formal Release.

**Java.** In a pristine WPILib 2027 robot project with no Maven Local, composite
build or project dependency: install the Commands v2 vendordep, install
`BLine-Lib-2027.json` by its raw URL, confirm the coordinates resolve from
`raw.githubusercontent`, load a deployed path, and schedule `FollowPath` under
the real Commands v2 scheduler.

**C++.** The same install in a pristine WPILib 2027 **C++** robot project, then:

- compile a translation unit that includes `<bline/BLine.hpp>`;
- confirm the static library links — this is where a missing Commands v2
  vendordep used to surface as unresolved `wpi::cmd` symbols, and now surfaces at
  configure time instead;
- build a `FollowPath` through `FollowPath::Builder` and schedule it;
- deploy to real hardware running Systemcore image 14 with the Beta 1 FIRST
  Driver Station, and drive a path.

**Hosting.** The offline checks confirm the tree's *layout*. They cannot confirm
that `https://raw.githubusercontent.com/edanliahovetsky/BLine-Lib/maven/` serves
it. Confirm on the first release that GradleRIO resolves each coordinate over
that URL, and that the raw host serves the `.sha1` files next to the artifacts.

**Install-time messages.** Installing through *Install new libraries (online)*
may warn that the required Commands v2 dependency could not be installed
automatically, because Commands v2 is an offline vendordep with no online
manifest URL. Confirm the warning is non-fatal and that the install completes.

## 5. Record the evidence

Update *Validation evidence* in `WPILIB_2027.md` with what was actually run, on
which hardware, and what the numbers were. Keep the distinction the existing
section makes between what was proven and what the harness does not model.
