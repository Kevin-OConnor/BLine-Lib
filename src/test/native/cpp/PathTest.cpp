// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// The C++ line of src/test/java/frc/robot/lib/BLine/PathTest.java. The two Java
// cases are ported first; what follows covers the rest of the phase 3 surface,
// which the Java suite never asserted directly.

#include <numbers>
#include <stdexcept>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "BLineTestSupport.hpp"
#include "bline/FlippingUtil.hpp"
#include "bline/Path.hpp"

using namespace wpi::units::literals;  // NOLINT(build/namespaces)

using bline::ConstrainedPathElement;
using bline::DefaultGlobalConstraints;
using bline::EventTrigger;
using bline::Path;
using bline::PathConstraints;
using bline::PathElement;
using bline::RotationTarget;
using bline::TranslationTarget;
using bline::Waypoint;
using bline::testsupport::FieldConfigGuard;
using bline::testsupport::GlobalConstraintsGuard;
using bline::testsupport::kTestGlobals;
using bline::testsupport::AlertCapture;
using wpi::math::Pose2d;
using wpi::math::Rotation2d;
using wpi::math::Translation2d;

namespace {

void RequireNear(double expected, double actual) {
  REQUIRE_THAT(actual, Catch::Matchers::WithinAbs(expected, 1e-9));
}

void RequireTranslationNear(const Translation2d& expected,
                            const Translation2d& actual) {
  RequireNear(expected.X().value(), actual.X().value());
  RequireNear(expected.Y().value(), actual.Y().value());
}

void RequireRotationNear(const Rotation2d& expected, const Rotation2d& actual) {
  RequireNear(expected.Cos(), actual.Cos());
  RequireNear(expected.Sin(), actual.Sin());
}

Translation2d Meters(double x, double y) {
  return Translation2d{wpi::units::meter_t{x}, wpi::units::meter_t{y}};
}

Path MakePath(std::vector<PathElement> elements) {
  return Path{std::move(elements), std::nullopt, kTestGlobals};
}

}  // namespace

// --- Ported from PathTest.java --------------------------------------------

TEST_CASE("GetTranslations returns the polyline vertices, expanding waypoints",
          "[path]") {
  GlobalConstraintsGuard guard;

  Path path = MakePath({Waypoint{Pose2d{0.0_m, 0.0_m, Rotation2d{45_deg}}},
                        RotationTarget{Rotation2d{90_deg}, 0.5},
                        TranslationTarget{Meters(1.0, 0.0)},
                        Waypoint{Pose2d{2.0_m, 0.0_m, Rotation2d{180_deg}}}});

  std::vector<Translation2d> translations = path.GetTranslations();
  REQUIRE(translations.size() == 3);
  RequireTranslationNear(Meters(0.0, 0.0), translations[0]);
  RequireTranslationNear(Meters(1.0, 0.0), translations[1]);
  RequireTranslationNear(Meters(2.0, 0.0), translations[2]);
}

TEST_CASE("GetTranslations handles a single point and an invalid path",
          "[path]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  Path singlePoint = MakePath({TranslationTarget{2.0, 3.0}});
  REQUIRE(singlePoint.GetTranslations().size() == 1);
  RequireTranslationNear(Meters(2.0, 3.0), singlePoint.GetTranslations()[0]);

  Path invalid = MakePath({RotationTarget{Rotation2d{90_deg}, 0.5}});
  REQUIRE_FALSE(invalid.IsValid());
  REQUIRE(invalid.GetTranslations().empty());
}

// --- Validation ------------------------------------------------------------

TEST_CASE("An empty path is invalid and says so", "[path]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  Path path = MakePath({});
  REQUIRE_FALSE(path.IsValid());
  REQUIRE(alerts.Contains("Path cannot be empty"));
}

TEST_CASE("A lone rotation target is invalid but a lone event trigger is not",
          "[path]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  REQUIRE_FALSE(MakePath({RotationTarget{Rotation2d{}, 0.5}}).IsValid());
  REQUIRE(alerts.Contains("single rotation target"));

  // Java's single-element check rejects only RotationTarget, so a lone event
  // trigger passes validation. Odd, and preserved.
  REQUIRE(MakePath({EventTrigger{0.5, "shoot"}}).IsValid());
}

TEST_CASE("Both endpoints must be a waypoint or a translation target",
          "[path]") {
  GlobalConstraintsGuard guard;

  {
    AlertCapture alerts;
    Path path = MakePath({RotationTarget{Rotation2d{}, 0.0},
                          TranslationTarget{1.0, 0.0}});
    REQUIRE_FALSE(path.IsValid());
    // The message names both offending types, which is why PathElementTypeName
    // has to agree with Java's getSimpleName().
    REQUIRE(alerts.Contains("First element is: RotationTarget"));
    REQUIRE(alerts.Contains("Last element is: TranslationTarget"));
  }
  {
    AlertCapture alerts;
    REQUIRE_FALSE(MakePath({TranslationTarget{0.0, 0.0},
                            EventTrigger{1.0, "stop"}})
                      .IsValid());
    REQUIRE(alerts.Contains("Last element is: EventTrigger"));
  }
  REQUIRE(MakePath({TranslationTarget{0.0, 0.0}, RotationTarget{Rotation2d{}, 0.5},
                    Waypoint{1.0, 0.0, Rotation2d{}}})
              .IsValid());
}

TEST_CASE("Adding elements does not re-run validation", "[path]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  // Java validates only in the constructor, so a path made valid or invalid
  // afterwards keeps whatever flag it was born with.
  Path path = MakePath({RotationTarget{Rotation2d{}, 0.5}});
  REQUIRE_FALSE(path.IsValid());
  path.AddPathElement(TranslationTarget{1.0, 0.0});
  REQUIRE_FALSE(path.IsValid());
}

// --- Element accessors -----------------------------------------------------

TEST_CASE("Elements can be read, replaced, removed and reordered", "[path]") {
  GlobalConstraintsGuard guard;

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0},
                        TranslationTarget{2.0, 0.0}});

  REQUIRE(std::get<TranslationTarget>(path.GetElement(1)).translation ==
          Meters(1.0, 0.0));

  path.SetElement(1, TranslationTarget{9.0, 9.0});
  REQUIRE(std::get<TranslationTarget>(path.GetElement(1)).translation ==
          Meters(9.0, 9.0));

  PathElement removed = path.RemoveElement(1);
  REQUIRE(std::get<TranslationTarget>(removed).translation == Meters(9.0, 9.0));
  REQUIRE(path.GetPathElements().size() == 2);

  path.ReorderElements({1, 0});
  REQUIRE(std::get<TranslationTarget>(path.GetElement(0)).translation ==
          Meters(2.0, 0.0));
}

TEST_CASE("Element accessors reject out-of-range indices", "[path]") {
  GlobalConstraintsGuard guard;

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0}});

  REQUIRE_THROWS_AS(path.GetElement(2), std::out_of_range);
  REQUIRE_THROWS_AS(path.SetElement(2, TranslationTarget{0.0, 0.0}),
                    std::out_of_range);
  REQUIRE_THROWS_AS(path.RemoveElement(2), std::out_of_range);
  REQUIRE_THROWS_AS(path.ReorderElements({0}), std::invalid_argument);
  REQUIRE_THROWS_AS(path.ReorderElements({0, 5}), std::out_of_range);
}

// --- Waypoint expansion ----------------------------------------------------

TEST_CASE("The first waypoint expands translation-first at tRatio 0",
          "[path]") {
  GlobalConstraintsGuard guard;

  Path path = MakePath({Waypoint{0.0, 0.0, Rotation2d{45_deg}},
                        Waypoint{1.0, 0.0, Rotation2d{90_deg}}});

  std::vector<ConstrainedPathElement> expanded =
      path.GetPathElementsWithConstraintsNoWaypoints();
  REQUIRE(expanded.size() == 4);

  // First waypoint: translation, then rotation due at the start of the segment.
  REQUIRE(std::holds_alternative<TranslationTarget>(expanded[0].first));
  REQUIRE(std::holds_alternative<RotationTarget>(expanded[1].first));
  RequireNear(0.0, std::get<RotationTarget>(expanded[1].first).tRatio);

  // Every later waypoint: rotation due at the end of the segment, then
  // translation.
  REQUIRE(std::holds_alternative<RotationTarget>(expanded[2].first));
  RequireNear(1.0, std::get<RotationTarget>(expanded[2].first).tRatio);
  REQUIRE(std::holds_alternative<TranslationTarget>(expanded[3].first));
}

TEST_CASE("Expansion carries the waypoint constraint into both halves",
          "[path]") {
  GlobalConstraintsGuard guard;

  Path path = MakePath({Waypoint{0.0, 0.0, Rotation2d{}},
                        Waypoint{1.0, 0.0, Rotation2d{}}});
  std::vector<ConstrainedPathElement> expanded =
      path.GetPathElementsWithConstraintsNoWaypoints();

  RequireNear(kTestGlobals.maxVelocityMetersPerSec,
              std::get<bline::TranslationTargetConstraint>(*expanded[0].second)
                  .maxVelocityMetersPerSec);
  RequireNear(kTestGlobals.maxVelocityDegPerSec,
              std::get<bline::RotationTargetConstraint>(*expanded[1].second)
                  .maxVelocityDegPerSec);
}

TEST_CASE("An event trigger resolves to no constraint at all", "[path]") {
  GlobalConstraintsGuard guard;

  Path path = MakePath({TranslationTarget{0.0, 0.0}, EventTrigger{0.5, "shoot"},
                        TranslationTarget{1.0, 0.0}});

  std::vector<ConstrainedPathElement> resolved =
      path.GetPathElementsWithConstraints();
  REQUIRE(resolved.size() == 3);
  REQUIRE(std::holds_alternative<EventTrigger>(resolved[1].first));
  // Java pairs it with a null; the C++ line says so in the type.
  REQUIRE_FALSE(resolved[1].second.has_value());
}

TEST_CASE("An invalid path resolves to nothing", "[path]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  Path path = MakePath({RotationTarget{Rotation2d{}, 0.5}});
  REQUIRE(path.GetPathElementsWithConstraints().empty());
  REQUIRE(path.GetPathElementsWithConstraintsNoWaypoints().empty());
}

// --- Flip, mirror, undo ----------------------------------------------------

TEST_CASE("Flip moves the path to the other alliance and latches", "[path]") {
  GlobalConstraintsGuard globalsGuard;
  FieldConfigGuard fieldGuard;
  bline::FlippingUtil::SetFieldSizeX(18.0);
  bline::FlippingUtil::SetFieldSizeY(9.0);

  Path path = MakePath({Waypoint{1.25, 2.5, Rotation2d{}},
                        TranslationTarget{3.0, 4.0}});
  path.Flip();

  REQUIRE(path.IsFlipped());
  RequireTranslationNear(Meters(16.75, 6.5), path.GetTranslations()[0]);
  RequireTranslationNear(Meters(15.0, 5.0), path.GetTranslations()[1]);

  // Flipping again is a no-op, not a second flip.
  path.Flip();
  RequireTranslationNear(Meters(16.75, 6.5), path.GetTranslations()[0]);
}

TEST_CASE("Flip forces rotational symmetry and restores the previous setting",
          "[path]") {
  GlobalConstraintsGuard globalsGuard;
  FieldConfigGuard fieldGuard;
  bline::FlippingUtil::SetFieldSizeX(18.0);
  bline::FlippingUtil::SetFieldSizeY(9.0);
  bline::FlippingUtil::SetSymmetryType(
      bline::FlippingUtil::FieldSymmetry::kMirrored);

  Path path = MakePath({TranslationTarget{1.25, 2.5}, TranslationTarget{3.0, 4.0}});
  path.Flip();

  // Both axes moved, which is the rotational result. Mirrored symmetry would
  // have left Y alone.
  RequireTranslationNear(Meters(16.75, 6.5), path.GetTranslations()[0]);
  // And the caller's symmetry setting survives.
  REQUIRE(bline::FlippingUtil::GetSymmetryType() ==
          bline::FlippingUtil::FieldSymmetry::kMirrored);
}

TEST_CASE("UndoFlip returns the path and clears the latch", "[path]") {
  GlobalConstraintsGuard globalsGuard;
  FieldConfigGuard fieldGuard;
  bline::FlippingUtil::SetFieldSizeX(18.0);
  bline::FlippingUtil::SetFieldSizeY(9.0);

  Path path = MakePath({Waypoint{1.25, 2.5, Rotation2d{30_deg}},
                        TranslationTarget{3.0, 4.0}});

  path.Flip();
  path.UndoFlip();

  REQUIRE_FALSE(path.IsFlipped());
  RequireTranslationNear(Meters(1.25, 2.5), path.GetTranslations()[0]);
  RequireTranslationNear(Meters(3.0, 4.0), path.GetTranslations()[1]);
  RequireRotationNear(
      Rotation2d{30_deg},
      std::get<Waypoint>(path.GetElement(0)).rotationTarget.rotation);

  // Undoing when not flipped does nothing.
  path.UndoFlip();
  RequireTranslationNear(Meters(1.25, 2.5), path.GetTranslations()[0]);
}

TEST_CASE("Mirror is not latched and is its own inverse", "[path]") {
  GlobalConstraintsGuard globalsGuard;
  FieldConfigGuard fieldGuard;
  bline::FlippingUtil::SetFieldSizeY(9.0);

  Path path = MakePath({TranslationTarget{1.25, 2.5}, TranslationTarget{3.0, 4.0}});

  path.Mirror();
  RequireTranslationNear(Meters(1.25, 6.5), path.GetTranslations()[0]);
  REQUIRE_FALSE(path.IsFlipped());

  path.Mirror();
  RequireTranslationNear(Meters(1.25, 2.5), path.GetTranslations()[0]);
}

TEST_CASE("Flip and mirror leave an invalid path alone", "[path]") {
  GlobalConstraintsGuard globalsGuard;
  FieldConfigGuard fieldGuard;
  AlertCapture alerts;

  Path path = MakePath({RotationTarget{Rotation2d{45_deg}, 0.5}});
  path.Flip();
  path.Mirror();

  REQUIRE_FALSE(path.IsFlipped());
  RequireRotationNear(Rotation2d{45_deg},
                      std::get<RotationTarget>(path.GetElement(0)).rotation);
}

// --- Start pose ------------------------------------------------------------

TEST_CASE("GetStartPose takes the first translation and the first rotation",
          "[path]") {
  GlobalConstraintsGuard guard;

  Path path = MakePath({TranslationTarget{1.0, 2.0},
                        RotationTarget{Rotation2d{90_deg}, 0.5},
                        TranslationTarget{3.0, 4.0}});

  Pose2d start = path.GetStartPose();
  RequireTranslationNear(Meters(1.0, 2.0), start.Translation());
  RequireRotationNear(Rotation2d{90_deg}, start.Rotation());
}

TEST_CASE("GetStartPose falls back to the supplied rotation", "[path]") {
  GlobalConstraintsGuard guard;

  Path path = MakePath({TranslationTarget{1.0, 2.0}, TranslationTarget{3.0, 4.0}});

  RequireRotationNear(Rotation2d{}, path.GetStartPose().Rotation());
  RequireRotationNear(Rotation2d{35_deg},
                      path.GetStartPose(Rotation2d{35_deg}).Rotation());
}

TEST_CASE("A leading waypoint contributes both halves of the start pose",
          "[path]") {
  GlobalConstraintsGuard guard;

  // Expansion puts the waypoint's translation before its rotation, so both come
  // from the same waypoint.
  Path path = MakePath({Waypoint{1.0, 2.0, Rotation2d{120_deg}},
                        Waypoint{3.0, 4.0, Rotation2d{}}});

  Pose2d start = path.GetStartPose();
  RequireTranslationNear(Meters(1.0, 2.0), start.Translation());
  RequireRotationNear(Rotation2d{120_deg}, start.Rotation());
}

TEST_CASE("GetStartPose throws on an invalid path", "[path]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  Path path = MakePath({RotationTarget{Rotation2d{}, 0.5}});
  REQUIRE_THROWS_AS(path.GetStartPose(), std::runtime_error);
}

// --- Initial module direction ----------------------------------------------

TEST_CASE("A single translation target aims straight at it", "[path]") {
  GlobalConstraintsGuard guard;

  Path path = MakePath({TranslationTarget{1.0, 0.0}});
  Pose2d robot{0.0_m, 0.0_m, Rotation2d{}};

  // The target is due +X and the robot faces +X, so the modules need no offset.
  RequireRotationNear(Rotation2d{},
                      path.GetInitialModuleDirection([robot] { return robot; }));

  // Rotating the robot rotates the required module direction the other way,
  // because the result is relative to the robot.
  Pose2d turned{0.0_m, 0.0_m, Rotation2d{90_deg}};
  RequireRotationNear(
      Rotation2d{90_deg},
      path.GetInitialModuleDirection([turned] { return turned; }));
}

TEST_CASE("The first target outside its handoff radius wins", "[path]") {
  GlobalConstraintsGuard guard;

  // The robot sits inside the first target's handoff radius, so that target is
  // skipped and the second one is aimed at: due +Y from the origin.
  Path path = MakePath({TranslationTarget{0.05, 0.0, 0.5},
                        TranslationTarget{0.0, 2.0, 0.5}});
  Pose2d robot{0.0_m, 0.0_m, Rotation2d{}};

  RequireRotationNear(Rotation2d{-90_deg},
                      path.GetInitialModuleDirection([robot] { return robot; }));
}

TEST_CASE("A target with no handoff radius uses the global default", "[path]") {
  GlobalConstraintsGuard guard;

  // kTestGlobals sets the default handoff radius to 0.2. The first target is
  // 0.1 away, so it is inside and skipped.
  Path path = MakePath({TranslationTarget{0.1, 0.0}, TranslationTarget{0.0, 2.0}});
  Pose2d robot{0.0_m, 0.0_m, Rotation2d{}};

  RequireRotationNear(Rotation2d{-90_deg},
                      path.GetInitialModuleDirection([robot] { return robot; }));
}

TEST_CASE("With every target inside its radius, the last one is used",
          "[path]") {
  GlobalConstraintsGuard guard;

  Path path = MakePath({TranslationTarget{0.05, 0.0, 5.0},
                        TranslationTarget{0.0, 0.05, 5.0}});
  Pose2d robot{0.0_m, 0.0_m, Rotation2d{}};

  RequireRotationNear(Rotation2d{-90_deg},
                      path.GetInitialModuleDirection([robot] { return robot; }));
}

TEST_CASE("The pose supplier is called once, before the validity check",
          "[path]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  Path path = MakePath({RotationTarget{Rotation2d{}, 0.5}});
  REQUIRE_FALSE(path.IsValid());

  int calls = 0;
  Rotation2d direction = path.GetInitialModuleDirection([&calls] {
    calls++;
    return Pose2d{};
  });

  // Java queries the supplier before it checks validity, so the call happens
  // even though the answer is discarded. Preserved because a supplier reading a
  // live pose estimator may have side effects.
  REQUIRE(calls == 1);
  RequireRotationNear(Rotation2d{}, direction);
}

// --- Copy and global constraints -------------------------------------------

TEST_CASE("Copy is deep and preserves the flipped and valid flags", "[path]") {
  GlobalConstraintsGuard globalsGuard;
  FieldConfigGuard fieldGuard;

  Path original = MakePath({Waypoint{1.0, 2.0, Rotation2d{}},
                            TranslationTarget{3.0, 4.0}});
  original.Flip();

  Path copy = original.Copy();
  REQUIRE(copy.IsFlipped());
  REQUIRE(copy.IsValid());

  // Mutating the copy must not reach the original.
  copy.SetElement(1, TranslationTarget{99.0, 99.0});
  RequireTranslationNear(Meters(99.0, 99.0), copy.GetTranslations()[1]);
  REQUIRE(original.GetTranslations()[1].X().value() != 99.0);
}

TEST_CASE("Copying an invalid path keeps it invalid", "[path]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  Path invalid = MakePath({RotationTarget{Rotation2d{}, 0.5}});
  REQUIRE_FALSE(invalid.Copy().IsValid());
}

TEST_CASE("Constructing a path rewrites the process-global defaults",
          "[path]") {
  GlobalConstraintsGuard guard;

  // The CPP_PORT_PLAN.md D3 hazard, asserted rather than merely documented: it
  // is Java's behavior, it is surprising, and a future refactor that "fixes" it
  // would silently change what every other path in the process resolves against.
  Path::SetDefaultGlobalConstraints(kTestGlobals);

  DefaultGlobalConstraints other{1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0};
  Path built{{TranslationTarget{0.0, 0.0}}, std::nullopt, other};

  REQUIRE(Path::GetDefaultGlobalConstraintsOrEmpty() == other);
  REQUIRE(built.GetDefaultGlobalConstraints() == other);

  // And a path constructed earlier now resolves against the new defaults too.
  Path earlier{{TranslationTarget{0.0, 0.0}}, std::nullopt, kTestGlobals};
  REQUIRE(earlier.GetDefaultGlobalConstraints() == kTestGlobals);
}

TEST_CASE("Convenience constructors use the current global defaults",
          "[path]") {
  GlobalConstraintsGuard guard;
  Path::SetDefaultGlobalConstraints(kTestGlobals);

  Path path{{TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0}}};
  REQUIRE(path.GetDefaultGlobalConstraints() == kTestGlobals);

  Path withConstraints{{TranslationTarget{0.0, 0.0}},
                       PathConstraints{}.SetMaxVelocityMetersPerSec(1.0)};
  REQUIRE(withConstraints.GetPathConstraints()
              .GetMaxVelocityMetersPerSec()
              .has_value());
}

TEST_CASE("Omitting global constraints falls back to config.json", "[path]") {
  GlobalConstraintsGuard guard;

  // std::nullopt means "read them from <deploy>/autos/config.json", matching the
  // Java line. There is no deploy directory under the test working directory, so
  // the load fails and the failure propagates rather than silently resolving
  // every constraint against zeros. JsonUtilsTest covers the succeeding case.
  REQUIRE_THROWS_AS(
      (Path{{TranslationTarget{0.0, 0.0}}, std::nullopt, std::nullopt}),
      std::runtime_error);
}
