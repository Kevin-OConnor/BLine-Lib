// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// The C++ line of src/test/java/frc/robot/lib/BLine/PathConstraintsTest.java.
// The three Java cases are ported first and are marked as such; what follows
// covers the parts of constraint resolution the Java suite never asserted.

#include <limits>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "BLineTestSupport.hpp"
#include "bline/path/Path.hpp"

using namespace wpi::units::literals;  // NOLINT(build/namespaces)

using bline::path::DefaultGlobalConstraints;
using bline::path::Path;
using bline::path::PathConstraints;
using bline::path::PathElement;
using bline::path::RangedConstraint;
using bline::path::RotationTarget;
using bline::path::RotationTargetConstraint;
using bline::path::TranslationTarget;
using bline::path::TranslationTargetConstraint;
using bline::path::Waypoint;
using bline::path::WaypointConstraint;
using bline::testsupport::GlobalConstraintsGuard;
using bline::testsupport::kTestGlobals;
using bline::testsupport::AlertCapture;
using wpi::math::Rotation2d;
using wpi::math::Translation2d;

namespace {

void RequireNear(double expected, double actual) {
  REQUIRE_THAT(actual, Catch::Matchers::WithinAbs(expected, 1e-9));
}

Path MakePath(std::vector<PathElement> elements, PathConstraints constraints) {
  return Path{std::move(elements), std::move(constraints), kTestGlobals};
}

}  // namespace

// --- Ported from PathConstraintsTest.java ---------------------------------

TEST_CASE("Copying constraints preserves all minimum constraint ranges",
          "[pathconstraints]") {
  // Java's PathConstraints.copy() has no C++ counterpart: the class is a value,
  // so copy construction already does it. The assertions are what matter, and
  // they are the Java ones.
  PathConstraints constraints =
      PathConstraints{}
          .SetMinVelocityMetersPerSec({RangedConstraint{0.7, 1, 2}})
          .SetMinVelocityDegPerSec({RangedConstraint{45.0, 3, 4}});

  PathConstraints copy = constraints;

  REQUIRE(copy.GetMinVelocityMetersPerSec().has_value());
  RequireNear(0.7, copy.GetMinVelocityMetersPerSec()->at(0).value);
  REQUIRE(copy.GetMinVelocityMetersPerSec()->at(0).startOrdinal == 1);
  REQUIRE(copy.GetMinVelocityMetersPerSec()->at(0).endOrdinal == 2);
  REQUIRE(copy.GetMinVelocityDegPerSec().has_value());
  RequireNear(45.0, copy.GetMinVelocityDegPerSec()->at(0).value);
}

TEST_CASE("Ranged minimum constraints resolve only inside their ordinal ranges",
          "[pathconstraints]") {
  GlobalConstraintsGuard guard;

  PathConstraints constraints =
      PathConstraints{}
          .SetMaxVelocityMetersPerSec({RangedConstraint{3.0, 1, 1}})
          .SetMinVelocityMetersPerSec({RangedConstraint{0.9, 1, 1}})
          .SetMaxVelocityDegPerSec({RangedConstraint{300.0, 0, 0}})
          .SetMinVelocityDegPerSec({RangedConstraint{80.0, 0, 0}});
  Path path = MakePath({TranslationTarget{0.0, 0.0},
                        RotationTarget{Rotation2d{90_deg}, 0.5},
                        TranslationTarget{1.0, 0.0},
                        TranslationTarget{2.0, 0.0}},
                       constraints);

  std::vector<bline::path::ConstrainedPathElement> resolved =
      path.GetPathElementsWithConstraints();
  REQUIRE(resolved.size() == 4);

  const auto& firstTranslation =
      std::get<TranslationTargetConstraint>(*resolved[0].second);
  const auto& rotation = std::get<RotationTargetConstraint>(*resolved[1].second);
  const auto& secondTranslation =
      std::get<TranslationTargetConstraint>(*resolved[2].second);
  const auto& thirdTranslation =
      std::get<TranslationTargetConstraint>(*resolved[3].second);

  RequireNear(kTestGlobals.maxVelocityMetersPerSec,
              firstTranslation.maxVelocityMetersPerSec);
  RequireNear(0.0, firstTranslation.minVelocityMetersPerSec);
  RequireNear(300.0, rotation.maxVelocityDegPerSec);
  RequireNear(80.0, rotation.minVelocityDegPerSec);
  RequireNear(3.0, secondTranslation.maxVelocityMetersPerSec);
  RequireNear(0.9, secondTranslation.minVelocityMetersPerSec);
  RequireNear(kTestGlobals.maxVelocityMetersPerSec,
              thirdTranslation.maxVelocityMetersPerSec);
  RequireNear(0.0, thirdTranslation.minVelocityMetersPerSec);
}

TEST_CASE("A minimum above its maximum warns and falls back to the global "
          "default",
          "[pathconstraints]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  PathConstraints constraints = PathConstraints{}
                                    .SetMaxVelocityMetersPerSec(1.0)
                                    .SetMinVelocityMetersPerSec(2.0);
  Path path = MakePath({TranslationTarget{1.0, 0.0}}, constraints);

  // The vector has to be named: binding a reference through
  // GetPathElementsWithConstraints()[0].second would leave it dangling, because
  // lifetime extension does not reach through a subscript.
  std::vector<bline::path::ConstrainedPathElement> elements =
      path.GetPathElementsWithConstraints();
  const auto& resolved =
      std::get<TranslationTargetConstraint>(*elements[0].second);

  RequireNear(kTestGlobals.maxVelocityMetersPerSec,
              resolved.maxVelocityMetersPerSec);
  RequireNear(0.0, resolved.minVelocityMetersPerSec);
  REQUIRE(alerts.Contains("Path constraint conflict"));
}

// --- Beyond the Java suite -------------------------------------------------

TEST_CASE("Scalar setters cover the whole path", "[pathconstraints]") {
  PathConstraints constraints = PathConstraints{}.SetMaxVelocityMetersPerSec(3.0);

  REQUIRE(constraints.GetMaxVelocityMetersPerSec().has_value());
  REQUIRE(constraints.GetMaxVelocityMetersPerSec()->size() == 1);
  const RangedConstraint& range = constraints.GetMaxVelocityMetersPerSec()->at(0);
  RequireNear(3.0, range.value);
  REQUIRE(range.startOrdinal == 0);
  // Java spells this Integer.MAX_VALUE. Ordinals are ints on both sides, so the
  // sentinel has to be the same width or a long path would resolve differently.
  REQUIRE(range.endOrdinal == std::numeric_limits<int>::max());
}

TEST_CASE("Unset constraints stay empty", "[pathconstraints]") {
  PathConstraints constraints;

  REQUIRE_FALSE(constraints.GetMaxVelocityMetersPerSec().has_value());
  REQUIRE_FALSE(constraints.GetMaxAccelerationMetersPerSec2().has_value());
  REQUIRE_FALSE(constraints.GetMaxVelocityDegPerSec().has_value());
  REQUIRE_FALSE(constraints.GetMaxAccelerationDegPerSec2().has_value());
  REQUIRE_FALSE(constraints.GetMinVelocityMetersPerSec().has_value());
  REQUIRE_FALSE(constraints.GetMinVelocityDegPerSec().has_value());
  REQUIRE_FALSE(constraints.GetEndTranslationToleranceMeters().has_value());
  REQUIRE_FALSE(constraints.GetEndRotationToleranceDeg().has_value());
}

TEST_CASE("Translation and rotation ordinals are counted separately",
          "[pathconstraints]") {
  GlobalConstraintsGuard guard;

  // Two rotation targets sit between the translation targets. If the ordinals
  // shared a counter, the second translation target would be ordinal 3 and this
  // range would miss it entirely.
  PathConstraints constraints =
      PathConstraints{}.SetMaxVelocityMetersPerSec({RangedConstraint{2.0, 1, 1}});
  Path path = MakePath({TranslationTarget{0.0, 0.0},
                        RotationTarget{Rotation2d{10_deg}, 0.25},
                        RotationTarget{Rotation2d{20_deg}, 0.5},
                        TranslationTarget{1.0, 0.0}},
                       constraints);

  std::vector<bline::path::ConstrainedPathElement> resolved =
      path.GetPathElementsWithConstraints();
  RequireNear(kTestGlobals.maxVelocityMetersPerSec,
              std::get<TranslationTargetConstraint>(*resolved[0].second)
                  .maxVelocityMetersPerSec);
  RequireNear(2.0, std::get<TranslationTargetConstraint>(*resolved[3].second)
                       .maxVelocityMetersPerSec);
}

TEST_CASE("A waypoint advances both ordinals", "[pathconstraints]") {
  GlobalConstraintsGuard guard;

  PathConstraints constraints =
      PathConstraints{}
          .SetMaxVelocityMetersPerSec({RangedConstraint{2.0, 1, 1}})
          .SetMaxVelocityDegPerSec({RangedConstraint{200.0, 1, 1}});
  Path path = MakePath({Waypoint{0.0, 0.0, Rotation2d{}},
                        Waypoint{1.0, 0.0, Rotation2d{}}},
                       constraints);

  std::vector<bline::path::ConstrainedPathElement> resolved =
      path.GetPathElementsWithConstraints();
  const auto& first = std::get<WaypointConstraint>(*resolved[0].second);
  const auto& second = std::get<WaypointConstraint>(*resolved[1].second);

  RequireNear(kTestGlobals.maxVelocityMetersPerSec,
              first.maxVelocityMetersPerSec);
  RequireNear(kTestGlobals.maxVelocityDegPerSec, first.maxVelocityDegPerSec);
  RequireNear(2.0, second.maxVelocityMetersPerSec);
  RequireNear(200.0, second.maxVelocityDegPerSec);
}

TEST_CASE("Overlapping ranges resolve to the first one declared",
          "[pathconstraints]") {
  GlobalConstraintsGuard guard;

  // Java scans the list in order and returns the first range containing the
  // ordinal, so declaration order decides, not specificity. Asserted rather than
  // assumed, because it is the kind of detail a rewrite would "improve".
  PathConstraints constraints = PathConstraints{}.SetMaxVelocityMetersPerSec(
      {RangedConstraint{1.5, 0, 5}, RangedConstraint{4.0, 0, 0}});
  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0}},
                       constraints);

  RequireNear(1.5, std::get<TranslationTargetConstraint>(
                       *path.GetPathElementsWithConstraints()[0].second)
                       .maxVelocityMetersPerSec);
}

TEST_CASE("An ordinal outside every range falls back to the global default",
          "[pathconstraints]") {
  GlobalConstraintsGuard guard;

  PathConstraints constraints =
      PathConstraints{}.SetMaxAccelerationMetersPerSec2(
          {RangedConstraint{1.0, 5, 9}});
  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0}},
                       constraints);

  RequireNear(kTestGlobals.maxAccelerationMetersPerSec2,
              std::get<TranslationTargetConstraint>(
                  *path.GetPathElementsWithConstraints()[0].second)
                  .maxAccelerationMetersPerSec2);
}

TEST_CASE("A minimum equal to its maximum is not a conflict",
          "[pathconstraints]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  // The Java check is a strict >, so equality is allowed through with the
  // minimum intact.
  PathConstraints constraints = PathConstraints{}
                                    .SetMaxVelocityMetersPerSec(2.0)
                                    .SetMinVelocityMetersPerSec(2.0);
  Path path = MakePath({TranslationTarget{1.0, 0.0}}, constraints);

  std::vector<bline::path::ConstrainedPathElement> elements =
      path.GetPathElementsWithConstraints();
  const auto& resolved =
      std::get<TranslationTargetConstraint>(*elements[0].second);
  RequireNear(2.0, resolved.maxVelocityMetersPerSec);
  RequireNear(2.0, resolved.minVelocityMetersPerSec);
  REQUIRE_FALSE(alerts.Contains("Path constraint conflict"));
}

TEST_CASE("The rotation half conflicts independently of the translation half",
          "[pathconstraints]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  PathConstraints constraints = PathConstraints{}
                                    .SetMaxVelocityDegPerSec(100.0)
                                    .SetMinVelocityDegPerSec(200.0)
                                    .SetMaxVelocityMetersPerSec(3.0)
                                    .SetMinVelocityMetersPerSec(1.0);
  Path path = MakePath({Waypoint{0.0, 0.0, Rotation2d{}},
                        Waypoint{1.0, 0.0, Rotation2d{}}},
                       constraints);

  std::vector<bline::path::ConstrainedPathElement> elements =
      path.GetPathElementsWithConstraints();
  const auto& resolved = std::get<WaypointConstraint>(*elements[0].second);

  // Translation is untouched by the rotation conflict.
  RequireNear(3.0, resolved.maxVelocityMetersPerSec);
  RequireNear(1.0, resolved.minVelocityMetersPerSec);
  // Rotation falls back to the global maximum with no baseline.
  RequireNear(kTestGlobals.maxVelocityDegPerSec, resolved.maxVelocityDegPerSec);
  RequireNear(0.0, resolved.minVelocityDegPerSec);
  REQUIRE(alerts.Contains("rotation velocity"));
  REQUIRE_FALSE(alerts.Contains("translation velocity"));
}

TEST_CASE("End tolerances prefer the path override and fall back to the global",
          "[pathconstraints]") {
  GlobalConstraintsGuard guard;

  Path withDefaults = MakePath({TranslationTarget{0.0, 0.0}}, PathConstraints{});
  RequireNear(kTestGlobals.endTranslationToleranceMeters,
              withDefaults.GetEndTranslationToleranceMeters());
  RequireNear(kTestGlobals.endRotationToleranceDeg,
              withDefaults.GetEndRotationToleranceDeg());

  Path withOverrides =
      MakePath({TranslationTarget{0.0, 0.0}},
               PathConstraints{}
                   .SetEndTranslationToleranceMeters(0.25)
                   .SetEndRotationToleranceDeg(7.5));
  RequireNear(0.25, withOverrides.GetEndTranslationToleranceMeters());
  RequireNear(7.5, withOverrides.GetEndRotationToleranceDeg());
}
