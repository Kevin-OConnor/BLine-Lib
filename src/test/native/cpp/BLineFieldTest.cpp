// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// The C++ line of src/test/java/frc/robot/lib/BLine/BLineFieldTest.java.

#include <stdexcept>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "BLineTestSupport.hpp"
#include "bline/field/BLineField.hpp"
#include "bline/path/Path.hpp"

using namespace wpi::units::literals;  // NOLINT(build/namespaces)

using bline::path::DefaultGlobalConstraints;
using bline::path::Path;
using bline::path::PathElement;
using bline::path::TranslationTarget;
using bline::testsupport::GlobalConstraintsGuard;
using bline::testsupport::kTestGlobals;
using wpi::math::Pose2d;
using wpi::math::Translation2d;

namespace {

void RequireNear(double expected, double actual) {
  REQUIRE_THAT(actual, Catch::Matchers::WithinAbs(expected, 1e-9));
}

Path MakePath(std::vector<PathElement> elements) {
  return Path{std::move(elements), std::nullopt, kTestGlobals};
}

/** Clears the generated-name registry around a test. @see D5 in the plan. */
class AutoNameGuard {
 public:
  AutoNameGuard() { bline::field::BLineField::ClearAutoNames(); }
  ~AutoNameGuard() { bline::field::BLineField::ClearAutoNames(); }

  AutoNameGuard(const AutoNameGuard&) = delete;
  AutoNameGuard& operator=(const AutoNameGuard&) = delete;
  AutoNameGuard(AutoNameGuard&&) = delete;
  AutoNameGuard& operator=(AutoNameGuard&&) = delete;
};

std::vector<Translation2d> TranslationsOf(wpi::Field2d& field,
                                          const std::string& objectName) {
  std::vector<Translation2d> translations;
  for (const Pose2d& pose : field.GetObject(objectName)->GetPoses()) {
    translations.push_back(pose.Translation());
  }
  return translations;
}

}  // namespace

TEST_CASE("Display poses point toward the next vertex", "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d field;

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0},
                        TranslationTarget{1.0, 1.0}});

  std::string objectName = bline::field::BLineField::DrawPath(&field, "MyPath", path);
  std::vector<Pose2d> poses = field.GetObject(objectName)->GetPoses();

  REQUIRE(objectName == "MyPathTrajectory");
  REQUIRE(poses.size() == 3);
  RequireNear(0.0, poses[0].Translation().X().value());
  RequireNear(0.0, poses[0].Rotation().Degrees().value());
  RequireNear(1.0, poses[1].Translation().X().value());
  RequireNear(90.0, poses[1].Rotation().Degrees().value());
  RequireNear(1.0, poses[2].Translation().Y().value());
  // The last point has no next vertex, so it inherits the previous direction.
  RequireNear(90.0, poses[2].Rotation().Degrees().value());
}

TEST_CASE("Coincident points are skipped when choosing a direction",
          "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d field;

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{0.0, 0.0},
                        TranslationTarget{0.0, 2.0}});

  std::string objectName = bline::field::BLineField::DrawPath(&field, "MyPath", path);
  std::vector<Pose2d> poses = field.GetObject(objectName)->GetPoses();

  REQUIRE(poses.size() == 3);
  // All three face +Y: the duplicate does not produce a zero-length direction.
  RequireNear(90.0, poses[0].Rotation().Degrees().value());
  RequireNear(90.0, poses[1].Rotation().Degrees().value());
  RequireNear(90.0, poses[2].Rotation().Degrees().value());
}

TEST_CASE("Generated names are unique per field", "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d field;

  Path firstPath =
      MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0}});
  Path secondPath =
      MakePath({TranslationTarget{2.0, 0.0}, TranslationTarget{3.0, 0.0}});

  std::string firstName = bline::field::BLineField::DrawPath(&field, firstPath);
  std::string secondName = bline::field::BLineField::DrawPath(&field, secondPath);

  REQUIRE(firstName != secondName);
  REQUIRE(firstName == "BLinePath0Trajectory");
  REQUIRE(secondName == "BLinePath1Trajectory");
  REQUIRE(TranslationsOf(field, firstName) == firstPath.GetTranslations());
  REQUIRE(TranslationsOf(field, secondName) == secondPath.GetTranslations());
}

TEST_CASE("A generated name is reused for the same path instance",
          "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d field;

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0}});

  std::string firstName = bline::field::BLineField::DrawPath(&field, path);
  // Mutating the path must not cost it its display slot. This is the case that
  // rules out keying the registry on path geometry rather than identity.
  path.SetElement(1, TranslationTarget{2.0, 0.0});
  std::string secondName = bline::field::BLineField::DrawPath(&field, path);

  REQUIRE(firstName == secondName);
  std::vector<Translation2d> drawn = TranslationsOf(field, firstName);
  REQUIRE(drawn.size() == 2);
  RequireNear(0.0, drawn[0].X().value());
  RequireNear(2.0, drawn[1].X().value());
}

TEST_CASE("Generated names count from zero per field", "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d firstField;
  wpi::Field2d secondField;

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0}});

  REQUIRE(bline::field::BLineField::DrawPath(&firstField, path) ==
          "BLinePath0Trajectory");
  // A different field gets its own counter, not a continuation of the first.
  REQUIRE(bline::field::BLineField::DrawPath(&secondField, path) ==
          "BLinePath0Trajectory");
}

TEST_CASE("The Trajectory suffix is appended exactly once", "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d field;

  Path path = MakePath({TranslationTarget{0.0, 0.0}});

  REQUIRE(bline::field::BLineField::DrawPath(&field, "Shared", path) ==
          "SharedTrajectory");
  REQUIRE(bline::field::BLineField::DrawPath(&field, "SharedTrajectory", path) ==
          "SharedTrajectory");
  // The match is case-insensitive, but the caller's spelling is kept.
  REQUIRE(bline::field::BLineField::DrawPath(&field, "sharedtrajectory", path) ==
          "sharedtrajectory");
}

TEST_CASE("Explicit names are trimmed", "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d field;

  Path path = MakePath({TranslationTarget{0.0, 0.0}});

  REQUIRE(bline::field::BLineField::DrawPath(&field, "  Padded  ", path) ==
          "PaddedTrajectory");
}

TEST_CASE("Reusing an explicit name updates the same slot", "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d field;

  Path firstPath =
      MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0}});
  Path secondPath =
      MakePath({TranslationTarget{2.0, 0.0}, TranslationTarget{3.0, 0.0}});

  std::string firstName = bline::field::BLineField::DrawPath(&field, "Shared", firstPath);
  std::string secondName =
      bline::field::BLineField::DrawPath(&field, "Shared", secondPath);

  REQUIRE(firstName == secondName);
  REQUIRE(TranslationsOf(field, firstName) == secondPath.GetTranslations());
}

TEST_CASE("Invalid inputs are rejected", "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d field;

  Path path = MakePath({TranslationTarget{0.0, 0.0}});

  // Java rejects a null field, name or path with NullPointerException, and a
  // blank name with IllegalArgumentException. Here the path is a reference and
  // cannot be null, so only the field and the name have a null or blank case.
  REQUIRE_THROWS_AS(bline::field::BLineField::DrawPath(nullptr, path),
                    std::invalid_argument);
  REQUIRE_THROWS_AS(bline::field::BLineField::DrawPath(nullptr, "Path", path),
                    std::invalid_argument);
  REQUIRE_THROWS_AS(bline::field::BLineField::DrawPath(&field, " ", path),
                    std::invalid_argument);
  REQUIRE_THROWS_AS(bline::field::BLineField::DrawPath(&field, "", path),
                    std::invalid_argument);
}

TEST_CASE("Generated names always end with Trajectory", "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d field;

  for (int i = 0; i < 3; ++i) {
    Path path =
        MakePath({TranslationTarget{static_cast<double>(i), 0.0},
                  TranslationTarget{static_cast<double>(i) + 1.0, 0.0}});
    std::string name = bline::field::BLineField::DrawPath(&field, path);
    REQUIRE(name.ends_with("Trajectory"));
  }
}

TEST_CASE("An empty path draws nothing rather than failing", "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  bline::testsupport::AlertCapture alerts;
  wpi::Field2d field;

  // An invalid path reports no translations, so there is nothing to draw. The
  // helper still returns the name it would have used.
  Path invalid = MakePath({});
  REQUIRE_FALSE(invalid.IsValid());

  std::string name = bline::field::BLineField::DrawPath(&field, "Empty", invalid);
  REQUIRE(name == "EmptyTrajectory");
  REQUIRE(field.GetObject(name)->GetPoses().empty());
}

TEST_CASE("ToPoses handles a single point", "[blinefield]") {
  std::vector<Pose2d> poses = bline::field::BLineField::ToPoses(
      {Translation2d{1.0_m, 2.0_m}});

  REQUIRE(poses.size() == 1);
  RequireNear(1.0, poses[0].Translation().X().value());
  // Nothing to point at, so the rotation stays at the zero it started from.
  RequireNear(0.0, poses[0].Rotation().Degrees().value());
}

TEST_CASE("ClearAutoNames restarts the counter", "[blinefield]") {
  GlobalConstraintsGuard guard;
  AutoNameGuard names;
  wpi::Field2d field;

  Path first = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0}});
  REQUIRE(bline::field::BLineField::DrawPath(&field, first) == "BLinePath0Trajectory");

  bline::field::BLineField::ClearAutoNames();

  Path second =
      MakePath({TranslationTarget{2.0, 0.0}, TranslationTarget{3.0, 0.0}});
  REQUIRE(bline::field::BLineField::DrawPath(&field, second) == "BLinePath0Trajectory");
}
