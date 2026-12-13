// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include <array>
#include <numbers>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "BLineTestSupport.hpp"
#include "bline/field/FlippingUtil.hpp"

using namespace wpi::units::literals;  // NOLINT(build/namespaces)

using bline::field::FlippingUtil::FieldSymmetry;
using bline::testsupport::FieldConfigGuard;
using wpi::math::Pose2d;
using wpi::math::Rotation2d;
using wpi::math::Translation2d;

namespace {

constexpr double kEpsilon = 1e-12;

void RequireNear(double expected, double actual) {
  REQUIRE_THAT(actual, Catch::Matchers::WithinAbs(expected, kEpsilon));
}

void RequireRotationNear(const Rotation2d& expected, const Rotation2d& actual) {
  // Compared as a cosine/sine pair, which is the whole of a Rotation2d's state.
  // Comparing radians would be equivalent but would put an atan2 between the
  // assertion and the thing under test for no benefit.
  RequireNear(expected.Cos(), actual.Cos());
  RequireNear(expected.Sin(), actual.Sin());
}

Rotation2d Radians(double value) {
  return Rotation2d{wpi::units::radian_t{value}};
}

}  // namespace

TEST_CASE("Field defaults match the Java line", "[flippingutil]") {
  // The same three numbers BehavioralCompatibilityTest pins on the Java side.
  REQUIRE(bline::field::FlippingUtil::GetSymmetryType() == FieldSymmetry::kRotational);
  RequireNear(16.54, bline::field::FlippingUtil::GetFieldSizeX());
  RequireNear(8.07, bline::field::FlippingUtil::GetFieldSizeY());
}

TEST_CASE("Field configuration round-trips through the accessors",
          "[flippingutil]") {
  FieldConfigGuard guard;

  bline::field::FlippingUtil::SetSymmetryType(FieldSymmetry::kMirrored);
  bline::field::FlippingUtil::SetFieldSizeX(18.0);
  bline::field::FlippingUtil::SetFieldSizeY(9.0);

  REQUIRE(bline::field::FlippingUtil::GetSymmetryType() == FieldSymmetry::kMirrored);
  RequireNear(18.0, bline::field::FlippingUtil::GetFieldSizeX());
  RequireNear(9.0, bline::field::FlippingUtil::GetFieldSizeY());
}

TEST_CASE("Rotational symmetry flips both axes", "[flippingutil]") {
  FieldConfigGuard guard;
  bline::field::FlippingUtil::SetSymmetryType(FieldSymmetry::kRotational);
  bline::field::FlippingUtil::SetFieldSizeX(18.0);
  bline::field::FlippingUtil::SetFieldSizeY(9.0);

  Translation2d flipped = bline::field::FlippingUtil::FlipFieldPosition(
      Translation2d{1.25_m, 2.5_m});
  RequireNear(16.75, flipped.X().value());
  RequireNear(6.5, flipped.Y().value());

  RequireRotationNear(Radians(-std::numbers::pi / 2),
                      bline::field::FlippingUtil::FlipFieldRotation(
                          Radians(std::numbers::pi / 2)));
}

TEST_CASE("Mirrored symmetry flips only the X axis", "[flippingutil]") {
  FieldConfigGuard guard;
  bline::field::FlippingUtil::SetSymmetryType(FieldSymmetry::kMirrored);
  bline::field::FlippingUtil::SetFieldSizeX(18.0);
  bline::field::FlippingUtil::SetFieldSizeY(9.0);

  Translation2d flipped = bline::field::FlippingUtil::FlipFieldPosition(
      Translation2d{1.25_m, 2.5_m});
  RequireNear(16.75, flipped.X().value());
  RequireNear(2.5, flipped.Y().value());

  // Reflection about the Y axis: theta becomes pi - theta.
  RequireRotationNear(Radians(std::numbers::pi / 2),
                      bline::field::FlippingUtil::FlipFieldRotation(
                          Radians(std::numbers::pi / 2)));
  RequireRotationNear(Radians(std::numbers::pi * 3 / 4),
                      bline::field::FlippingUtil::FlipFieldRotation(
                          Radians(std::numbers::pi / 4)));
}

TEST_CASE("Flipping a pose flips its translation and its rotation together",
          "[flippingutil]") {
  FieldConfigGuard guard;
  bline::field::FlippingUtil::SetSymmetryType(FieldSymmetry::kRotational);
  bline::field::FlippingUtil::SetFieldSizeX(18.0);
  bline::field::FlippingUtil::SetFieldSizeY(9.0);

  Pose2d pose{Translation2d{1.25_m, 2.5_m}, Radians(std::numbers::pi / 2)};
  Pose2d flipped = bline::field::FlippingUtil::FlipFieldPose(pose);

  RequireNear(16.75, flipped.Translation().X().value());
  RequireNear(6.5, flipped.Translation().Y().value());
  RequireRotationNear(
      bline::field::FlippingUtil::FlipFieldRotation(pose.Rotation()),
      flipped.Rotation());
}

TEST_CASE("Mirroring reflects Y and negates the rotation, whatever the symmetry",
          "[flippingutil]") {
  FieldConfigGuard guard;
  bline::field::FlippingUtil::SetFieldSizeY(9.0);

  for (FieldSymmetry symmetry :
       {FieldSymmetry::kRotational, FieldSymmetry::kMirrored}) {
    // Mirroring reads no symmetry type in the Java line either; this asserts
    // that rather than assuming it.
    bline::field::FlippingUtil::SetSymmetryType(symmetry);

    Translation2d mirrored = bline::field::FlippingUtil::MirrorFieldPosition(
        Translation2d{1.25_m, 2.5_m});
    RequireNear(1.25, mirrored.X().value());
    RequireNear(6.5, mirrored.Y().value());

    RequireRotationNear(Radians(-0.75),
                        bline::field::FlippingUtil::MirrorFieldRotation(Radians(0.75)));

    Pose2d mirroredPose = bline::field::FlippingUtil::MirrorFieldPose(
        Pose2d{Translation2d{1.25_m, 2.5_m}, Radians(0.75)});
    RequireNear(1.25, mirroredPose.Translation().X().value());
    RequireNear(6.5, mirroredPose.Translation().Y().value());
    RequireRotationNear(Radians(-0.75), mirroredPose.Rotation());
  }
}

TEST_CASE("Flipping speeds negates the axes the symmetry reverses",
          "[flippingutil]") {
  FieldConfigGuard guard;
  wpi::math::ChassisVelocities speeds{1.0_mps, -2.0_mps, 3.0_rad_per_s};

  bline::field::FlippingUtil::SetSymmetryType(FieldSymmetry::kRotational);
  wpi::math::ChassisVelocities rotational =
      bline::field::FlippingUtil::FlipFieldSpeeds(speeds);
  RequireNear(-1.0, rotational.vx.value());
  RequireNear(2.0, rotational.vy.value());
  RequireNear(3.0, rotational.omega.value());

  bline::field::FlippingUtil::SetSymmetryType(FieldSymmetry::kMirrored);
  wpi::math::ChassisVelocities mirrored =
      bline::field::FlippingUtil::FlipFieldSpeeds(speeds);
  RequireNear(-1.0, mirrored.vx.value());
  RequireNear(-2.0, mirrored.vy.value());
  RequireNear(-3.0, mirrored.omega.value());
}

TEST_CASE("Feedforwards pass through untouched under rotational symmetry",
          "[flippingutil]") {
  FieldConfigGuard guard;
  bline::field::FlippingUtil::SetSymmetryType(FieldSymmetry::kRotational);

  std::array<double, 4> input{1.0, 2.0, 3.0, 4.0};
  REQUIRE(bline::field::FlippingUtil::FlipFeedforwards(input) ==
          std::vector<double>{1.0, 2.0, 3.0, 4.0});
  REQUIRE(bline::field::FlippingUtil::FlipFeedforwardXs(input) ==
          std::vector<double>{1.0, 2.0, 3.0, 4.0});
  REQUIRE(bline::field::FlippingUtil::FlipFeedforwardYs(input) ==
          std::vector<double>{1.0, 2.0, 3.0, 4.0});
}

TEST_CASE("Feedforwards swap sides under mirrored symmetry", "[flippingutil]") {
  FieldConfigGuard guard;
  bline::field::FlippingUtil::SetSymmetryType(FieldSymmetry::kMirrored);

  std::array<double, 4> four{1.0, 2.0, 3.0, 4.0};
  std::array<double, 2> two{1.0, 2.0};
  REQUIRE(bline::field::FlippingUtil::FlipFeedforwards(four) ==
          std::vector<double>{2.0, 1.0, 4.0, 3.0});
  REQUIRE(bline::field::FlippingUtil::FlipFeedforwards(two) ==
          std::vector<double>{2.0, 1.0});
  // Y components swap sides and then invert.
  REQUIRE(bline::field::FlippingUtil::FlipFeedforwardYs(four) ==
          std::vector<double>{-2.0, -1.0, -4.0, -3.0});
}

TEST_CASE("Feedforwards of an unrecognized length pass through without mutating "
          "the caller",
          "[flippingutil]") {
  FieldConfigGuard guard;
  bline::field::FlippingUtil::SetSymmetryType(FieldSymmetry::kMirrored);

  std::array<double, 3> three{1.0, 2.0, 3.0};
  REQUIRE(bline::field::FlippingUtil::FlipFeedforwards(three) ==
          std::vector<double>{1.0, 2.0, 3.0});
  REQUIRE(bline::field::FlippingUtil::FlipFeedforwardYs(three) ==
          std::vector<double>{-1.0, -2.0, -3.0});
  // The documented divergence from the Java line, asserted so it stays true:
  // Java negates the caller's own array here, because its unrecognized-length
  // branch returns the array it was given. This line does not.
  REQUIRE(three == std::array<double, 3>{1.0, 2.0, 3.0});
}

TEST_CASE("Empty feedforwards are handled", "[flippingutil]") {
  FieldConfigGuard guard;
  bline::field::FlippingUtil::SetSymmetryType(FieldSymmetry::kMirrored);

  REQUIRE(bline::field::FlippingUtil::FlipFeedforwards({}).empty());
  REQUIRE(bline::field::FlippingUtil::FlipFeedforwardYs({}).empty());
}
