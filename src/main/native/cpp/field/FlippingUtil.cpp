// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/field/FlippingUtil.hpp"

#include <atomic>
#include <numbers>

namespace bline::field::FlippingUtil {

namespace {

std::atomic<FieldSymmetry>& SymmetryTypeStorage() {
  static std::atomic<FieldSymmetry> storage{FieldSymmetry::kRotational};
  return storage;
}

std::atomic<double>& FieldSizeXStorage() {
  static std::atomic<double> storage{16.54};
  return storage;
}

std::atomic<double>& FieldSizeYStorage() {
  static std::atomic<double> storage{8.07};
  return storage;
}

/**
 * A half turn, built the way the Java line builds `Rotation2d.PI`: from an
 * exact `std::numbers::pi` in radians, so the stored cosine and sine are
 * `cos(pi)` and `sin(pi)` and not the slightly different values a degrees-based
 * spelling would produce.
 */
wpi::math::Rotation2d HalfTurn() {
  return wpi::math::Rotation2d{
      wpi::units::radian_t{std::numbers::pi}};
}

}  // namespace

FieldSymmetry GetSymmetryType() {
  return SymmetryTypeStorage().load(std::memory_order_relaxed);
}

void SetSymmetryType(FieldSymmetry symmetryType) {
  SymmetryTypeStorage().store(symmetryType, std::memory_order_relaxed);
}

double GetFieldSizeX() {
  return FieldSizeXStorage().load(std::memory_order_relaxed);
}

void SetFieldSizeX(double fieldSizeX) {
  FieldSizeXStorage().store(fieldSizeX, std::memory_order_relaxed);
}

double GetFieldSizeY() {
  return FieldSizeYStorage().load(std::memory_order_relaxed);
}

void SetFieldSizeY(double fieldSizeY) {
  FieldSizeYStorage().store(fieldSizeY, std::memory_order_relaxed);
}

wpi::math::Translation2d FlipFieldPosition(
    const wpi::math::Translation2d& pos) {
  if (GetSymmetryType() == FieldSymmetry::kMirrored) {
    return wpi::math::Translation2d{
        wpi::units::meter_t{GetFieldSizeX() - pos.X().value()}, pos.Y()};
  }
  return wpi::math::Translation2d{
      wpi::units::meter_t{GetFieldSizeX() - pos.X().value()},
      wpi::units::meter_t{GetFieldSizeY() - pos.Y().value()}};
}

wpi::math::Rotation2d FlipFieldRotation(const wpi::math::Rotation2d& rotation) {
  if (GetSymmetryType() == FieldSymmetry::kMirrored) {
    return HalfTurn() - rotation;
  }
  return rotation - HalfTurn();
}

wpi::math::Pose2d FlipFieldPose(const wpi::math::Pose2d& pose) {
  return wpi::math::Pose2d{FlipFieldPosition(pose.Translation()),
                           FlipFieldRotation(pose.Rotation())};
}

wpi::math::Translation2d MirrorFieldPosition(
    const wpi::math::Translation2d& pos) {
  return wpi::math::Translation2d{
      pos.X(), wpi::units::meter_t{GetFieldSizeY() - pos.Y().value()}};
}

wpi::math::Rotation2d MirrorFieldRotation(
    const wpi::math::Rotation2d& rotation) {
  return wpi::math::Rotation2d{
      wpi::units::radian_t{-rotation.Radians().value()}};
}

wpi::math::Pose2d MirrorFieldPose(const wpi::math::Pose2d& pose) {
  return wpi::math::Pose2d{MirrorFieldPosition(pose.Translation()),
                           MirrorFieldRotation(pose.Rotation())};
}

wpi::math::ChassisVelocities FlipFieldSpeeds(
    const wpi::math::ChassisVelocities& fieldSpeeds) {
  if (GetSymmetryType() == FieldSymmetry::kMirrored) {
    return wpi::math::ChassisVelocities{-fieldSpeeds.vx, fieldSpeeds.vy,
                                        -fieldSpeeds.omega};
  }
  return wpi::math::ChassisVelocities{-fieldSpeeds.vx, -fieldSpeeds.vy,
                                      fieldSpeeds.omega};
}

std::vector<double> FlipFeedforwards(std::span<const double> feedforwards) {
  if (GetSymmetryType() == FieldSymmetry::kMirrored) {
    if (feedforwards.size() == 4) {
      return {feedforwards[1], feedforwards[0], feedforwards[3],
              feedforwards[2]};
    }
    if (feedforwards.size() == 2) {
      return {feedforwards[1], feedforwards[0]};
    }
    // Java: `yield feedforwards; // idk`. Any other length passes through.
  }
  return {feedforwards.begin(), feedforwards.end()};
}

std::vector<double> FlipFeedforwardXs(std::span<const double> feedforwardXs) {
  return FlipFeedforwards(feedforwardXs);
}

std::vector<double> FlipFeedforwardYs(std::span<const double> feedforwardYs) {
  std::vector<double> flippedFeedforwardYs = FlipFeedforwards(feedforwardYs);
  if (GetSymmetryType() == FieldSymmetry::kMirrored) {
    // Y directions also need to be inverted.
    for (double& value : flippedFeedforwardYs) {
      value *= -1;
    }
  }
  return flippedFeedforwardYs;
}

}  // namespace bline::field::FlippingUtil
