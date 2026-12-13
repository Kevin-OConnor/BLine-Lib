// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "HolonomicController.hpp"

#include <numbers>

#include "bline/following/HolonomicRateLimiter.hpp"

namespace bline::following {

namespace {

constexpr double ToRadians(double degrees) {
  return degrees * std::numbers::pi / 180.0;
}

wpi::math::ChassisVelocities Make(double vx, double vy, double omega) {
  return wpi::math::ChassisVelocities{
      wpi::units::meters_per_second_t{vx},
      wpi::units::meters_per_second_t{vy},
      wpi::units::radians_per_second_t{omega}};
}

}  // namespace

HolonomicController::HolonomicController(
    const wpi::math::ChassisVelocities& measured,
    const wpi::math::Rotation2d& heading)
    : m_command{measured.ToFieldRelative(heading)} {}

wpi::math::ChassisVelocities HolonomicController::Limit(
    double vx, double vy, double omega, double dt,
    const path::PreparedPath::TranslationLimits& translation,
    const path::PreparedPath::RotationLimits& rotation, bool atPosition,
    bool atHeading, bool overrideActive, bool bypassRotation) {
  m_command = HolonomicRateLimiter::Limit(
      Make(vx, vy, omega), m_command, dt,
      translation.maxAccelerationMetersPerSec2,
      ToRadians(rotation.maxAccelerationDegPerSec2),
      translation.maxVelocityMetersPerSec,
      ToRadians(rotation.maxVelocityDegPerSec));

  double outVx = m_command.vx.value();
  double outVy = m_command.vy.value();
  double outOmega = m_command.omega.value();
  if (atPosition) {
    outVx = 0;
    outVy = 0;
    if (!overrideActive && atHeading) {
      outOmega = 0;
    }
  }
  if (bypassRotation) {
    outOmega = omega;
  }
  // Java mutates the ChassisVelocities in place and returns the same object,
  // so the stored command carries the zeroing forward into the next tick's
  // acceleration limit. Rebuilding it here is the same thing.
  m_command = Make(outVx, outVy, outOmega);
  return m_command;
}

wpi::math::ChassisVelocities HolonomicController::RobotRelativeCommand(
    const wpi::math::Rotation2d& heading) const {
  return m_command.ToRobotRelative(heading);
}

void HolonomicController::Stop() {
  m_command = wpi::math::ChassisVelocities{};
}

}  // namespace bline::following
