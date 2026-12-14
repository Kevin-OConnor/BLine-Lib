// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/following/HolonomicRateLimiter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <string_view>

namespace bline::following::HolonomicRateLimiter {

namespace {

/**
 * Rejects an acceleration cap that would invert the clamp bounds below.
 *
 * `std::clamp` is undefined behavior when its bounds are inverted, so the
 * caps are checked here rather than discovered there. Negative zero is a cap
 * of -0.0, which inverts `[-max, max]`, so it is rejected alongside the
 * ordinary negatives; +0.0 is a legitimate "hold the previous speed" cap.
 */
void NonNegativeCap(double value, std::string_view name) {
  if (std::isnan(value) || std::signbit(value)) {
    throw std::invalid_argument{
        std::string{name} + " must be a non-negative acceleration cap"};
  }
}

}  // namespace

wpi::math::ChassisVelocities Limit(
    const wpi::math::ChassisVelocities& desiredSpeeds,
    const wpi::math::ChassisVelocities& lastSpeeds, double dt,
    double maxTranslationalAccelerationMetersPerSec2,
    double maxAngularAccelerationRadiansPerSec2,
    double maxTranslationalVelocityMetersPerSec,
    double maxAngularVelocityRadiansPerSec) {
  // D2: unwrap the unit types once here, compute in raw double exactly as the
  // Java line does, and re-wrap once on the way out.
  double vx = desiredSpeeds.vx.value();
  double vy = desiredSpeeds.vy.value();
  double omega = desiredSpeeds.omega.value();

  const double lastVx = lastSpeeds.vx.value();
  const double lastVy = lastSpeeds.vy.value();
  const double lastOmega = lastSpeeds.omega.value();

  if (maxTranslationalVelocityMetersPerSec > 0 &&
      maxAngularVelocityRadiansPerSec > 0) {
    double desiredVelocity = std::hypot(vx, vy);
    if (desiredVelocity > maxTranslationalVelocityMetersPerSec) {
      double scaleFactor = maxTranslationalVelocityMetersPerSec / desiredVelocity;
      vx *= scaleFactor;
      vy *= scaleFactor;
    }
    omega = std::clamp(omega, -maxAngularVelocityRadiansPerSec,
                          maxAngularVelocityRadiansPerSec);
  }

  if (dt <= 0) {
    return wpi::math::ChassisVelocities{
        wpi::units::meters_per_second_t{vx},
        wpi::units::meters_per_second_t{vy},
        wpi::units::radians_per_second_t{omega}};
  }

  NonNegativeCap(maxTranslationalAccelerationMetersPerSec2,
                 "maxTranslationalAccelerationMetersPerSec2");
  NonNegativeCap(maxAngularAccelerationRadiansPerSec2,
                 "maxAngularAccelerationRadiansPerSec2");

  double desiredAcceleration = std::hypot(vx - lastVx, vy - lastVy) / dt;

  double obtainableAcceleration = std::clamp(
      desiredAcceleration, 0.0, maxTranslationalAccelerationMetersPerSec2);

  double theta = std::atan2(vy - lastVy, vx - lastVx);

  double desiredOmegaAcceleration = (omega - lastOmega) / dt;

  double obtainableOmegaAcceleration =
      std::clamp(desiredOmegaAcceleration,
                    -maxAngularAccelerationRadiansPerSec2,
                    maxAngularAccelerationRadiansPerSec2);

  return wpi::math::ChassisVelocities{
      wpi::units::meters_per_second_t{lastVx + std::cos(theta) *
                                                   obtainableAcceleration * dt},
      wpi::units::meters_per_second_t{lastVy + std::sin(theta) *
                                                   obtainableAcceleration * dt},
      wpi::units::radians_per_second_t{
          lastOmega + obtainableOmegaAcceleration * dt}};
}

}  // namespace bline::following::HolonomicRateLimiter
