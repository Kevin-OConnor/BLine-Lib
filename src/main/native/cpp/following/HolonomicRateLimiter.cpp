// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/following/HolonomicRateLimiter.hpp"

#include <cmath>

#include "bline/detail/JavaMath.hpp"

namespace bline::following::HolonomicRateLimiter {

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
    omega = detail::Clamp(omega, -maxAngularVelocityRadiansPerSec,
                          maxAngularVelocityRadiansPerSec);
  }

  if (dt <= 0) {
    return wpi::math::ChassisVelocities{
        wpi::units::meters_per_second_t{vx},
        wpi::units::meters_per_second_t{vy},
        wpi::units::radians_per_second_t{omega}};
  }

  double desiredAcceleration = std::hypot(vx - lastVx, vy - lastVy) / dt;

  double obtainableAcceleration = detail::Clamp(
      desiredAcceleration, 0, maxTranslationalAccelerationMetersPerSec2);

  double theta = std::atan2(vy - lastVy, vx - lastVx);

  double desiredOmegaAcceleration = (omega - lastOmega) / dt;

  double obtainableOmegaAcceleration =
      detail::Clamp(desiredOmegaAcceleration,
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
