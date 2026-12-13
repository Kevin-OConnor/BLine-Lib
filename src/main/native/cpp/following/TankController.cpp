// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "TankController.hpp"

#include <cmath>
#include <numbers>

#include <wpi/math/util/MathUtil.hpp>

#include "bline/detail/JavaMath.hpp"

namespace bline::following {

using path::DriveDirection;

namespace {

double AngleModulus(double radians) {
  return wpi::math::AngleModulus(wpi::units::radian_t{radians}).value();
}

}  // namespace

TankController::TankController(
    const wpi::math::ChassisVelocities& initialMeasured)
    : m_command{initialMeasured.vx.value(), initialMeasured.omega.value()} {}

TankController::Target TankController::GetTarget(
    double fieldVx, double fieldVy, const wpi::math::Pose2d& pose,
    bool atFinalPosition, const std::optional<double>& finalHeading,
    double headingTolerance, DriveDirection direction) {
  const double measured = pose.Rotation().Radians().value();
  if (atFinalPosition) {
    const double heading = finalHeading.value_or(measured);
    const bool steer =
        std::abs(AngleModulus(heading - measured)) > headingTolerance;
    return Target{0, heading, steer, true};
  }

  const double magnitude = std::hypot(fieldVx, fieldVy);
  const double heading =
      magnitude > 1e-9
          ? std::atan2(fieldVy, fieldVx) +
                (direction == DriveDirection::kBackward ? std::numbers::pi : 0)
          : measured;
  // Scaling forward speed by heading alignment is what stops a tank from
  // driving hard along a direction it is not yet pointing in.
  const double alignment =
      detail::Max(0.0, std::cos(AngleModulus(heading - measured)));
  return Target{
      magnitude * alignment * (direction == DriveDirection::kBackward ? -1 : 1),
      heading, magnitude > 1e-9, false};
}

TankRateLimiter::Result TankController::Limit(
    const Target& target, double omega, const TankRateLimiter::Limits& limits,
    double dt, DriveDirection direction) {
  // Arrival is a positional handoff: translation stops immediately while
  // heading continues through the angular limiter. Sensor settling is not a
  // prerequisite.
  if (target.stopTranslation) {
    m_command = TankRateLimiter::Velocity{0, m_command.omega};
  }
  const TankRateLimiter::Result result = TankRateLimiter::Limit(
      m_command, TankRateLimiter::Velocity{target.forward, omega}, limits, dt,
      direction);
  m_command = result.velocity;
  return result;
}

void TankController::Stop() { m_command = TankRateLimiter::Velocity{0, 0}; }

void TankController::OverrideOmega(double omega) {
  m_command = TankRateLimiter::Velocity{m_command.forward, omega};
}

}  // namespace bline::following
