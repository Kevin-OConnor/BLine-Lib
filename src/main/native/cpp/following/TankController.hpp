// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <optional>

#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>

#include "bline/following/TankRateLimiter.hpp"
#include "bline/path/DriveDirection.hpp"

/**
 * Converts field-relative guidance into forward travel or final-heading
 * alignment.
 *
 * The C++ line of `bline.following.TankController`. Internal.
 */
namespace bline::following {

class TankController {
 public:
  /** What the tank should do this cycle. */
  struct Target {
    double forward{};
    double heading{};
    bool steer{};
    bool stopTranslation{};
  };

  explicit TankController(const wpi::math::ChassisVelocities& initialMeasured);

  Target GetTarget(double fieldVx, double fieldVy,
                   const wpi::math::Pose2d& pose, bool atFinalPosition,
                   const std::optional<double>& finalHeading,
                   double headingTolerance, path::DriveDirection direction);

  TankRateLimiter::Result Limit(const Target& target, double omega,
                                const TankRateLimiter::Limits& limits,
                                double dt, path::DriveDirection direction);

  void Stop();
  void OverrideOmega(double omega);
  TankRateLimiter::Velocity CommandedVelocity() const { return m_command; }

 private:
  TankRateLimiter::Velocity m_command;
};

}  // namespace bline::following
