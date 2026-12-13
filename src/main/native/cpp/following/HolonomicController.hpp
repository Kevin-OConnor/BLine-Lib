// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>

#include "bline/path/PreparedPath.hpp"

/**
 * Keeps field-relative command history for swerve and mecanum; robot I/O stays
 * robot-relative.
 *
 * The C++ line of `bline.following.HolonomicController`. Internal.
 */
namespace bline::following {

class HolonomicController {
 public:
  HolonomicController(const wpi::math::ChassisVelocities& measured,
                      const wpi::math::Rotation2d& heading);

  wpi::math::ChassisVelocities Limit(
      double vx, double vy, double omega, double dt,
      const path::PreparedPath::TranslationLimits& translation,
      const path::PreparedPath::RotationLimits& rotation, bool atPosition,
      bool atHeading, bool overrideActive, bool bypassRotation);

  wpi::math::ChassisVelocities RobotRelativeCommand(
      const wpi::math::Rotation2d& heading) const;

  void Stop();

 private:
  wpi::math::ChassisVelocities m_command;
};

}  // namespace bline::following
