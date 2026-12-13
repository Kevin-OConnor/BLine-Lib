// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>

#include "TranslationProgress.hpp"
#include "bline/path/PreparedPath.hpp"

/**
 * Combines distance and cross-track feedback into the field-relative velocity
 * both drivetrains ask for.
 *
 * The C++ line of `bline.following.TranslationGuidance`. Internal.
 */
namespace bline::following {

class TranslationGuidance {
 public:
  /** The requested field vector and every intermediate the trace records. */
  struct Result {
    double vx{};
    double vy{};
    double rawSpeed{};
    double clampedSpeed{};
    double speed{};
    bool minimumApplied{};
    double crossTrackOutput{};
  };

  TranslationGuidance(wpi::math::PIDController distance,
                      wpi::math::PIDController crossTrack)
      : m_distance{distance}, m_crossTrack{crossTrack} {}

  /** Clears accumulated state and installs the end tolerance. */
  void Reset(double toleranceMeters);

  Result Calculate(const wpi::math::Pose2d& pose,
                   const wpi::math::Translation2d& target, double remaining,
                   const TranslationProgress::CrossTrack& track,
                   const path::PreparedPath::TranslationLimits& limits,
                   bool applyMinimum);

  /**
   * Raises a command to a minimum magnitude, to overcome static friction.
   *
   * When the value is zero the sign comes from `directionWhenZero`, and if that
   * is zero too the fallback is positive. Both fallbacks matter: this is called
   * with a controller output that can legitimately be exactly zero. Shared with
   * the rotational path, which is why it is public here and static in Java.
   */
  static double MinimumMagnitude(double value, double minimum, double maximum,
                                 double directionWhenZero, bool enabled);

 private:
  wpi::math::PIDController m_distance;
  wpi::math::PIDController m_crossTrack;
};

}  // namespace bline::following
