// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "TranslationGuidance.hpp"

#include <cmath>

#include "bline/detail/JavaMath.hpp"

namespace bline::following {

void TranslationGuidance::Reset(double toleranceMeters) {
  m_distance.Reset();
  m_crossTrack.Reset();
  m_distance.SetTolerance(toleranceMeters);
  m_crossTrack.SetTolerance(toleranceMeters);
}

TranslationGuidance::Result TranslationGuidance::Calculate(
    const wpi::math::Pose2d& pose, const wpi::math::Translation2d& target,
    double remaining, const TranslationProgress::CrossTrack& track,
    const path::PreparedPath::TranslationLimits& limits, bool applyMinimum) {
  const double bearing = std::atan2(target.Y().value() - pose.Y().value(),
                                    target.X().value() - pose.X().value());
  const double raw = -m_distance.Calculate(remaining, 0);
  // Bound the distance request before adding cross-track, so it cannot
  // overwhelm that correction.
  const double clamped = detail::Clamp(raw, -limits.maxVelocityMetersPerSec,
                                       limits.maxVelocityMetersPerSec);
  const double speed =
      MinimumMagnitude(clamped, limits.minVelocityMetersPerSec,
                       limits.maxVelocityMetersPerSec, remaining, applyMinimum);

  // Cross-track is intentionally not clamped here; the final vector goes
  // through the chassis limiter. Correct toward the line along the segment
  // normal, independent of the target bearing -- correcting along the bearing
  // is what let longitudinal distance leak into the lateral term before.
  const wpi::math::Translation2d normal = track.leftNormal;
  const double correction =
      normal.Norm().value() == 0 ? 0 : -m_crossTrack.Calculate(track.errorMeters, 0);
  const double vx =
      speed * std::cos(bearing) - correction * normal.X().value();
  const double vy =
      speed * std::sin(bearing) - correction * normal.Y().value();
  return Result{vx,
                vy,
                raw,
                clamped,
                speed,
                std::abs(speed) > std::abs(clamped) + 1e-9,
                correction};
}

double TranslationGuidance::MinimumMagnitude(double value, double minimum,
                                             double maximum,
                                             double directionWhenZero,
                                             bool enabled) {
  if (!enabled || minimum <= 0) {
    return value;
  }
  const double bounded = maximum > 0 ? detail::Min(minimum, maximum) : minimum;
  if (std::abs(value) >= bounded) {
    return value;
  }
  double sign = detail::Signum(value);
  if (sign == 0) {
    sign = detail::Signum(directionWhenZero);
  }
  return (sign == 0 ? 1.0 : sign) * bounded;
}

}  // namespace bline::following
