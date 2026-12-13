// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/following/TankRateLimiter.hpp"

#include <array>
#include <cmath>
#include <format>
#include <optional>
#include <stdexcept>
#include <string_view>

#include "bline/detail/JavaMath.hpp"

namespace bline::following {

using path::DriveDirection;

namespace {

constexpr int kAngularIntervals = 16;
constexpr int kRefinements = 3;
constexpr int kIntervalIterations = 40;
/** Inner speed-bound uncertainty, not a score deadband or a constraint allowance. */
constexpr double kSpeedPrecision = 0.005;
constexpr double kStepPrecisionFraction = 0.05;
constexpr double kFeasibilityEpsilon = 1e-10;

using Velocity = TankRateLimiter::Velocity;
using Limits = TankRateLimiter::Limits;

/** One evaluated next-state, scored against the requested field vector. */
struct Candidate {
  double forward;
  double omega;
  double error;
  double turnError;
};

void Positive(double value, std::string_view name) {
  if (!std::isfinite(value) || value <= 0) {
    throw std::invalid_argument{
        std::format("{} must be finite and positive", name)};
  }
}

double PeakLateralAcceleration(const Velocity& current, double a, double alpha,
                               double dt) {
  double lateral =
      detail::Max(std::abs(current.forward * current.omega),
                  std::abs((current.forward + a * dt) *
                           (current.omega + alpha * dt)));
  const double quadratic = a * alpha;
  if (quadratic != 0) {
    const double t =
        -(a * current.omega + alpha * current.forward) / (2 * quadratic);
    if (t > 0 && t < dt) {
      lateral = detail::Max(
          lateral,
          std::abs((current.forward + a * t) * (current.omega + alpha * t)));
    }
  }
  return lateral;
}

bool Inside(const Velocity& current, double a, double alpha, double dt,
            double maximum) {
  const double lateral = PeakLateralAcceleration(current, a, alpha, dt);
  const double bound = maximum + kFeasibilityEpsilon;
  const double squaredBound = bound * bound;
  // Comparing squared magnitudes avoids a square root at every feasibility
  // check. Retain hypot's overflow handling for unusually large inputs.
  return std::isfinite(squaredBound) ? a * a + lateral * lateral <= squaredBound
                                     : std::hypot(a, lateral) <= bound;
}

Candidate Score(double forward, double omega, double requestedOmega,
                double targetX, double targetY, double cosine, double sine) {
  const double dx = forward * cosine - targetX;
  const double dy = forward * sine - targetY;
  return Candidate{forward, omega, dx * dx + dy * dy,
                   std::abs(omega - requestedOmega)};
}

Candidate Score(const Velocity& current, const Velocity& next,
                double requestedOmega, double targetX, double targetY,
                double dt) {
  const double angle = (current.omega + next.omega) * dt / 2;
  return Score(next.forward, next.omega, requestedOmega, targetX, targetY,
               std::cos(angle), std::sin(angle));
}

/**
 * The joint score ordering, including its exact-tie rule.
 *
 * Only an exact vector-score tie consults the heading preference. Loosening
 * that to a tolerance would quietly turn the limiter back into a turn-priority
 * controller whenever motion is near zero, which is the behaviour this design
 * is avoiding.
 */
Candidate Better(const Candidate& left, const std::optional<Candidate>& right) {
  if (!right) {
    return left;
  }
  return (right->error < left.error ||
          (right->error == left.error && right->turnError < left.turnError))
             ? *right
             : left;
}

std::optional<Candidate> Candidates(const Velocity& current, double omega,
                                    double requestedOmega, double targetX,
                                    double targetY, const Limits& limits,
                                    double dt, DriveDirection direction) {
  const double alpha = (omega - current.omega) / dt;
  const double minSpeed = direction == DriveDirection::kForward
                              ? detail::Min(0.0, current.forward)
                              : -limits.speed;
  const double maxSpeed = direction == DriveDirection::kBackward
                              ? detail::Max(0.0, current.forward)
                              : limits.speed;
  // At t=0 the remaining budget bounds `a` regardless of angular acceleration.
  const double initialBudget = std::sqrt(detail::Max(
      0.0, limits.acceleration * limits.acceleration -
               std::pow(current.forward * current.omega, 2)));
  double low = detail::Max(-initialBudget, (minSpeed - current.forward) / dt);
  double high = detail::Min(initialBudget, (maxSpeed - current.forward) / dt);

  // At t=dt the budget is a quadratic in forward acceleration a.
  const double qa = 1 + omega * omega * dt * dt;
  const double discriminant =
      limits.acceleration * limits.acceleration * qa -
      current.forward * current.forward * omega * omega;
  if (discriminant < 0) {
    return std::nullopt;
  }
  const double centre = -current.forward * omega * omega * dt / qa;
  const double radius = std::sqrt(discriminant) / qa;
  low = detail::Max(low, centre - radius);
  high = detail::Min(high, centre + radius);
  if (low > high) {
    return std::nullopt;
  }

  const double angle = (current.omega + omega) * dt / 2;
  const double cosine = std::cos(angle);
  const double sine = std::sin(angle);
  const double projectedSpeed = targetX * cosine + targetY * sine;
  double acceleration =
      detail::Clamp((projectedSpeed - current.forward) / dt, low, high);

  if (!Inside(current, acceleration, alpha, dt, limits.acceleration)) {
    // Endpoint bounds can miss an interior peak. The full-step peak is convex
    // in a. Find a feasible anchor, then the boundary toward the projection.
    // Zero acceleration need not be feasible for this omega.
    double anchor = (low + high) / 2;
    if (Inside(current, low, alpha, dt, limits.acceleration)) {
      anchor = low;
    } else if (Inside(current, high, alpha, dt, limits.acceleration)) {
      anchor = high;
    } else if (!Inside(current, anchor, alpha, dt, limits.acceleration)) {
      double left = low;
      double right = high;
      for (int i = 0; i < kIntervalIterations; ++i) {
        const double x = left + (right - left) / 3;
        const double y = right - (right - left) / 3;
        if (TankRateLimiter::PeakAcceleration(current, x, alpha, dt) <
            TankRateLimiter::PeakAcceleration(current, y, alpha, dt)) {
          right = y;
        } else {
          left = x;
        }
      }
      anchor = (left + right) / 2;
      if (!Inside(current, anchor, alpha, dt, limits.acceleration)) {
        return std::nullopt;
      }
    }
    double feasible = anchor;
    double infeasible = acceleration;
    const double precision = detail::Min(
        kSpeedPrecision / dt, kStepPrecisionFraction * limits.acceleration);
    for (int i = 0; i < kIntervalIterations &&
                    std::abs(feasible - infeasible) > precision;
         ++i) {
      const double midpoint = (feasible + infeasible) / 2;
      if (Inside(current, midpoint, alpha, dt, limits.acceleration)) {
        feasible = midpoint;
      } else {
        infeasible = midpoint;
      }
    }
    acceleration = feasible;
  }

  const double forward = current.forward + acceleration * dt;
  if (!Inside(current, (forward - current.forward) / dt, alpha, dt,
              limits.acceleration)) {
    return std::nullopt;
  }
  return Score(forward, omega, requestedOmega, targetX, targetY, cosine, sine);
}

}  // namespace

double TankRateLimiter::PeakAcceleration(const Velocity& current, double a,
                                         double alpha, double dt) {
  return std::hypot(a, PeakLateralAcceleration(current, a, alpha, dt));
}

wpi::math::ChassisVelocities TankRateLimiter::Limit(
    const wpi::math::ChassisVelocities& desiredSpeeds,
    const wpi::math::ChassisVelocities& lastSpeeds, double dt,
    double maxTranslationalAccelerationMetersPerSec2,
    double maxAngularAccelerationRadiansPerSec2,
    double maxTranslationalVelocityMetersPerSec,
    double maxAngularVelocityRadiansPerSec, DriveDirection direction) {
  Positive(dt, "dt");
  Positive(maxTranslationalAccelerationMetersPerSec2,
           "maxTranslationalAccelerationMetersPerSec2");
  Positive(maxAngularAccelerationRadiansPerSec2,
           "maxAngularAccelerationRadiansPerSec2");
  Positive(maxTranslationalVelocityMetersPerSec,
           "maxTranslationalVelocityMetersPerSec");
  Positive(maxAngularVelocityRadiansPerSec, "maxAngularVelocityRadiansPerSec");

  const double desiredVx = desiredSpeeds.vx.value();
  const double desiredOmega = desiredSpeeds.omega.value();
  const double lastVx = lastSpeeds.vx.value();
  const double lastOmega = lastSpeeds.omega.value();
  if (!std::isfinite(desiredVx) || !std::isfinite(desiredOmega) ||
      !std::isfinite(lastVx) || !std::isfinite(lastOmega)) {
    throw std::invalid_argument{"Tank velocities require finite vx and omega"};
  }

  const Result result =
      Limit(Velocity{lastVx, lastOmega}, Velocity{desiredVx, desiredOmega},
            Limits{maxTranslationalAccelerationMetersPerSec2,
                   maxAngularAccelerationRadiansPerSec2,
                   maxTranslationalVelocityMetersPerSec,
                   maxAngularVelocityRadiansPerSec},
            dt, direction);
  return wpi::math::ChassisVelocities{
      wpi::units::meters_per_second_t{result.velocity.forward},
      wpi::units::meters_per_second_t{0.0},
      wpi::units::radians_per_second_t{result.velocity.omega}};
}

TankRateLimiter::Result TankRateLimiter::Limit(const Velocity& current,
                                               const Velocity& requested,
                                               const Limits& limits, double dt,
                                               DriveDirection direction) {
  if (!(dt > 0) || !std::isfinite(dt)) {
    return Result{current, false};
  }

  // Lowered limits cannot instantly remove motion. Allow the current excess
  // while preventing any larger speed or cornering excess.
  const Limits reachable{
      detail::Max(limits.acceleration,
                  std::abs(current.forward * current.omega)),
      limits.angularAcceleration,
      detail::Max(limits.speed, std::abs(current.forward)),
      detail::Max(limits.omega, std::abs(current.omega))};
  const bool recovering =
      reachable.acceleration > limits.acceleration + kFeasibilityEpsilon ||
      reachable.speed > limits.speed + kFeasibilityEpsilon ||
      reachable.omega > limits.omega + kFeasibilityEpsilon;

  const double requestedForward = detail::Clamp(
      requested.forward,
      direction == DriveDirection::kForward ? 0.0 : -limits.speed,
      direction == DriveDirection::kForward ? limits.speed : 0.0);
  const double requestedOmega =
      detail::Clamp(requested.omega, -limits.omega, limits.omega);

  // Only the independent forward acceleration bound prepares the request.
  // Coupled acceleration is enforced on candidates, never by rescaling it.
  const double targetForward =
      current.forward + detail::Clamp(requestedForward - current.forward,
                                      -limits.acceleration * dt,
                                      limits.acceleration * dt);
  const double targetAngle = (current.omega + requestedOmega) * dt / 2;
  const double targetX = targetForward * std::cos(targetAngle);
  const double targetY = targetForward * std::sin(targetAngle);

  const double low = detail::Max(-reachable.omega,
                                 current.omega - limits.angularAcceleration * dt);
  const double high = detail::Min(reachable.omega,
                                  current.omega + limits.angularAcceleration * dt);

  // A stationary pivot has no translational vector error to optimize.
  if (current.forward == 0 && targetForward == 0) {
    return Result{Velocity{0, detail::Clamp(requestedOmega, low, high)},
                  recovering};
  }
  if (requestedOmega >= low && requestedOmega <= high &&
      Inside(current, (targetForward - current.forward) / dt,
             (requestedOmega - current.omega) / dt, dt, reachable.acceleration)) {
    return Result{Velocity{targetForward, requestedOmega}, recovering};
  }

  // Holding the initial state is feasible under the recovery envelope.
  Candidate best =
      Score(current, current, requestedOmega, targetX, targetY, dt);
  std::array<std::optional<Candidate>, kAngularIntervals + 4> samples{};
  std::optional<Candidate> first;
  const double spacing = (high - low) / kAngularIntervals;
  for (int i = 0; i <= kAngularIntervals + 3; ++i) {
    double omega;
    if (i <= kAngularIntervals) {
      omega = low + spacing * i;
    } else if (i == kAngularIntervals + 1) {
      omega = detail::Clamp(requestedOmega, low, high);
    } else if (i == kAngularIntervals + 2) {
      omega = current.omega;
    } else if (low <= 0 && high >= 0) {
      omega = 0;
    } else {
      continue;
    }
    std::optional<Candidate> candidate = Candidates(
        current, omega, requestedOmega, targetX, targetY, reachable, dt,
        direction);
    if (candidate) {
      samples[static_cast<std::size_t>(i)] = candidate;
      first = first ? Better(*first, candidate) : *candidate;
      best = Better(best, candidate);
    }
  }

  // Refine two neighbourhoods, without assuming a globally unimodal angular
  // objective. At most 20 seeds plus 12 refinements are evaluated. Two linear
  // scans select the same neighbourhoods without sorting or a growable list,
  // preserving the joint score ordering including exact ties.
  if (!first) {
    first = best;
  }
  std::optional<Candidate> second;
  for (const std::optional<Candidate>& sample : samples) {
    if (sample && std::abs(sample->omega - first->omega) > spacing) {
      second = second ? Better(*second, sample) : *sample;
    }
  }
  for (int neighborhood = 0; neighborhood < 2; ++neighborhood) {
    const std::optional<Candidate>& seed = neighborhood == 0 ? first : second;
    if (!seed) {
      continue;
    }
    Candidate local = *seed;
    double step = spacing;
    for (int refinement = 0; refinement < kRefinements; ++refinement) {
      step /= 2;
      const double centre = local.omega;
      local = Better(local,
                     Candidates(current, detail::Max(low, centre - step),
                                requestedOmega, targetX, targetY, reachable, dt,
                                direction));
      local = Better(local,
                     Candidates(current, detail::Min(high, centre + step),
                                requestedOmega, targetX, targetY, reachable, dt,
                                direction));
    }
    best = Better(best, local);
  }
  return Result{Velocity{best.forward, best.omega}, recovering};
}

}  // namespace bline::following
