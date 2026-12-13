// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <wpi/math/kinematics/ChassisVelocities.hpp>

#include "bline/path/DriveDirection.hpp"

/**
 * Jointly limits signed forward speed and turn rate without a wheel model.
 *
 * The C++ line of `bline.following.TankRateLimiter`.
 *
 * Compare next field-velocity vectors in the frame of the current heading. Each
 * candidate respects sqrt(a^2 + (v*omega)^2) throughout its linear speed and
 * turn-rate ramps. At fixed next omega, feasible forward accelerations form a
 * convex interval; projection onto that heading gives the best speed in it. A
 * bounded angular search approximates the closest vector, without turn priority
 * and without reducing the speed request to accommodate a requested turn.
 *
 * This one-step objective is deliberately local: at a saturated corner it may
 * hold motion instead of temporarily steering away from the request to make
 * room for braking. Guidance, not a hidden limiter policy, owns the request.
 */
namespace bline::following {

class TankRateLimiter {
 public:
  /** A tank state: signed forward speed and body turn rate. */
  struct Velocity {
    double forward{};
    double omega{};

    bool operator==(const Velocity&) const = default;
  };

  /** The envelope a step must stay inside. */
  struct Limits {
    double acceleration{};
    double angularAcceleration{};
    double speed{};
    double omega{};
  };

  /**
   * A limited step.
   *
   * `recovering` says the previous state already exceeded the envelope, so the
   * limiter permitted its existing excess rather than clipping instantly.
   */
  struct Result {
    Velocity velocity;
    bool recovering{};
  };

  /**
   * Limits a tank drivetrain's requested robot-relative forward speed and turn
   * rate together.
   *
   * The caller supplies the previous state and timestep; this utility stores no
   * controller state and can be used without a path or either command
   * framework.
   *
   * ```
   * wpi::math::ChassisVelocities limited = bline::following::TankRateLimiter::Limit(
   *     requestedRobotRelative, previousRobotRelative,
   *     0.02,   // seconds
   *     3.0,    // translational acceleration, m/s^2 (forward + cornering)
   *     6.0,    // angular acceleration, rad/s^2
   *     4.0,    // forward/backward speed magnitude, m/s
   *     5.0,    // turn-rate magnitude, rad/s
   *     bline::path::DriveDirection::kForward);
   * ```
   *
   * `vx` is signed forward speed and `omega` is body turn rate. Input `vy` is
   * ignored and the output `vy` is zero. Forward/backward selects the allowed
   * request sign, not a different element order or heading. If the robot is
   * already moving the other way, changing direction first brakes the existing
   * motion within the acceleration limits.
   *
   * Translational acceleration covers both forward acceleration and cornering
   * acceleration `v * omega`. No track width or wheel limits are used; wheel
   * and motor feasibility remain the drivetrain's responsibility. When the
   * previous state exceeds newly lowered limits, the limiter permits that
   * excess without increasing it rather than clipping velocity instantly. The
   * objective is local, so it does not guarantee that every request converges.
   *
   * @throws std::invalid_argument if `dt` or any limit is not finite and
   *     positive, or if either velocity's `vx` or `omega` is non-finite.
   */
  static wpi::math::ChassisVelocities Limit(
      const wpi::math::ChassisVelocities& desiredSpeeds,
      const wpi::math::ChassisVelocities& lastSpeeds, double dt,
      double maxTranslationalAccelerationMetersPerSec2,
      double maxAngularAccelerationRadiansPerSec2,
      double maxTranslationalVelocityMetersPerSec,
      double maxAngularVelocityRadiansPerSec, path::DriveDirection direction);

  /**
   * The state-level overload the follower uses.
   *
   * Public only because the tank controller lives in another translation unit;
   * it is `package-private` in the Java line. A non-positive or non-finite `dt`
   * returns `current` unchanged rather than throwing, because this runs inside
   * the control loop.
   */
  static Result Limit(const Velocity& current, const Velocity& requested,
                      const Limits& limits, double dt,
                      path::DriveDirection direction);

  /**
   * The exact maximum acceleration magnitude over one step's linear speed and
   * turn-rate ramps, including the interior extremum.
   *
   * Exposed for the parity suite: the interior extremum is the part a
   * reimplementation is most likely to miss, and it is invisible from the
   * outside.
   */
  static double PeakAcceleration(const Velocity& current, double a,
                                 double alpha, double dt);

 private:
  TankRateLimiter() = delete;
};

}  // namespace bline::following
