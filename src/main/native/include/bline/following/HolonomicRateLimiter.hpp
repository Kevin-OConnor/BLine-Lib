// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <wpi/math/kinematics/ChassisVelocities.hpp>

/**
 * Limits the rate of change of chassis speeds for smooth motion control.
 *
 * This is the C++ line of `frc.robot.lib.BLine.ChassisRateLimiter`. It provides
 * acceleration limiting for both translational and rotational velocities in
 * field-relative coordinates, keeping the robot's movement within physical
 * constraints and preventing sudden velocity changes that could cause wheel slip
 * or mechanical stress.
 *
 * The limiter operates in two phases:
 *   1. Velocity limiting: clamps the desired speeds to maximum allowed
 *      velocities.
 *   2. Acceleration limiting: limits the rate of change from the previous
 *      velocity state.
 *
 * Example usage:
 * ```
 * wpi::math::ChassisVelocities limited = bline::following::HolonomicRateLimiter::Limit(
 *     desiredSpeeds,
 *     lastSpeeds,
 *     0.02,                    // 20ms loop time
 *     4.0,                     // max translational acceleration (m/s^2)
 *     8.0,                     // max angular acceleration (rad/s^2)
 *     5.0,                     // max translational velocity (m/s)
 *     std::numbers::pi * 2);   // max angular velocity (rad/s)
 * ```
 *
 * @see wpi::math::ChassisVelocities
 */
namespace bline::following::HolonomicRateLimiter {

/**
 * Limits the chassis speeds to respect both velocity and acceleration
 * constraints.
 *
 * This function first applies velocity limits to clamp the desired speeds, then
 * applies acceleration limits based on the time delta and previous speeds. The
 * acceleration limiting preserves the direction of the desired velocity change
 * while constraining its magnitude.
 *
 * If `dt <= 0`, only velocity limiting is applied and acceleration limiting is
 * skipped.
 *
 * Divergence from the Java line, verified to be unobservable: Java takes
 * `desiredSpeeds` by reference and writes the clamped omega back into the
 * caller's object. This overload takes it by const reference. The two agree on
 * the return value on every path -- after the omega clamp the function only
 * reads `desiredSpeeds`, and both the `dt <= 0` early return and the normal
 * return carry the clamped value out -- so the only thing Java's version does
 * extra is mutate an input its sole caller immediately overwrites with the
 * result.
 *
 * Every limit below is a raw `double`, matching the Java line exactly. Per
 * CPP_PORT_PLAN.md D2, unit types are unwrapped at the boundary and every
 * internal computation runs in `double`.
 *
 * @param desiredSpeeds The target chassis speeds to achieve.
 * @param lastSpeeds The chassis speeds from the previous control loop
 *     iteration.
 * @param dt The time delta since the last call, in seconds. Used for
 *     acceleration calculations. If zero or negative, only velocity limiting is
 *     applied.
 * @param maxTranslationalAccelerationMetersPerSec2 The maximum allowed
 *     translational acceleration in meters per second squared. Must be
 *     non-negative.
 * @param maxAngularAccelerationRadiansPerSec2 The maximum allowed angular
 *     acceleration in radians per second squared. Must be non-negative.
 * @param maxTranslationalVelocityMetersPerSec The maximum allowed translational
 *     velocity in meters per second. Set to 0 or negative to disable velocity
 *     limiting.
 * @param maxAngularVelocityRadiansPerSec The maximum allowed angular velocity in
 *     radians per second. Set to 0 or negative to disable velocity limiting.
 * @return Velocities constrained to the specified limits. The returned speeds
 *     will not exceed the maximum velocities and the change from `lastSpeeds`
 *     will not exceed the maximum accelerations.
 * @throws std::invalid_argument if a maximum acceleration is negative, -0.0 or
 *     NaN. Those are exactly the values that would invert the bounds of the
 *     `std::clamp` below, where the behavior is undefined, and exactly the
 *     values on which Java's `Math.clamp` raises `IllegalArgumentException`.
 *     Reachable only when `dt > 0`. Constraint values in this library are
 *     validated when a Path is built, so this is a programming error rather than
 *     a runtime condition; see CPP_PORT_PLAN.md D7.
 */
wpi::math::ChassisVelocities Limit(
    const wpi::math::ChassisVelocities& desiredSpeeds,
    const wpi::math::ChassisVelocities& lastSpeeds, double dt,
    double maxTranslationalAccelerationMetersPerSec2,
    double maxAngularAccelerationRadiansPerSec2,
    double maxTranslationalVelocityMetersPerSec,
    double maxAngularVelocityRadiansPerSec);

}  // namespace bline::following::HolonomicRateLimiter
