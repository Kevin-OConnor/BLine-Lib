// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <span>
#include <vector>

#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>

/**
 * Utilities for flipping positions and rotations to the other side of the
 * field, maintaining a blue alliance origin.
 *
 * This is the C++ line of `frc.robot.lib.BLine.FlippingUtil`, which is itself a
 * copy of PathPlanner's `FlippingUtil`:
 * https://github.com/mjansen4857/pathplanner/blob/main/pathplannerlib/src/main/java/com/pathplanner/lib/util/FlippingUtil.java
 *
 * A namespace rather than a class of statics: the Java form exists because Java
 * has no free functions, and the call sites read identically either way.
 */
namespace bline::field::FlippingUtil {

/** The type of symmetry for the current field. */
enum class FieldSymmetry {
  /**
   * Field is rotationally symmetric, i.e. the red alliance side is the blue
   * alliance side rotated by 180 degrees.
   */
  kRotational,
  /** Field is mirrored vertically over the center of the field. */
  kMirrored
};

/**
 * The symmetry type for the current field. Defaults to
 * FieldSymmetry::kRotational.
 *
 * The Java line exposes this as a public mutable static field. C++ cannot do
 * that and stay thread-safe, so it becomes an accessor pair over a function-local
 * `std::atomic`. Atomics rather than the mutex CPP_PORT_PLAN.md D3 prescribes
 * for the `Path` and `FollowPath` globals: these three are independent scalars
 * that are read on every flip, and Java reads each of them separately too, so a
 * lock spanning all three would impose an atomicity the Java line never had.
 */
FieldSymmetry GetSymmetryType();

/** Sets the symmetry type for the current field. @see GetSymmetryType */
void SetSymmetryType(FieldSymmetry symmetryType);

/** The X size or length of the current field in meters. Defaults to 16.54. */
double GetFieldSizeX();

/** Sets the X size or length of the current field in meters. */
void SetFieldSizeX(double fieldSizeX);

/** The Y size or width of the current field in meters. Defaults to 8.07. */
double GetFieldSizeY();

/** Sets the Y size or width of the current field in meters. */
void SetFieldSizeY(double fieldSizeY);

/**
 * Flip a field position to the other side of the field, maintaining a blue
 * alliance origin.
 *
 * @param pos The position to flip.
 * @return The flipped position.
 */
wpi::math::Translation2d FlipFieldPosition(const wpi::math::Translation2d& pos);

/**
 * Flip a field rotation to the other side of the field, maintaining a blue
 * alliance origin.
 *
 * @param rotation The rotation to flip.
 * @return The flipped rotation.
 */
wpi::math::Rotation2d FlipFieldRotation(const wpi::math::Rotation2d& rotation);

/**
 * Flip a field pose to the other side of the field, maintaining a blue alliance
 * origin.
 *
 * @param pose The pose to flip.
 * @return The flipped pose.
 */
wpi::math::Pose2d FlipFieldPose(const wpi::math::Pose2d& pose);

/**
 * Mirror a field position across the field width centerline, maintaining a blue
 * alliance origin.
 *
 * This performs `y -> fieldSizeY - y` while leaving `x` unchanged.
 *
 * @param pos The position to mirror.
 * @return The mirrored position.
 */
wpi::math::Translation2d MirrorFieldPosition(
    const wpi::math::Translation2d& pos);

/**
 * Mirror a field rotation across the field width centerline, maintaining a blue
 * alliance origin.
 *
 * This performs `theta -> -theta`.
 *
 * @param rotation The rotation to mirror.
 * @return The mirrored rotation.
 */
wpi::math::Rotation2d MirrorFieldRotation(
    const wpi::math::Rotation2d& rotation);

/**
 * Mirror a field pose across the field width centerline, maintaining a blue
 * alliance origin.
 *
 * @param pose The pose to mirror.
 * @return The mirrored pose.
 */
wpi::math::Pose2d MirrorFieldPose(const wpi::math::Pose2d& pose);

/**
 * Flip field relative chassis speeds for the other side of the field,
 * maintaining a blue alliance origin.
 *
 * @param fieldSpeeds Field relative chassis speeds.
 * @return Flipped speeds.
 */
wpi::math::ChassisVelocities FlipFieldSpeeds(
    const wpi::math::ChassisVelocities& fieldSpeeds);

/**
 * Flip an array of drive feedforwards for the other side of the field. Only
 * does anything if mirrored symmetry is used.
 *
 * Divergence from the Java line, deliberate and safe: Java takes and returns
 * `double[]`, and under mirrored symmetry with a length other than 2 or 4 it
 * returns the caller's own array. `FlipFeedforwardYs` then negates that array in
 * place, mutating the caller's input. Nothing in either line calls these
 * functions, so no trace can depend on it; taking a read-only span and returning
 * a fresh vector keeps a brand-new API free of an aliasing bug instead of
 * reproducing it. Every 2- and 4-element case, which is every real drivetrain,
 * is unaffected.
 *
 * @param feedforwards Array of drive feedforwards.
 * @return The flipped feedforwards.
 */
std::vector<double> FlipFeedforwards(std::span<const double> feedforwards);

/**
 * Flip an array of drive feedforward X components for the other side of the
 * field. Only does anything if mirrored symmetry is used.
 *
 * @param feedforwardXs Array of drive feedforward X components.
 * @return The flipped feedforward X components.
 */
std::vector<double> FlipFeedforwardXs(std::span<const double> feedforwardXs);

/**
 * Flip an array of drive feedforward Y components for the other side of the
 * field. Only does anything if mirrored symmetry is used.
 *
 * @param feedforwardYs Array of drive feedforward Y components.
 * @return The flipped feedforward Y components.
 */
std::vector<double> FlipFeedforwardYs(std::span<const double> feedforwardYs);

}  // namespace bline::field::FlippingUtil
