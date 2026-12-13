// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>

#include "bline/path/DriveDirection.hpp"
#include "bline/path/HandoffMode.hpp"
#include "bline/path/Path.hpp"

/**
 * The immutable execution snapshot shared by the path model and the follower.
 *
 * The C++ line of `bline.path.PreparedPath`. This is an internal library bridge
 * rather than an application configuration API: robot code uses Path and the
 * command builders. It is public only because it has to cross a namespace
 * boundary, exactly as the Java record is public only to cross a package one.
 *
 * Preparing a path is what turns authored intent into numbers the follower can
 * use without consulting anything else: every optional handoff radius and mode
 * is resolved against the path and then the project defaults, every constraint
 * is range-checked, waypoints are expanded into their translation and rotation
 * halves, and the result is frozen. A follower that has prepared a path is
 * therefore immune to a later SetProjectDefaults, which is the point.
 */
namespace bline::path {

class PreparedPath {
 public:
  /** The authored first position, and its heading when one was authored. */
  struct AuthoredStart {
    wpi::math::Translation2d translation;
    std::optional<wpi::math::Rotation2d> rotation;

    /** The pose, falling back to the measured heading when none was authored. */
    wpi::math::Pose2d Pose(const wpi::math::Rotation2d& measuredHeading) const {
      return wpi::math::Pose2d{translation,
                               rotation.value_or(measuredHeading)};
    }

    bool operator==(const AuthoredStart&) const = default;
  };

  /** The numerical defaults the snapshot resolved against. */
  struct Defaults {
    double maxVelocityMetersPerSec{};
    double maxAccelerationMetersPerSec2{};
    double maxVelocityDegPerSec{};
    double maxAccelerationDegPerSec2{};

    bool operator==(const Defaults&) const = default;
  };

  /** Resolved translational limits for one element. */
  struct TranslationLimits {
    double maxVelocityMetersPerSec{};
    double maxAccelerationMetersPerSec2{};
    double minVelocityMetersPerSec{};

    bool operator==(const TranslationLimits&) const = default;
  };

  /** Resolved rotational limits for one element. */
  struct RotationLimits {
    double maxVelocityDegPerSec{};
    double maxAccelerationDegPerSec2{};
    double minVelocityDegPerSec{};

    RotationLimits() = default;
    RotationLimits(double speed, double acceleration)
        : maxVelocityDegPerSec{speed},
          maxAccelerationDegPerSec2{acceleration},
          minVelocityDegPerSec{0.0} {}
    RotationLimits(double speed, double acceleration, double minimum)
        : maxVelocityDegPerSec{speed},
          maxAccelerationDegPerSec2{acceleration},
          minVelocityDegPerSec{minimum} {}

    bool operator==(const RotationLimits&) const = default;
  };

  /**
   * The limits attached to one prepared element.
   *
   * Java models this as a sealed interface over the two limit records, with an
   * event's slot left null. The `std::monostate` alternative is that null: an
   * EventTrigger carries no motion constraint.
   */
  using MotionConstraint =
      std::variant<std::monostate, TranslationLimits, RotationLimits>;

  /** One prepared element paired with the limits resolved for it. */
  using Element = std::pair<PathElement, MotionConstraint>;

  /**
   * Prepares `source` for execution.
   *
   * `flipped` and `mirrored` select the alliance state; an empty optional
   * leaves the path's current state alone. The source path is copied first, so
   * preparing never mutates the caller's path -- which is what lets one Path be
   * built once and followed repeatedly.
   *
   * @throws std::invalid_argument if the elements or any resolved constraint
   *     cannot be followed. The message names the offending element.
   */
  static PreparedPath Create(const Path& source,
                             std::optional<bool> flipped = std::nullopt,
                             std::optional<bool> mirrored = std::nullopt);

  /**
   * Why `source` cannot be prepared, or `std::nullopt` if it can.
   *
   * This is Path::IsValid's implementation. It prepares without emitting
   * diagnostics, so asking whether a path is valid does not raise the alerts
   * that following it would.
   */
  static std::optional<std::string> ValidationError(const Path& source);

  /** The authored start, when the path has one. */
  const std::optional<AuthoredStart>& GetAuthoredStart() const {
    return m_authoredStart;
  }
  /** Which end of a tank robot leads. */
  DriveDirection GetDirection() const { return m_direction; }
  /** Every element with its resolved limits, waypoints already expanded. */
  const std::vector<Element>& GetElements() const { return m_elements; }
  /** The numerical defaults this snapshot resolved against. */
  const Defaults& GetDefaults() const { return m_defaults; }
  /** The handoff mode elements without their own fall back to. */
  HandoffMode GetHandoffMode() const { return m_handoffMode; }
  /** End translation tolerance in meters. */
  double GetTranslationTolerance() const { return m_translationTolerance; }
  /** End rotation tolerance in degrees. */
  double GetRotationToleranceDegrees() const {
    return m_rotationToleranceDegrees;
  }
  /**
   * Whether the path ends while still moving.
   *
   * True when the final translation target carries a minimum velocity, which
   * is how a routine asks to hand off to the next command without stopping.
   */
  bool IsRollingEnd() const { return m_rollingEnd; }
  /** The authored final heading, when the last element is a waypoint. */
  const std::optional<double>& GetTankFinalHeading() const {
    return m_tankFinalHeading;
  }

 private:
  PreparedPath() = default;

  static PreparedPath Create(const Path& source, std::optional<bool> flipped,
                             std::optional<bool> mirrored,
                             bool reportWarnings);

  std::optional<AuthoredStart> m_authoredStart;
  DriveDirection m_direction{DriveDirection::kForward};
  std::vector<Element> m_elements;
  Defaults m_defaults;
  HandoffMode m_handoffMode{HandoffMode::kRadius};
  double m_translationTolerance{};
  double m_rotationToleranceDegrees{};
  bool m_rollingEnd{false};
  std::optional<double> m_tankFinalHeading;
};

}  // namespace bline::path
