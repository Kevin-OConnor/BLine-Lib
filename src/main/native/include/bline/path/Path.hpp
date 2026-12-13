// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <cstddef>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>

#include "bline/path/DriveDirection.hpp"
#include "bline/path/HandoffMode.hpp"

/**
 * The C++ line of `frc.robot.lib.BLine.Path`.
 *
 * A path is a sequence of PathElement values describing where the robot should
 * go (translation targets), what holonomic rotation it should hold
 * (rotation targets), and what should happen along the way (event triggers).
 *
 * Two mappings are worth knowing before reading anything else.
 *
 * **Elements are a variant, not a hierarchy** (CPP_PORT_PLAN.md D1). Java models
 * them as a sealed interface over four records and pattern-matches with
 * `instanceof X x` on nearly every line of the tracking loop. The C++ line uses
 * `std::variant` and `std::get_if<X>(&element)`, which is the same shape, keeps
 * the control flow readable, and avoids a virtual dispatch the algorithm never
 * wanted. It also makes every element a value: Java's per-element `copy()`
 * methods have no counterpart here because copy construction already does it.
 *
 * **The Java nested-class names flatten.** `Path.Waypoint` becomes
 * `bline::Waypoint`, and so on for every element and constraint type. Nesting
 * them inside the C++ `Path` class would buy nothing and would make every
 * `std::get_if` in the tracking loop longer. The one Java field that changes
 * spelling is `t_ratio`, which becomes `tRatio` to match the surrounding style.
 *
 * JSON loading lives in `bline/JsonUtils.hpp`; the two constructors below that
 * take file names are thin wrappers over it. `FollowPath`, which consumes
 * everything here, arrives in phase 5 (see CPP_PORT_PLAN.md).
 */
namespace bline::path {

// Defined in bline/path/ProjectDefaults.hpp, which includes this header for
// DefaultGlobalConstraints. Callers of the ProjectDefaults accessors below
// include that header; everyone else does not pay for it.
struct ProjectDefaults;

// ---------------------------------------------------------------------------
// Constraints attached to resolved elements
// ---------------------------------------------------------------------------

/**
 * Constraints for a Waypoint, covering both its translation and its rotation.
 *
 * An aggregate, so the two-fewer-arguments form Java spells as a second record
 * constructor is just brace initialization stopping early:
 * `WaypointConstraint{4.0, 6.0, 540.0, 720.0}` leaves both minimums at zero.
 */
struct WaypointConstraint {
  /** Maximum translational velocity in meters per second. */
  double maxVelocityMetersPerSec{};
  /** Maximum translational acceleration in meters per second squared. */
  double maxAccelerationMetersPerSec2{};
  /** Maximum rotational velocity in degrees per second. */
  double maxVelocityDegPerSec{};
  /** Maximum rotational acceleration in degrees per second squared. */
  double maxAccelerationDegPerSec2{};
  /** Minimum translational velocity baseline in meters per second. */
  double minVelocityMetersPerSec{0.0};
  /** Minimum rotational velocity baseline in degrees per second. */
  double minVelocityDegPerSec{0.0};

  /** Memberwise equality. */
  bool operator==(const WaypointConstraint&) const = default;
};

/** Constraints for a TranslationTarget. @see WaypointConstraint */
struct TranslationTargetConstraint {
  /** Maximum translational velocity in meters per second. */
  double maxVelocityMetersPerSec{};
  /** Maximum translational acceleration in meters per second squared. */
  double maxAccelerationMetersPerSec2{};
  /** Minimum translational velocity baseline in meters per second. */
  double minVelocityMetersPerSec{0.0};

  /** Memberwise equality. */
  bool operator==(const TranslationTargetConstraint&) const = default;
};

/** Constraints for a RotationTarget. @see WaypointConstraint */
struct RotationTargetConstraint {
  /** Maximum rotational velocity in degrees per second. */
  double maxVelocityDegPerSec{};
  /** Maximum rotational acceleration in degrees per second squared. */
  double maxAccelerationDegPerSec2{};
  /** Minimum rotational velocity baseline in degrees per second. */
  double minVelocityDegPerSec{0.0};

  /** Memberwise equality. */
  bool operator==(const RotationTargetConstraint&) const = default;
};

/** The constraint that applies to one resolved path element. */
using PathElementConstraint =
    std::variant<WaypointConstraint, TranslationTargetConstraint,
                 RotationTargetConstraint>;

// ---------------------------------------------------------------------------
// Path elements
// ---------------------------------------------------------------------------

/**
 * A position the robot should drive through.
 *
 * Translation targets form the backbone of a path. The optional handoff radius
 * decides when the follower switches to the next target; when it is empty the
 * project default is used. The optional handoff mode decides *how* that switch
 * is tested, and falls back first to the path's mode and then to the project
 * default, so one document can mix radius and progress handoffs.
 */
struct TranslationTarget {
  /** The target position in field coordinates. */
  wpi::math::Translation2d translation;
  /** Radius at which to switch to the next target. Empty means the default. */
  std::optional<double> intermediateHandoffRadiusMeters;
  /** How the switch is tested. Empty means the path's or project's mode. */
  std::optional<HandoffMode> handoffMode;

  TranslationTarget() = default;

  /** Creates a target at a field position, optionally overriding the radius. */
  explicit TranslationTarget(
      const wpi::math::Translation2d& translation,
      std::optional<double> intermediateHandoffRadiusMeters = std::nullopt,
      std::optional<HandoffMode> handoffMode = std::nullopt)
      : translation{translation},
        intermediateHandoffRadiusMeters{intermediateHandoffRadiusMeters},
        handoffMode{handoffMode} {}

  /** Creates a target at (x, y) meters using the default handoff radius. */
  TranslationTarget(double x, double y);

  /** Creates a target at (x, y) meters with an explicit handoff radius. */
  TranslationTarget(double x, double y, double handoffRadius);

  /** A copy of this target that hands off in `mode`. */
  TranslationTarget WithHandoffMode(HandoffMode mode) const;

  /** A copy of this target that defers its handoff mode to the path. */
  TranslationTarget WithoutHandoffMode() const;

  /** A copy of this target with an explicit handoff distance. */
  TranslationTarget WithHandoffRadius(double distanceMeters) const;

  /** Memberwise equality. */
  bool operator==(const TranslationTarget&) const = default;
};

/**
 * A holonomic rotation the robot should achieve.
 *
 * `tRatio` says where along the segment the rotation should be reached: 0 at the
 * start, 1 at the end. When `profiledRotation` is true the rotation is
 * interpolated from the previous one across the segment; when false the robot
 * targets it immediately.
 *
 * `tRatio` is Java's `t_ratio`.
 */
struct RotationTarget {
  /** The target holonomic rotation. */
  wpi::math::Rotation2d rotation;
  /** Position along the segment, 0 to 1, where the rotation is achieved. */
  double tRatio{};
  /** Whether to interpolate the rotation across the segment. */
  bool profiledRotation{true};

  RotationTarget() = default;

  /** Creates a rotation target at `tRatio` along its segment. */
  RotationTarget(const wpi::math::Rotation2d& rotation, double tRatio,
                 bool profiledRotation = true)
      : rotation{rotation},
        tRatio{tRatio},
        profiledRotation{profiledRotation} {}

  /** Memberwise equality. */
  bool operator==(const RotationTarget&) const = default;
};

/**
 * A combined translation and rotation target, and the most common element type.
 *
 * The contained rotation target's `tRatio` is set automatically from the
 * waypoint's position in the path when constraints are resolved; see
 * Path::GetPathElementsWithConstraintsNoWaypoints.
 */
struct Waypoint {
  /** The position target. */
  TranslationTarget translationTarget;
  /** The holonomic rotation target. */
  RotationTarget rotationTarget;

  Waypoint() = default;

  /** From an already-built translation target and rotation target. */
  Waypoint(TranslationTarget translationTarget, RotationTarget rotationTarget)
      : translationTarget{std::move(translationTarget)},
        rotationTarget{std::move(rotationTarget)} {}

  /** From a position, an explicit handoff radius, and a rotation. */
  Waypoint(const wpi::math::Translation2d& translation, double handoffRadius,
           const wpi::math::Rotation2d& rotation, bool profiledRotation = true);

  /** From a position and a rotation, using the default handoff radius. */
  Waypoint(const wpi::math::Translation2d& translation,
           const wpi::math::Rotation2d& rotation, bool profiledRotation = true);

  /** From a pose, using the default handoff radius. */
  explicit Waypoint(const wpi::math::Pose2d& pose);

  /** From a pose with an explicit handoff radius. */
  Waypoint(const wpi::math::Pose2d& pose, double handoffRadius,
           bool profiledRotation = true);

  /** From a pose, choosing whether the rotation is profiled. */
  Waypoint(const wpi::math::Pose2d& pose, bool profiledRotation);

  /** From x and y in meters and a rotation. */
  Waypoint(double x, double y, const wpi::math::Rotation2d& rotation);

  /** Memberwise equality. */
  bool operator==(const Waypoint&) const = default;
};

/**
 * Fires a user-registered action at a point along a segment.
 *
 * The action itself lives in a registry keyed by `libKey`; this element only
 * says when to look it up. The registry arrives with `FollowPath` in phase 5.
 */
struct EventTrigger {
  /** Position along the segment, 0 to 1, where the event fires. */
  double tRatio{};
  /** Key used to look up the registered action. */
  std::string libKey;

  EventTrigger() = default;

  /** Fires the action registered under `libKey` at `tRatio` along its segment. */
  EventTrigger(double tRatio, std::string libKey)
      : tRatio{tRatio}, libKey{std::move(libKey)} {}

  /** Memberwise equality. */
  bool operator==(const EventTrigger&) const = default;
};

/**
 * One element of a path.
 *
 * Test which kind you have with `std::get_if`:
 * ```
 * if (const auto* target = std::get_if<TranslationTarget>(&element)) {
 *   Use(target->translation);
 * }
 * ```
 * The alternative order matches CPP_PORT_PLAN.md D1. A default-constructed
 * PathElement holds an empty TranslationTarget.
 */
using PathElement =
    std::variant<TranslationTarget, RotationTarget, Waypoint, EventTrigger>;

/**
 * The name of the element's alternative: "TranslationTarget", "RotationTarget",
 * "Waypoint" or "EventTrigger".
 *
 * These match Java's `getClass().getSimpleName()` so that the two lines produce
 * the same diagnostic text.
 */
std::string_view PathElementTypeName(const PathElement& element);

/** A path element paired with the constraint resolved for it. */
using ConstrainedPathElement =
    std::pair<PathElement, std::optional<PathElementConstraint>>;

// ---------------------------------------------------------------------------
// Constraints
// ---------------------------------------------------------------------------

/**
 * A constraint value applying to path elements whose ordinal falls within
 * [startOrdinal, endOrdinal], both inclusive.
 *
 * Ordinals are counted separately for translation and rotation elements, so a
 * range over "the first two translation targets" is unaffected by however many
 * rotation targets sit between them.
 */
struct RangedConstraint {
  /** The constraint value, a velocity or an acceleration. */
  double value{};
  /** First element ordinal this constraint applies to. */
  int startOrdinal{};
  /** Last element ordinal this constraint applies to, inclusive. */
  int endOrdinal{};

  /** Memberwise equality. */
  bool operator==(const RangedConstraint&) const = default;
};

/**
 * Fallback limits used wherever a path does not state its own.
 *
 * An aggregate whose member order matches the Java constructor's parameter
 * order, so `DefaultGlobalConstraints{5.0, 6.0, 700.0, 1400.0, 0.05, 2.0, 0.2}`
 * reads the same in both languages. Java's seven getters become member access;
 * its `copy()` becomes copy construction.
 */
struct DefaultGlobalConstraints {
  /** Default maximum translational velocity in meters per second. */
  double maxVelocityMetersPerSec{};
  /** Default maximum translational acceleration in meters per second squared. */
  double maxAccelerationMetersPerSec2{};
  /** Default maximum rotational velocity in degrees per second. */
  double maxVelocityDegPerSec{};
  /** Default maximum rotational acceleration in degrees per second squared. */
  double maxAccelerationDegPerSec2{};
  /** Tolerance for reaching the final position, in meters. */
  double endTranslationToleranceMeters{};
  /** Tolerance for reaching the final holonomic rotation, in degrees. */
  double endRotationToleranceDeg{};
  /** Default radius for switching between targets, in meters. */
  double intermediateHandoffRadiusMeters{};

  /** Memberwise equality. */
  bool operator==(const DefaultGlobalConstraints&) const = default;
};

/**
 * Per-path limits that override the global defaults.
 *
 * Every setter has two forms, matching Java: one taking a single value, which
 * covers the whole path, and one taking explicit ranges.
 *
 * ```
 * PathConstraints constraints = PathConstraints{}
 *     .SetMaxVelocityMetersPerSec(3.0)
 *     .SetMaxAccelerationMetersPerSec2({{2.0, 0, 1}, {4.0, 2, 5}})
 *     .SetEndTranslationToleranceMeters(0.05);
 * ```
 *
 * The getters return `const&` where Java returns a defensive copy. The guarantee
 * is the same -- a caller cannot reach in and mutate the constraints -- without
 * the allocation Java pays on every call, and `Path` hands out whole copies of
 * this object anyway.
 */
class PathConstraints {
 public:
  PathConstraints() = default;

  /** Sets one maximum translational velocity for the whole path. */
  PathConstraints& SetMaxVelocityMetersPerSec(double value);
  /** Sets ranged maximum translational velocities. */
  PathConstraints& SetMaxVelocityMetersPerSec(
      std::vector<RangedConstraint> constraints);

  /** Sets one maximum translational acceleration for the whole path. */
  PathConstraints& SetMaxAccelerationMetersPerSec2(double value);
  /** Sets ranged maximum translational accelerations. */
  PathConstraints& SetMaxAccelerationMetersPerSec2(
      std::vector<RangedConstraint> constraints);

  /** Sets one maximum rotational velocity for the whole path. */
  PathConstraints& SetMaxVelocityDegPerSec(double value);
  /** Sets ranged maximum rotational velocities. */
  PathConstraints& SetMaxVelocityDegPerSec(
      std::vector<RangedConstraint> constraints);

  /** Sets one maximum rotational acceleration for the whole path. */
  PathConstraints& SetMaxAccelerationDegPerSec2(double value);
  /** Sets ranged maximum rotational accelerations. */
  PathConstraints& SetMaxAccelerationDegPerSec2(
      std::vector<RangedConstraint> constraints);

  /**
   * Sets one minimum translational velocity baseline for the whole path.
   *
   * Advanced. A minimum output baseline can help overcome static friction, but
   * a value that is too high causes overshoot or oscillation near targets.
   */
  PathConstraints& SetMinVelocityMetersPerSec(double value);
  /** Sets ranged minimum translational velocity baselines. */
  PathConstraints& SetMinVelocityMetersPerSec(
      std::vector<RangedConstraint> constraints);

  /**
   * Sets one minimum rotational velocity baseline for the whole path.
   *
   * Advanced; see SetMinVelocityMetersPerSec.
   */
  PathConstraints& SetMinVelocityDegPerSec(double value);
  /** Sets ranged minimum rotational velocity baselines. */
  PathConstraints& SetMinVelocityDegPerSec(
      std::vector<RangedConstraint> constraints);

  /** Sets the translation tolerance for path completion, in meters. */
  PathConstraints& SetEndTranslationToleranceMeters(double value);
  /** Sets the rotation tolerance for path completion, in degrees. */
  PathConstraints& SetEndRotationToleranceDeg(double value);

  /** Ranged maximum translational velocities, if set. */
  const std::optional<std::vector<RangedConstraint>>&
  GetMaxVelocityMetersPerSec() const {
    return m_maxVelocityMetersPerSec;
  }
  /** Ranged maximum translational accelerations, if set. */
  const std::optional<std::vector<RangedConstraint>>&
  GetMaxAccelerationMetersPerSec2() const {
    return m_maxAccelerationMetersPerSec2;
  }
  /** Ranged maximum rotational velocities, if set. */
  const std::optional<std::vector<RangedConstraint>>& GetMaxVelocityDegPerSec()
      const {
    return m_maxVelocityDegPerSec;
  }
  /** Ranged maximum rotational accelerations, if set. */
  const std::optional<std::vector<RangedConstraint>>&
  GetMaxAccelerationDegPerSec2() const {
    return m_maxAccelerationDegPerSec2;
  }
  /** Ranged minimum translational velocity baselines, if set. */
  const std::optional<std::vector<RangedConstraint>>&
  GetMinVelocityMetersPerSec() const {
    return m_minVelocityMetersPerSec;
  }
  /** Ranged minimum rotational velocity baselines, if set. */
  const std::optional<std::vector<RangedConstraint>>& GetMinVelocityDegPerSec()
      const {
    return m_minVelocityDegPerSec;
  }
  /** End translation tolerance override, if set. */
  const std::optional<double>& GetEndTranslationToleranceMeters() const {
    return m_endTranslationToleranceMeters;
  }
  /** End rotation tolerance override, if set. */
  const std::optional<double>& GetEndRotationToleranceDeg() const {
    return m_endRotationToleranceDeg;
  }

  /** Memberwise equality. */
  bool operator==(const PathConstraints&) const = default;

 private:
  std::optional<std::vector<RangedConstraint>> m_maxVelocityMetersPerSec;
  std::optional<std::vector<RangedConstraint>> m_maxAccelerationMetersPerSec2;
  std::optional<std::vector<RangedConstraint>> m_maxVelocityDegPerSec;
  std::optional<std::vector<RangedConstraint>> m_maxAccelerationDegPerSec2;
  std::optional<std::vector<RangedConstraint>> m_minVelocityMetersPerSec;
  std::optional<std::vector<RangedConstraint>> m_minVelocityDegPerSec;
  std::optional<double> m_endTranslationToleranceMeters;
  std::optional<double> m_endRotationToleranceDeg;
};

// ---------------------------------------------------------------------------
// Path
// ---------------------------------------------------------------------------

/**
 * A path the robot can follow.
 *
 * **The global-default constraints are process-global, and constructing a Path
 * writes to them.** That is not a C++ design choice; it is what the Java line
 * does, and preserving it is what keeps the two lines interchangeable. Any
 * constructor handed a DefaultGlobalConstraints stores it as *the* process-wide
 * default, so building one path can change the limits another path resolves
 * against. Copy() goes through a constructor too, so copying a path does it as
 * well. Treat the defaults as configuration set once at startup, and note that
 * every read and write of them is mutex-guarded here (CPP_PORT_PLAN.md D3)
 * because C++ gives no equivalent of Java's accidental safety.
 *
 * A Path that fails validation is not an error: IsValid() returns false, a
 * warning is emitted through bline::SetWarningHandler, and the accessors return
 * empty results rather than throwing. Only GetStartPose throws.
 */
class Path {
 public:
  /**
   * Creates a path.
   *
   * @param pathElements The elements defining the path.
   * @param constraints Path-specific constraints; `std::nullopt` means none.
   * @param defaultGlobalConstraints The global defaults to install and resolve
   *     against. `std::nullopt` loads them from
   *     `<JsonUtils::ProjectRoot()>/config.json`.
   * @throws std::runtime_error if `defaultGlobalConstraints` is empty and
   *     `config.json` cannot be read or parsed.
   */
  Path(std::vector<PathElement> pathElements,
       std::optional<PathConstraints> constraints,
       std::optional<DefaultGlobalConstraints> defaultGlobalConstraints);

  /** Creates a path using the current global defaults. */
  explicit Path(std::vector<PathElement> pathElements);

  /** Creates a path with its own constraints, using the current global defaults. */
  Path(std::vector<PathElement> pathElements, PathConstraints constraints);

  /** Creates a path with its own constraints, using the current global defaults. */
  Path(PathConstraints constraints, std::vector<PathElement> pathElements);

  /**
   * Loads a path from `<autosDir>/paths/<pathFileName>.json`.
   *
   * Note the extension is appended for you, matching the Java line: pass
   * `"myPath"`, not `"myPath.json"`. `JsonUtils::LoadPath` is the overload that
   * takes the full file name.
   *
   * @throws std::runtime_error if the path or its `config.json` cannot be read
   *     or parsed.
   */
  Path(const std::filesystem::path& autosDir, std::string_view pathFileName);

  /**
   * Loads a path from `<JsonUtils::ProjectRoot()>/paths/<pathFileName>.json`.
   *
   * @throws std::runtime_error if the path or its `config.json` cannot be read
   *     or parsed.
   */
  explicit Path(std::string_view pathFileName);

  /**
   * Whether the current elements and resolved motion constraints can be
   * prepared for following.
   *
   * Recomputed on demand rather than latched at construction, which is a change
   * from the previous line and matches upstream: following runs the same
   * validation on a fresh snapshot at every execution, so a path edited after
   * construction reports what the follower will actually find. Construction and
   * editing never require a valid path.
   */
  bool IsValid() const;

  /**
   * Why the current elements cannot be prepared, or `std::nullopt` if they can.
   *
   * This is the element-shape half of validation only; the constraint half runs
   * when a PreparedPath is created. Exposed because a path that silently
   * returns no translations is hard to debug otherwise.
   */
  std::optional<std::string> ElementValidationError() const;

  /**
   * Whether the first element supplies a start position.
   *
   * A single destination supplies no authored start, and neither do leading
   * rotation or event elements. Pose reset is skipped when this is false.
   */
  bool HasAuthoredStart() const;

  /**
   * The authored start pose, if the path has one.
   *
   * The rotation is present only when the first element is a waypoint.
   */
  std::optional<wpi::math::Pose2d> GetAuthoredStartPose() const;

  /** The authored start pose, using `fallbackRotation` when none is authored. */
  std::optional<wpi::math::Pose2d> GetAuthoredStartPose(
      const wpi::math::Rotation2d& fallbackRotation) const;

  // -------------------------------------------------------------------------
  // Handoff mode and tank direction
  // -------------------------------------------------------------------------

  /** Sets this path's handoff mode, overriding the project default. */
  Path& SetHandoffMode(HandoffMode mode);

  /** Clears this path's handoff mode, deferring to the project default. */
  Path& ClearHandoffMode();

  /** This path's handoff mode, if it overrides the project default. */
  const std::optional<HandoffMode>& GetHandoffMode() const {
    return m_handoffMode;
  }

  /** Sets which end of a tank robot leads. Ignored by holonomic drivetrains. */
  Path& SetTankDriveDirection(DriveDirection direction);

  /** Which end of a tank robot leads along this path. */
  DriveDirection GetTankDriveDirection() const { return m_tankDriveDirection; }

  /** The process-wide fallback handoff mode. */
  static HandoffMode GetDefaultHandoffMode();

  /** Replaces the process-wide fallback handoff mode. */
  static void SetDefaultHandoffMode(HandoffMode mode);

  /**
   * The current process-wide default global constraints.
   *
   * @throws std::runtime_error if none have been set yet.
   */
  DefaultGlobalConstraints GetDefaultGlobalConstraints() const;

  /**
   * Replaces the process-wide default global constraints, affecting every path
   * constructed or resolved afterwards.
   */
  static void SetDefaultGlobalConstraints(
      const DefaultGlobalConstraints& defaultGlobalConstraints);

  /**
   * The process-wide default global constraints, or `std::nullopt` if unset.
   *
   * Has no Java counterpart: Java reads its private static field directly and
   * lets a null through to a NullPointerException. This lets a caller ask
   * without risking the throw.
   */
  static std::optional<DefaultGlobalConstraints>
  GetDefaultGlobalConstraintsOrEmpty();

  /**
   * Replaces the process-wide project defaults: the numerical constraints and
   * the fallback handoff mode together.
   *
   * Affects every path prepared afterwards. A follower that is already running
   * keeps the snapshot it prepared, so installing defaults mid-routine cannot
   * change a path that is being followed.
   */
  static void SetProjectDefaults(const ProjectDefaults& defaults);

  /**
   * The current process-wide project defaults.
   *
   * @throws std::runtime_error if no global constraints have been set yet.
   */
  static ProjectDefaults CurrentProjectDefaults();

  /**
   * Reads the project defaults from `<autosDir>/config.json` without installing
   * them. Pass the result to SetProjectDefaults to make it take effect.
   *
   * @throws std::runtime_error if the file cannot be read or parsed.
   */
  static ProjectDefaults LoadProjectDefaults(
      const std::filesystem::path& autosDir);

  /** A copy of this path's own constraints. */
  PathConstraints GetPathConstraints() const { return m_pathConstraints; }

  /** Replaces this path's own constraints. */
  void SetPathConstraints(PathConstraints pathConstraints);

  /** End translation tolerance, path-specific if set, else the global default. */
  double GetEndTranslationToleranceMeters() const;

  /** End rotation tolerance, path-specific if set, else the global default. */
  double GetEndRotationToleranceDeg() const;

  /** Appends an element. Does not re-run validation, matching the Java line. */
  Path& AddPathElement(PathElement pathElement);

  /**
   * The element at `index`.
   *
   * @throws std::out_of_range if `index` is out of range.
   */
  const PathElement& GetElement(std::size_t index) const;

  /**
   * Replaces the element at `index`.
   *
   * @throws std::out_of_range if `index` is out of range.
   */
  void SetElement(std::size_t index, PathElement element);

  /**
   * Removes and returns the element at `index`.
   *
   * @throws std::out_of_range if `index` is out of range.
   */
  PathElement RemoveElement(std::size_t index);

  /**
   * Reorders the elements: the new sequence is `elements[newOrder[0]]`,
   * `elements[newOrder[1]]`, and so on.
   *
   * @throws std::invalid_argument if `newOrder` has the wrong length.
   * @throws std::out_of_range if it contains an index that does not exist.
   */
  Path& ReorderElements(const std::vector<std::size_t>& newOrder);

  /**
   * All path elements.
   *
   * Returned by `const&` where Java returns a defensive copy; the guarantee that
   * a caller cannot mutate the path through it is the same.
   */
  const std::vector<PathElement>& GetPathElements() const {
    return m_pathElements;
  }

  /** Replaces all elements. Does not re-run validation, matching the Java line. */
  void SetPathElements(std::vector<PathElement> pathElements);

  /**
   * The ordered translations making up this path's polyline, with waypoints
   * expanded. Rotation targets and event triggers contribute no vertices.
   *
   * Coordinates reflect the current flip and mirror state. Empty if the path is
   * invalid.
   */
  std::vector<wpi::math::Translation2d> GetTranslations() const;

  /**
   * Every element paired with the constraint resolved for it.
   *
   * An EventTrigger pairs with `std::nullopt`; it has no constraint. Empty if
   * the path is invalid.
   */
  std::vector<ConstrainedPathElement> GetPathElementsWithConstraints() const;

  /**
   * The same list resolved against explicit defaults.
   *
   * Internal: PreparedPath uses this so one snapshot resolves everything
   * against the defaults it captured, rather than re-reading the process-wide
   * ones partway through. `reportWarnings` is false when a caller only wants to
   * know whether preparation would succeed.
   */
  std::vector<ConstrainedPathElement> GetPathElementsWithConstraints(
      const DefaultGlobalConstraints& globals, bool reportWarnings) const;

  /**
   * The same list with waypoints split into their translation and rotation
   * halves, which is the form the follower consumes.
   *
   * The first waypoint emits its translation target and then its rotation target
   * at `tRatio` 0; every later waypoint emits its rotation target at `tRatio` 1
   * and then its translation target. Empty if the path is invalid.
   */
  std::vector<ConstrainedPathElement>
  GetPathElementsWithConstraintsNoWaypoints() const;

  /** The expanded list resolved against explicit defaults. Internal. */
  std::vector<ConstrainedPathElement> GetPathElementsWithConstraintsNoWaypoints(
      const DefaultGlobalConstraints& globals, bool reportWarnings) const;

  /**
   * Selects the desired alliance flip state. Repeating the same value has no
   * effect.
   *
   * The transform is a half-turn around the field center; authored element
   * order is preserved.
   */
  Path& SetFlipped(bool flipped);

  /**
   * Selects the desired reflection state across the field width. Repeating the
   * same value has no effect.
   *
   * Mirroring is latched state now, where the previous line's Mirror() toggled.
   * That is upstream's change and it is the safer contract: a follower that
   * asks for the mirrored path every execution gets the mirrored path, rather
   * than alternating.
   */
  Path& SetMirrored(bool mirrored);

  /** Whether alliance flipping is currently applied. */
  bool IsFlipped() const { return m_flipped; }

  /** Whether field-width reflection is currently applied. */
  bool IsMirrored() const { return m_mirrored; }

  /** @deprecated Use SetFlipped(true) to state the desired result explicitly. */
  [[deprecated("Use SetFlipped(true)")]] void Flip() { SetFlipped(true); }

  /** @deprecated Use SetFlipped(false). */
  [[deprecated("Use SetFlipped(false)")]] void UndoFlip() { SetFlipped(false); }

  /** @deprecated This toggles reflection. Use SetMirrored for a desired state. */
  [[deprecated("Use SetMirrored(bool)")]] void Mirror() {
    SetMirrored(!m_mirrored);
  }

  /**
   * The starting pose, using a rotation of zero when the path has no rotation
   * target.
   *
   * @throws std::runtime_error if the path is invalid, empty, or has no
   *     translation target.
   */
  wpi::math::Pose2d GetStartPose() const;

  /**
   * The starting pose.
   *
   * The translation comes from the first translation target; the rotation from
   * the first rotation target, or `fallbackRotation` if there is none.
   *
   * @throws std::runtime_error if the path is invalid, empty, or has no
   *     translation target.
   */
  wpi::math::Pose2d GetStartPose(
      const wpi::math::Rotation2d& fallbackRotation) const;

  /**
   * The direction the swerve modules should face when starting this path.
   *
   * Pre-orienting the modules this way before an autonomous routine avoids the
   * micro-deviation caused by modules having to rotate before they can drive.
   *
   * @throws std::runtime_error if GetStartPose would throw, which it is called
   *     to obtain the robot pose.
   */
  wpi::math::Rotation2d GetInitialModuleDirection() const;

  /**
   * The initial module direction, using `fallbackRotation` for the start pose.
   *
   * @see GetInitialModuleDirection()
   */
  wpi::math::Rotation2d GetInitialModuleDirection(
      const wpi::math::Rotation2d& fallbackRotation) const;

  /**
   * The initial module direction relative to the robot's current rotation,
   * pointing at the first translation target outside the robot's handoff radius.
   *
   * `poseSupplier` is invoked exactly once, before the validity check, matching
   * the Java line.
   */
  wpi::math::Rotation2d GetInitialModuleDirection(
      const std::function<wpi::math::Pose2d()>& poseSupplier) const;

  /**
   * A deep copy, preserving the flipped and valid flags.
   *
   * Goes through a constructor, so it installs the current global defaults as
   * the process-wide defaults; see the class documentation.
   */
  Path Copy() const;

 private:

  /** The max and min a single ordinal resolves to, after conflict handling. */
  struct ResolvedConstraintValue {
    double maxValue;
    double minValue;
  };

  static std::optional<double> FindRangedConstraintValue(
      const std::optional<std::vector<RangedConstraint>>& constraints,
      int ordinal);

  static ResolvedConstraintValue ResolveConstraintValue(
      std::string_view label, int ordinal,
      const std::optional<std::vector<RangedConstraint>>& maxConstraints,
      const std::optional<std::vector<RangedConstraint>>& minConstraints,
      double globalMaxValue, bool reportWarnings);

  static double ResolveMaxConstraintValue(
      const std::optional<std::vector<RangedConstraint>>& maxConstraints,
      int ordinal, double globalMaxValue);

  std::vector<PathElement> m_pathElements;
  PathConstraints m_pathConstraints;
  std::optional<HandoffMode> m_handoffMode;
  DriveDirection m_tankDriveDirection{DriveDirection::kForward};
  bool m_flipped{false};
  bool m_mirrored{false};
};

}  // namespace bline::path
