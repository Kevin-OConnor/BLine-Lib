// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/path/Path.hpp"

#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <numbers>
#include <mutex>
#include <stdexcept>
#include <type_traits>

#include <wpi/util/mutex.hpp>

#include "bline/Alerts.hpp"
#include "bline/field/FlippingUtil.hpp"
#include "bline/path/JsonPathCodec.hpp"
#include "bline/path/PreparedPath.hpp"
#include "bline/path/ProjectDefaults.hpp"

namespace bline::path {

namespace {

/**
 * The process-wide default global constraints.
 *
 * CPP_PORT_PLAN.md D3. Java holds these in a plain `private static` field and
 * gets away with it because every robot program touches a Path from one thread.
 * C++ gives no such accidental safety, so every read and write goes through this
 * mutex. The hazard the lock does *not* remove, because it is behavioral rather
 * than a race, is that constructing any Path overwrites these for every other
 * Path in the process; that is Java's design and is preserved deliberately.
 */
struct GlobalConstraintsState {
  wpi::util::mutex mutex;
  std::optional<DefaultGlobalConstraints> value;
  // Upstream pairs the numerical defaults with a fallback handoff mode in one
  // DefaultState record. Keeping them under the same lock keeps a reader from
  // seeing new constraints beside the previous mode.
  HandoffMode handoffMode{HandoffMode::kRadius};
};

GlobalConstraintsState& Globals() {
  static GlobalConstraintsState state;
  return state;
}

void StoreGlobals(const DefaultGlobalConstraints& constraints) {
  std::scoped_lock lock{Globals().mutex};
  Globals().value = constraints;
}

std::optional<DefaultGlobalConstraints> LoadGlobals() {
  std::scoped_lock lock{Globals().mutex};
  return Globals().value;
}

HandoffMode LoadDefaultHandoffMode() {
  std::scoped_lock lock{Globals().mutex};
  return Globals().handoffMode;
}

void StoreDefaultHandoffMode(HandoffMode mode) {
  std::scoped_lock lock{Globals().mutex};
  Globals().handoffMode = mode;
}

DefaultGlobalConstraints RequireGlobals() {
  std::optional<DefaultGlobalConstraints> constraints = LoadGlobals();
  if (!constraints) {
    throw std::runtime_error{
        "No default global constraints have been set. Call "
        "Path::SetDefaultGlobalConstraints, or pass them to the Path "
        "constructor."};
  }
  return *constraints;
}

/** Builds the single whole-path range Java's scalar setters produce. */
std::vector<RangedConstraint> WholePath(double value) {
  return {RangedConstraint{value, 0, std::numeric_limits<int>::max()}};
}

}  // namespace

// ---------------------------------------------------------------------------
// Elements
// ---------------------------------------------------------------------------

TranslationTarget::TranslationTarget(double x, double y)
    : translation{wpi::units::meter_t{x}, wpi::units::meter_t{y}} {}

TranslationTarget::TranslationTarget(double x, double y, double handoffRadius)
    : translation{wpi::units::meter_t{x}, wpi::units::meter_t{y}},
      intermediateHandoffRadiusMeters{handoffRadius} {}

TranslationTarget TranslationTarget::WithHandoffMode(HandoffMode mode) const {
  return TranslationTarget{translation, intermediateHandoffRadiusMeters, mode};
}

TranslationTarget TranslationTarget::WithoutHandoffMode() const {
  return TranslationTarget{translation, intermediateHandoffRadiusMeters,
                           std::nullopt};
}

TranslationTarget TranslationTarget::WithHandoffRadius(
    double distanceMeters) const {
  return TranslationTarget{translation, distanceMeters, handoffMode};
}

Waypoint::Waypoint(const wpi::math::Translation2d& translation,
                   double handoffRadius,
                   const wpi::math::Rotation2d& rotation, bool profiledRotation)
    : translationTarget{translation, handoffRadius},
      rotationTarget{rotation, 1.0, profiledRotation} {}

Waypoint::Waypoint(const wpi::math::Translation2d& translation,
                   const wpi::math::Rotation2d& rotation, bool profiledRotation)
    : translationTarget{translation},
      rotationTarget{rotation, 1.0, profiledRotation} {}

Waypoint::Waypoint(const wpi::math::Pose2d& pose)
    : Waypoint{pose.Translation(), pose.Rotation()} {}

Waypoint::Waypoint(const wpi::math::Pose2d& pose, double handoffRadius,
                   bool profiledRotation)
    : Waypoint{pose.Translation(), handoffRadius, pose.Rotation(),
               profiledRotation} {}

Waypoint::Waypoint(const wpi::math::Pose2d& pose, bool profiledRotation)
    : Waypoint{pose.Translation(), pose.Rotation(), profiledRotation} {}

Waypoint::Waypoint(double x, double y, const wpi::math::Rotation2d& rotation)
    : Waypoint{wpi::math::Translation2d{wpi::units::meter_t{x},
                                        wpi::units::meter_t{y}},
               rotation} {}

std::string_view PathElementTypeName(const PathElement& element) {
  // Spelled to match Java's getClass().getSimpleName(), so the two lines emit
  // the same validation message.
  return std::visit(
      []<typename T>(const T&) -> std::string_view {
        if constexpr (std::is_same_v<T, TranslationTarget>) {
          return "TranslationTarget";
        } else if constexpr (std::is_same_v<T, RotationTarget>) {
          return "RotationTarget";
        } else if constexpr (std::is_same_v<T, Waypoint>) {
          return "Waypoint";
        } else {
          return "EventTrigger";
        }
      },
      element);
}

// ---------------------------------------------------------------------------
// PathConstraints
// ---------------------------------------------------------------------------

PathConstraints& PathConstraints::SetMaxVelocityMetersPerSec(double value) {
  m_maxVelocityMetersPerSec = WholePath(value);
  return *this;
}

PathConstraints& PathConstraints::SetMaxVelocityMetersPerSec(
    std::vector<RangedConstraint> constraints) {
  m_maxVelocityMetersPerSec = std::move(constraints);
  return *this;
}

PathConstraints& PathConstraints::SetMaxAccelerationMetersPerSec2(
    double value) {
  m_maxAccelerationMetersPerSec2 = WholePath(value);
  return *this;
}

PathConstraints& PathConstraints::SetMaxAccelerationMetersPerSec2(
    std::vector<RangedConstraint> constraints) {
  m_maxAccelerationMetersPerSec2 = std::move(constraints);
  return *this;
}

PathConstraints& PathConstraints::SetMaxVelocityDegPerSec(double value) {
  m_maxVelocityDegPerSec = WholePath(value);
  return *this;
}

PathConstraints& PathConstraints::SetMaxVelocityDegPerSec(
    std::vector<RangedConstraint> constraints) {
  m_maxVelocityDegPerSec = std::move(constraints);
  return *this;
}

PathConstraints& PathConstraints::SetMaxAccelerationDegPerSec2(double value) {
  m_maxAccelerationDegPerSec2 = WholePath(value);
  return *this;
}

PathConstraints& PathConstraints::SetMaxAccelerationDegPerSec2(
    std::vector<RangedConstraint> constraints) {
  m_maxAccelerationDegPerSec2 = std::move(constraints);
  return *this;
}

PathConstraints& PathConstraints::SetMinVelocityMetersPerSec(double value) {
  m_minVelocityMetersPerSec = WholePath(value);
  return *this;
}

PathConstraints& PathConstraints::SetMinVelocityMetersPerSec(
    std::vector<RangedConstraint> constraints) {
  m_minVelocityMetersPerSec = std::move(constraints);
  return *this;
}

PathConstraints& PathConstraints::SetMinVelocityDegPerSec(double value) {
  m_minVelocityDegPerSec = WholePath(value);
  return *this;
}

PathConstraints& PathConstraints::SetMinVelocityDegPerSec(
    std::vector<RangedConstraint> constraints) {
  m_minVelocityDegPerSec = std::move(constraints);
  return *this;
}

PathConstraints& PathConstraints::SetEndTranslationToleranceMeters(
    double value) {
  m_endTranslationToleranceMeters = value;
  return *this;
}

PathConstraints& PathConstraints::SetEndRotationToleranceDeg(double value) {
  m_endRotationToleranceDeg = value;
  return *this;
}

// ---------------------------------------------------------------------------
// Path construction
// ---------------------------------------------------------------------------

Path::Path(std::vector<PathElement> pathElements,
           std::optional<PathConstraints> constraints,
           std::optional<DefaultGlobalConstraints> defaultGlobalConstraints)
    : m_pathElements{std::move(pathElements)},
      m_pathConstraints{constraints ? std::move(*constraints)
                                    : PathConstraints{}} {
  if (!defaultGlobalConstraints) {
    // Java's fallback: read them from the deploy directory's config.json, and
    // let a failure propagate rather than resolving every constraint against
    // silent zeros.
    defaultGlobalConstraints =
        JsonPathCodec::LoadGlobalConstraints(JsonPathCodec::ProjectRoot());
  }

  // Java assigns the parameter to its private static field, so every
  // construction rewrites the process-wide defaults. Preserved deliberately; see
  // the class documentation.
  StoreGlobals(*defaultGlobalConstraints);
}

Path::Path(std::vector<PathElement> pathElements)
    : Path{std::move(pathElements), std::nullopt, LoadGlobals()} {}

Path::Path(std::vector<PathElement> pathElements, PathConstraints constraints)
    : Path{std::move(pathElements), std::move(constraints), LoadGlobals()} {}

Path::Path(PathConstraints constraints, std::vector<PathElement> pathElements)
    : Path{std::move(pathElements), std::move(constraints), LoadGlobals()} {}

Path::Path(const std::filesystem::path& autosDir, std::string_view pathFileName)
    : Path{JsonPathCodec::LoadPath(autosDir, std::string{pathFileName} + ".json")} {
  // Java copies the loaded path's elements and constraints into a fresh object
  // and re-runs validation. Copying the loaded path outright is equivalent --
  // it was just built by the same constructor, so its flipped flag is false and
  // its valid flag is whatever re-validating would produce -- and it avoids
  // emitting the validation diagnostic twice for one load.
}

Path::Path(std::string_view pathFileName)
    : Path{JsonPathCodec::ProjectRoot(), pathFileName} {}

bool Path::IsValid() const {
  // Recomputed rather than latched. Upstream made this match what following
  // actually does: a fresh snapshot is prepared and validated at every
  // execution, so a path edited after construction has to report what the
  // follower will find, not what was true when it was built.
  return !PreparedPath::ValidationError(*this).has_value();
}

std::optional<std::string> Path::ElementValidationError() const {
  if (m_pathElements.empty()) {
    return "Path has no destination";
  }

  const PathElement& last = m_pathElements.back();
  if (!std::holds_alternative<Waypoint>(last) &&
      !std::holds_alternative<TranslationTarget>(last)) {
    return "The last element must be a waypoint or translation target";
  }

  for (std::size_t i = 0; i < m_pathElements.size(); ++i) {
    const PathElement& element = m_pathElements[i];

    const TranslationTarget* translation = nullptr;
    const RotationTarget* rotation = nullptr;
    if (const auto* waypoint = std::get_if<Waypoint>(&element)) {
      translation = &waypoint->translationTarget;
      rotation = &waypoint->rotationTarget;
    } else if (const auto* target = std::get_if<TranslationTarget>(&element)) {
      translation = target;
    } else if (const auto* target = std::get_if<RotationTarget>(&element)) {
      rotation = target;
    }

    if (translation != nullptr) {
      const double x = translation->translation.X().value();
      const double y = translation->translation.Y().value();
      const std::optional<double>& radius =
          translation->intermediateHandoffRadiusMeters;
      if (!std::isfinite(x) || !std::isfinite(y) ||
          (radius && (!std::isfinite(*radius) || *radius < 0))) {
        return std::format(
            "Element {} has an invalid translation or handoff distance", i);
      }
    }

    if (rotation != nullptr) {
      const double radians = rotation->rotation.Radians().value();
      if (!std::isfinite(radians) || !std::isfinite(rotation->tRatio) ||
          rotation->tRatio < 0 || rotation->tRatio > 1) {
        return std::format("Element {} has an invalid rotation or progress", i);
      }
    }

    if (const auto* event = std::get_if<EventTrigger>(&element)) {
      if (!std::isfinite(event->tRatio) || event->tRatio < 0 ||
          event->tRatio > 1) {
        return std::format("Element {} has an invalid event key or progress", i);
      }
    }
  }

  return std::nullopt;
}

bool Path::HasAuthoredStart() const {
  // A single destination supplies no authored start. Neither do leading
  // rotation or event elements.
  return m_pathElements.size() > 1 &&
         (std::holds_alternative<Waypoint>(m_pathElements.front()) ||
          std::holds_alternative<TranslationTarget>(m_pathElements.front()));
}

std::optional<wpi::math::Pose2d> Path::GetAuthoredStartPose() const {
  if (!HasAuthoredStart()) {
    return std::nullopt;
  }
  const PathElement& first = m_pathElements.front();
  if (const auto* waypoint = std::get_if<Waypoint>(&first)) {
    return wpi::math::Pose2d{waypoint->translationTarget.translation,
                             waypoint->rotationTarget.rotation};
  }
  // A bare translation target authors a position but no heading.
  return std::nullopt;
}

std::optional<wpi::math::Pose2d> Path::GetAuthoredStartPose(
    const wpi::math::Rotation2d& fallbackRotation) const {
  if (!HasAuthoredStart()) {
    return std::nullopt;
  }
  const PathElement& first = m_pathElements.front();
  if (const auto* waypoint = std::get_if<Waypoint>(&first)) {
    return wpi::math::Pose2d{waypoint->translationTarget.translation,
                             waypoint->rotationTarget.rotation};
  }
  return wpi::math::Pose2d{
      std::get<TranslationTarget>(first).translation, fallbackRotation};
}

// ---------------------------------------------------------------------------
// Handoff mode and tank direction
// ---------------------------------------------------------------------------

Path& Path::SetHandoffMode(HandoffMode mode) {
  m_handoffMode = mode;
  return *this;
}

Path& Path::ClearHandoffMode() {
  m_handoffMode.reset();
  return *this;
}

Path& Path::SetTankDriveDirection(DriveDirection direction) {
  m_tankDriveDirection = direction;
  return *this;
}

HandoffMode Path::GetDefaultHandoffMode() {
  return LoadDefaultHandoffMode();
}

void Path::SetDefaultHandoffMode(HandoffMode mode) {
  StoreDefaultHandoffMode(mode);
}

// ---------------------------------------------------------------------------
// Project defaults
// ---------------------------------------------------------------------------

void Path::SetProjectDefaults(const ProjectDefaults& defaults) {
  StoreGlobals(defaults.constraints);
  StoreDefaultHandoffMode(defaults.handoffMode);
}

ProjectDefaults Path::CurrentProjectDefaults() {
  return ProjectDefaults{RequireGlobals(), LoadDefaultHandoffMode()};
}

ProjectDefaults Path::LoadProjectDefaults(
    const std::filesystem::path& autosDir) {
  return JsonPathCodec::LoadProjectDefaults(autosDir);
}

// ---------------------------------------------------------------------------
// Global constraints
// ---------------------------------------------------------------------------

DefaultGlobalConstraints Path::GetDefaultGlobalConstraints() const {
  return RequireGlobals();
}

void Path::SetDefaultGlobalConstraints(
    const DefaultGlobalConstraints& defaultGlobalConstraints) {
  StoreGlobals(defaultGlobalConstraints);
}

std::optional<DefaultGlobalConstraints>
Path::GetDefaultGlobalConstraintsOrEmpty() {
  return LoadGlobals();
}

// ---------------------------------------------------------------------------
// Element and constraint accessors
// ---------------------------------------------------------------------------

void Path::SetPathConstraints(PathConstraints pathConstraints) {
  m_pathConstraints = std::move(pathConstraints);
}

double Path::GetEndTranslationToleranceMeters() const {
  const std::optional<double>& own =
      m_pathConstraints.GetEndTranslationToleranceMeters();
  return own ? *own : RequireGlobals().endTranslationToleranceMeters;
}

double Path::GetEndRotationToleranceDeg() const {
  const std::optional<double>& own =
      m_pathConstraints.GetEndRotationToleranceDeg();
  return own ? *own : RequireGlobals().endRotationToleranceDeg;
}

Path& Path::AddPathElement(PathElement pathElement) {
  m_pathElements.push_back(std::move(pathElement));
  return *this;
}

const PathElement& Path::GetElement(std::size_t index) const {
  if (index >= m_pathElements.size()) {
    throw std::out_of_range{"Index out of range"};
  }
  return m_pathElements[index];
}

void Path::SetElement(std::size_t index, PathElement element) {
  if (index >= m_pathElements.size()) {
    throw std::out_of_range{"Index out of range"};
  }
  m_pathElements[index] = std::move(element);
}

PathElement Path::RemoveElement(std::size_t index) {
  if (index >= m_pathElements.size()) {
    throw std::out_of_range{"Index out of range"};
  }
  PathElement removed = std::move(m_pathElements[index]);
  m_pathElements.erase(m_pathElements.begin() +
                       static_cast<std::ptrdiff_t>(index));
  return removed;
}

Path& Path::ReorderElements(const std::vector<std::size_t>& newOrder) {
  if (newOrder.size() != m_pathElements.size()) {
    throw std::invalid_argument{"New order must match elements length"};
  }
  std::vector<PathElement> reordered;
  reordered.reserve(m_pathElements.size());
  for (std::size_t index : newOrder) {
    if (index >= m_pathElements.size()) {
      throw std::out_of_range{"Index out of range"};
    }
    reordered.push_back(m_pathElements[index]);
  }
  m_pathElements = std::move(reordered);
  return *this;
}

void Path::SetPathElements(std::vector<PathElement> pathElements) {
  m_pathElements = std::move(pathElements);
}

std::vector<wpi::math::Translation2d> Path::GetTranslations() const {
  std::vector<wpi::math::Translation2d> translations;
  // Guarded on element shape rather than full validity: resolving
  // constraints must not recurse through PreparedPath, which is what
  // IsValid() now does.
  if (ElementValidationError()) {
    return translations;
  }

  for (const PathElement& element : m_pathElements) {
    if (const auto* target = std::get_if<TranslationTarget>(&element)) {
      translations.push_back(target->translation);
    } else if (const auto* waypoint = std::get_if<Waypoint>(&element)) {
      translations.push_back(waypoint->translationTarget.translation);
    }
  }
  return translations;
}

// ---------------------------------------------------------------------------
// Constraint resolution
// ---------------------------------------------------------------------------

std::optional<double> Path::FindRangedConstraintValue(
    const std::optional<std::vector<RangedConstraint>>& constraints,
    int ordinal) {
  if (!constraints) {
    return std::nullopt;
  }
  // First match wins, matching the Java line: overlapping ranges are resolved by
  // declaration order rather than by specificity.
  for (const RangedConstraint& constraint : *constraints) {
    if (constraint.startOrdinal <= ordinal && constraint.endOrdinal >= ordinal) {
      return constraint.value;
    }
  }
  return std::nullopt;
}

Path::ResolvedConstraintValue Path::ResolveConstraintValue(
    std::string_view label, int ordinal,
    const std::optional<std::vector<RangedConstraint>>& maxConstraints,
    const std::optional<std::vector<RangedConstraint>>& minConstraints,
    double globalMaxValue, bool reportWarnings) {
  double maxValue =
      FindRangedConstraintValue(maxConstraints, ordinal).value_or(
          globalMaxValue);
  double minValue =
      FindRangedConstraintValue(minConstraints, ordinal).value_or(0.0);

  if (minValue > maxValue) {
    // MEDIUM: the path still runs, just against the global limit rather than
    // the one that was asked for. Suppressed when a caller is only asking
    // whether the path *could* be prepared, so Path::IsValid() is silent.
    if (reportWarnings) {
      detail::RaiseAlert(
        "path-constraint-conflict", wpi::util::Alert::Level::MEDIUM,
        "Path constraint conflict for {} at ordinal {}: minimum {} exceeds "
        "maximum {}; using global default {} and disabling the minimum baseline",
        label, ordinal, minValue, maxValue, globalMaxValue);
    }
    return {globalMaxValue, 0.0};
  }

  return {maxValue, minValue};
}

double Path::ResolveMaxConstraintValue(
    const std::optional<std::vector<RangedConstraint>>& maxConstraints,
    int ordinal, double globalMaxValue) {
  return FindRangedConstraintValue(maxConstraints, ordinal)
      .value_or(globalMaxValue);
}

std::vector<ConstrainedPathElement> Path::GetPathElementsWithConstraints()
    const {
  return GetPathElementsWithConstraints(RequireGlobals(), true);
}

std::vector<ConstrainedPathElement> Path::GetPathElementsWithConstraints(
    const DefaultGlobalConstraints& globals, bool reportWarnings) const {
  std::vector<ConstrainedPathElement> elementsWithConstraints;
  // Guarded on element shape rather than full validity: resolving
  // constraints must not recurse through PreparedPath, which is what
  // IsValid() now does.
  if (ElementValidationError()) {
    return elementsWithConstraints;
  }

  int translationOrdinal = 0;
  int rotationOrdinal = 0;
  for (const PathElement& element : m_pathElements) {
    if (std::holds_alternative<Waypoint>(element)) {
      // The resolution order matters: it decides which conflict warning is
      // emitted first when several conflict at once.
      ResolvedConstraintValue translationVelocity = ResolveConstraintValue(
          "translation velocity", translationOrdinal,
          m_pathConstraints.GetMaxVelocityMetersPerSec(),
          m_pathConstraints.GetMinVelocityMetersPerSec(),
          globals.maxVelocityMetersPerSec, reportWarnings);
      double translationAcceleration = ResolveMaxConstraintValue(
          m_pathConstraints.GetMaxAccelerationMetersPerSec2(),
          translationOrdinal, globals.maxAccelerationMetersPerSec2);
      ResolvedConstraintValue rotationVelocity = ResolveConstraintValue(
          "rotation velocity", rotationOrdinal,
          m_pathConstraints.GetMaxVelocityDegPerSec(),
          m_pathConstraints.GetMinVelocityDegPerSec(),
          globals.maxVelocityDegPerSec, reportWarnings);
      double rotationAcceleration = ResolveMaxConstraintValue(
          m_pathConstraints.GetMaxAccelerationDegPerSec2(), rotationOrdinal,
          globals.maxAccelerationDegPerSec2);

      elementsWithConstraints.emplace_back(
          element, PathElementConstraint{WaypointConstraint{
                       translationVelocity.maxValue, translationAcceleration,
                       rotationVelocity.maxValue, rotationAcceleration,
                       translationVelocity.minValue,
                       rotationVelocity.minValue}});
      translationOrdinal++;
      rotationOrdinal++;
    } else if (std::holds_alternative<TranslationTarget>(element)) {
      ResolvedConstraintValue translationVelocity = ResolveConstraintValue(
          "translation velocity", translationOrdinal,
          m_pathConstraints.GetMaxVelocityMetersPerSec(),
          m_pathConstraints.GetMinVelocityMetersPerSec(),
          globals.maxVelocityMetersPerSec, reportWarnings);
      double translationAcceleration = ResolveMaxConstraintValue(
          m_pathConstraints.GetMaxAccelerationMetersPerSec2(),
          translationOrdinal, globals.maxAccelerationMetersPerSec2);

      elementsWithConstraints.emplace_back(
          element, PathElementConstraint{TranslationTargetConstraint{
                       translationVelocity.maxValue, translationAcceleration,
                       translationVelocity.minValue}});
      translationOrdinal++;
    } else if (std::holds_alternative<RotationTarget>(element)) {
      ResolvedConstraintValue rotationVelocity = ResolveConstraintValue(
          "rotation velocity", rotationOrdinal,
          m_pathConstraints.GetMaxVelocityDegPerSec(),
          m_pathConstraints.GetMinVelocityDegPerSec(),
          globals.maxVelocityDegPerSec, reportWarnings);
      double rotationAcceleration = ResolveMaxConstraintValue(
          m_pathConstraints.GetMaxAccelerationDegPerSec2(), rotationOrdinal,
          globals.maxAccelerationDegPerSec2);

      elementsWithConstraints.emplace_back(
          element, PathElementConstraint{RotationTargetConstraint{
                       rotationVelocity.maxValue, rotationAcceleration,
                       rotationVelocity.minValue}});
      rotationOrdinal++;
    } else {
      // EventTrigger: no constraint applies. Java pairs it with a null.
      elementsWithConstraints.emplace_back(element, std::nullopt);
    }
  }

  return elementsWithConstraints;
}

std::vector<ConstrainedPathElement>
Path::GetPathElementsWithConstraintsNoWaypoints() const {
  return GetPathElementsWithConstraintsNoWaypoints(RequireGlobals(), true);
}

std::vector<ConstrainedPathElement>
Path::GetPathElementsWithConstraintsNoWaypoints(
    const DefaultGlobalConstraints& globals, bool reportWarnings) const {
  std::vector<ConstrainedPathElement> out;
  // Guarded on element shape rather than full validity: resolving
  // constraints must not recurse through PreparedPath, which is what
  // IsValid() now does.
  if (ElementValidationError()) {
    return out;
  }

  std::vector<ConstrainedPathElement> elementsWithConstraints =
      GetPathElementsWithConstraints(globals, reportWarnings);
  for (std::size_t i = 0; i < elementsWithConstraints.size(); ++i) {
    const PathElement& element = elementsWithConstraints[i].first;
    const std::optional<PathElementConstraint>& constraint =
        elementsWithConstraints[i].second;

    const auto* waypoint = std::get_if<Waypoint>(&element);
    if (waypoint == nullptr) {
      out.push_back(elementsWithConstraints[i]);
      continue;
    }

    const auto& waypointConstraint = std::get<WaypointConstraint>(*constraint);
    TranslationTargetConstraint translationTargetConstraint{
        waypointConstraint.maxVelocityMetersPerSec,
        waypointConstraint.maxAccelerationMetersPerSec2,
        waypointConstraint.minVelocityMetersPerSec};
    RotationTargetConstraint rotationTargetConstraint{
        waypointConstraint.maxVelocityDegPerSec,
        waypointConstraint.maxAccelerationDegPerSec2,
        waypointConstraint.minVelocityDegPerSec};

    // The first waypoint's rotation is due at the start of its segment; every
    // later one is due at the end. That is also why the emission order flips.
    if (i == 0) {
      out.emplace_back(waypoint->translationTarget,
                       PathElementConstraint{translationTargetConstraint});
      out.emplace_back(
          RotationTarget{waypoint->rotationTarget.rotation, 0.0,
                         waypoint->rotationTarget.profiledRotation},
          PathElementConstraint{rotationTargetConstraint});
    } else {
      out.emplace_back(
          RotationTarget{waypoint->rotationTarget.rotation, 1.0,
                         waypoint->rotationTarget.profiledRotation},
          PathElementConstraint{rotationTargetConstraint});
      out.emplace_back(waypoint->translationTarget,
                       PathElementConstraint{translationTargetConstraint});
    }
  }
  return out;
}

// ---------------------------------------------------------------------------
// Flip, mirror
// ---------------------------------------------------------------------------

namespace {

/** Applies a position and heading transform to every element that carries one. */
void TransformElements(
    std::vector<PathElement>& elements,
    const std::function<wpi::math::Translation2d(const wpi::math::Translation2d&)>&
        position,
    const std::function<wpi::math::Rotation2d(const wpi::math::Rotation2d&)>&
        heading) {
  for (PathElement& element : elements) {
    if (auto* target = std::get_if<TranslationTarget>(&element)) {
      target->translation = position(target->translation);
    } else if (auto* rotation = std::get_if<RotationTarget>(&element)) {
      rotation->rotation = heading(rotation->rotation);
    } else if (auto* waypoint = std::get_if<Waypoint>(&element)) {
      waypoint->translationTarget.translation =
          position(waypoint->translationTarget.translation);
      waypoint->rotationTarget.rotation =
          heading(waypoint->rotationTarget.rotation);
    }
    // An EventTrigger has nothing to transform. Java rebuilds it from its own
    // fields, which is the same as leaving it alone.
  }
}

}  // namespace

Path& Path::SetFlipped(bool flipped) {
  if (m_flipped == flipped) {
    return *this;
  }
  // The transform is its own inverse, so one implementation serves both
  // directions. Written out rather than routed through FlippingUtil because
  // alliance flipping is always a half-turn about the field center whatever
  // symmetry the field has, and reaching through FlippingUtil would mean
  // forcing and restoring its symmetry type around the loop.
  const double sizeX = field::FlippingUtil::GetFieldSizeX();
  const double sizeY = field::FlippingUtil::GetFieldSizeY();
  TransformElements(
      m_pathElements,
      [sizeX, sizeY](const wpi::math::Translation2d& t) {
        return wpi::math::Translation2d{
            wpi::units::meter_t{sizeX - t.X().value()},
            wpi::units::meter_t{sizeY - t.Y().value()}};
      },
      [](const wpi::math::Rotation2d& r) {
        return r - wpi::math::Rotation2d{wpi::units::radian_t{std::numbers::pi}};
      });
  m_flipped = flipped;
  return *this;
}

Path& Path::SetMirrored(bool mirrored) {
  if (m_mirrored == mirrored) {
    return *this;
  }
  TransformElements(m_pathElements, field::FlippingUtil::MirrorFieldPosition,
                    field::FlippingUtil::MirrorFieldRotation);
  m_mirrored = mirrored;
  return *this;
}

// ---------------------------------------------------------------------------
// Start pose and initial module direction
// ---------------------------------------------------------------------------

wpi::math::Pose2d Path::GetStartPose() const {
  return GetStartPose(wpi::math::Rotation2d{});
}

wpi::math::Pose2d Path::GetStartPose(
    const wpi::math::Rotation2d& fallbackRotation) const {
  if (!IsValid()) {
    throw std::runtime_error{"Path invalid - cannot compute start pose"};
  }

  std::vector<ConstrainedPathElement> elements =
      GetPathElementsWithConstraintsNoWaypoints();
  if (elements.empty()) {
    throw std::runtime_error{"Path must contain at least one element"};
  }

  const wpi::math::Translation2d* resetTranslation = nullptr;
  for (const ConstrainedPathElement& element : elements) {
    if (const auto* target = std::get_if<TranslationTarget>(&element.first)) {
      resetTranslation = &target->translation;
      break;
    }
  }
  if (resetTranslation == nullptr) {
    throw std::runtime_error{
        "Path must contain at least one translation target"};
  }

  wpi::math::Rotation2d resetRotation = fallbackRotation;
  for (const ConstrainedPathElement& element : elements) {
    if (const auto* target = std::get_if<RotationTarget>(&element.first)) {
      resetRotation = target->rotation;
      break;
    }
  }

  return wpi::math::Pose2d{*resetTranslation, resetRotation};
}

wpi::math::Rotation2d Path::GetInitialModuleDirection() const {
  return GetInitialModuleDirection([this] { return GetStartPose(); });
}

wpi::math::Rotation2d Path::GetInitialModuleDirection(
    const wpi::math::Rotation2d& fallbackRotation) const {
  return GetInitialModuleDirection(
      [this, fallbackRotation] { return GetStartPose(fallbackRotation); });
}

wpi::math::Rotation2d Path::GetInitialModuleDirection(
    const std::function<wpi::math::Pose2d()>& poseSupplier) const {
  // Called before the validity check, as in the Java line: an invalid path
  // reached through GetInitialModuleDirection() therefore throws out of
  // GetStartPose rather than returning a zero rotation.
  wpi::math::Pose2d robotPose = poseSupplier();

  if (!IsValid()) {
    return wpi::math::Rotation2d{};
  }

  std::vector<const TranslationTarget*> translationTargets;
  std::vector<ConstrainedPathElement> elements =
      GetPathElementsWithConstraintsNoWaypoints();
  for (const ConstrainedPathElement& element : elements) {
    if (const auto* target = std::get_if<TranslationTarget>(&element.first)) {
      translationTargets.push_back(target);
    }
  }

  if (translationTargets.empty()) {
    return wpi::math::Rotation2d{};
  }

  auto directionTo = [&robotPose](const wpi::math::Translation2d& target) {
    return robotPose.Rotation() -
           wpi::math::Rotation2d{
               target.X().value() - robotPose.Translation().X().value(),
               target.Y().value() - robotPose.Translation().Y().value()};
  };

  if (translationTargets.size() == 1) {
    return directionTo(translationTargets.front()->translation);
  }

  // Otherwise aim at the first target the robot is not already standing inside
  // the handoff radius of.
  for (const TranslationTarget* target : translationTargets) {
    double handoffRadius = target->intermediateHandoffRadiusMeters.value_or(
        RequireGlobals().intermediateHandoffRadiusMeters);
    double distanceToTarget =
        robotPose.Translation().Distance(target->translation).value();

    if (distanceToTarget > handoffRadius) {
      return directionTo(target->translation);
    }
  }

  return directionTo(translationTargets.back()->translation);
}

// ---------------------------------------------------------------------------
// Copy
// ---------------------------------------------------------------------------

Path Path::Copy() const {
  Path copied{m_pathElements, m_pathConstraints, RequireGlobals()};
  copied.m_handoffMode = m_handoffMode;
  copied.m_tankDriveDirection = m_tankDriveDirection;
  copied.m_flipped = m_flipped;
  copied.m_mirrored = m_mirrored;
  return copied;
}

}  // namespace bline::path
