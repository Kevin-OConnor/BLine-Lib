// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/Path.hpp"

#include <limits>
#include <mutex>
#include <stdexcept>
#include <type_traits>

#include <wpi/util/mutex.hpp>

#include "bline/Alerts.hpp"
#include "bline/FlippingUtil.hpp"
#include "bline/JsonUtils.hpp"

namespace bline {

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
        JsonUtils::LoadGlobalConstraints(JsonUtils::ProjectRoot());
  }

  // Java assigns the parameter to its private static field, so every
  // construction rewrites the process-wide defaults. Preserved deliberately; see
  // the class documentation.
  StoreGlobals(*defaultGlobalConstraints);

  ValidatePathEndpoints();
}

Path::Path(std::vector<PathElement> pathElements)
    : Path{std::move(pathElements), std::nullopt, LoadGlobals()} {}

Path::Path(std::vector<PathElement> pathElements, PathConstraints constraints)
    : Path{std::move(pathElements), std::move(constraints), LoadGlobals()} {}

Path::Path(PathConstraints constraints, std::vector<PathElement> pathElements)
    : Path{std::move(pathElements), std::move(constraints), LoadGlobals()} {}

Path::Path(const std::filesystem::path& autosDir, std::string_view pathFileName)
    : Path{JsonUtils::LoadPath(autosDir, std::string{pathFileName} + ".json")} {
  // Java copies the loaded path's elements and constraints into a fresh object
  // and re-runs validation. Copying the loaded path outright is equivalent --
  // it was just built by the same constructor, so its flipped flag is false and
  // its valid flag is whatever re-validating would produce -- and it avoids
  // emitting the validation diagnostic twice for one load.
}

Path::Path(std::string_view pathFileName)
    : Path{JsonUtils::ProjectRoot(), pathFileName} {}

void Path::ValidatePathEndpoints() {
  if (m_pathElements.empty()) {
    m_isValid = false;
    // HIGH, not MEDIUM: a path that failed validation is not followed at all,
    // so the routine that depends on it silently does nothing.
    detail::RaiseAlert("path-empty", wpi::util::Alert::Level::HIGH,
                       "Path validation failed: Path cannot be empty");
    return;
  }

  if (m_pathElements.size() == 1) {
    // Only a lone rotation target is rejected. A lone event trigger passes, as
    // it does in the Java line.
    if (std::holds_alternative<RotationTarget>(m_pathElements[0])) {
      m_isValid = false;
      detail::RaiseAlert(
          "path-single-rotation-target", wpi::util::Alert::Level::HIGH,
          "Path validation failed: Path cannot consist of a single rotation "
          "target");
    }
    return;
  }

  const PathElement& first = m_pathElements.front();
  const PathElement& last = m_pathElements.back();

  auto isEndpoint = [](const PathElement& element) {
    return std::holds_alternative<Waypoint>(element) ||
           std::holds_alternative<TranslationTarget>(element);
  };

  if (!isEndpoint(first) || !isEndpoint(last)) {
    m_isValid = false;
    detail::RaiseAlert(
        "path-endpoints", wpi::util::Alert::Level::HIGH,
        "Path validation failed: First and last path elements must both be "
        "either Waypoints or TranslationTargets. First element is: {}, Last "
        "element is: {}",
        PathElementTypeName(first), PathElementTypeName(last));
  }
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
  if (!IsValid()) {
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
    double globalMaxValue) {
  double maxValue =
      FindRangedConstraintValue(maxConstraints, ordinal).value_or(
          globalMaxValue);
  double minValue =
      FindRangedConstraintValue(minConstraints, ordinal).value_or(0.0);

  if (minValue > maxValue) {
    // MEDIUM: the path still runs, just against the global limit rather than
    // the one that was asked for.
    detail::RaiseAlert(
        "path-constraint-conflict", wpi::util::Alert::Level::MEDIUM,
        "Path constraint conflict for {} at ordinal {}: minimum {} exceeds "
        "maximum {}; using global default {} and disabling the minimum baseline",
        label, ordinal, minValue, maxValue, globalMaxValue);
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
  std::vector<ConstrainedPathElement> elementsWithConstraints;
  if (!IsValid()) {
    return elementsWithConstraints;
  }

  const DefaultGlobalConstraints globals = RequireGlobals();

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
          globals.maxVelocityMetersPerSec);
      double translationAcceleration = ResolveMaxConstraintValue(
          m_pathConstraints.GetMaxAccelerationMetersPerSec2(),
          translationOrdinal, globals.maxAccelerationMetersPerSec2);
      ResolvedConstraintValue rotationVelocity = ResolveConstraintValue(
          "rotation velocity", rotationOrdinal,
          m_pathConstraints.GetMaxVelocityDegPerSec(),
          m_pathConstraints.GetMinVelocityDegPerSec(),
          globals.maxVelocityDegPerSec);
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
          globals.maxVelocityMetersPerSec);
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
          globals.maxVelocityDegPerSec);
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
  std::vector<ConstrainedPathElement> out;
  if (!IsValid()) {
    return out;
  }

  std::vector<ConstrainedPathElement> elementsWithConstraints =
      GetPathElementsWithConstraints();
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

void Path::Flip() {
  if (!IsValid()) {
    return;
  }

  if (m_flipped) {
    return;
  }

  // Flipping to the other alliance is always a 180 degree rotation about the
  // field center, whatever symmetry the field itself has, so the symmetry type
  // is forced and restored around the loop.
  FlippingUtil::FieldSymmetry previousSymmetryType =
      FlippingUtil::GetSymmetryType();
  FlippingUtil::SetSymmetryType(FlippingUtil::FieldSymmetry::kRotational);

  struct SymmetryRestore {
    FlippingUtil::FieldSymmetry previous;
    ~SymmetryRestore() { FlippingUtil::SetSymmetryType(previous); }
  } restore{previousSymmetryType};

  for (PathElement& element : m_pathElements) {
    if (auto* target = std::get_if<TranslationTarget>(&element)) {
      target->translation =
          FlippingUtil::FlipFieldPosition(target->translation);
    } else if (auto* rotation = std::get_if<RotationTarget>(&element)) {
      rotation->rotation = FlippingUtil::FlipFieldRotation(rotation->rotation);
    } else if (auto* waypoint = std::get_if<Waypoint>(&element)) {
      waypoint->translationTarget.translation = FlippingUtil::FlipFieldPosition(
          waypoint->translationTarget.translation);
      waypoint->rotationTarget.rotation =
          FlippingUtil::FlipFieldRotation(waypoint->rotationTarget.rotation);
    }
    // An EventTrigger has nothing to flip. Java rebuilds it from its own fields,
    // which is the same as leaving it alone.
  }
  m_flipped = true;
}

void Path::Mirror() {
  if (!IsValid()) {
    return;
  }

  for (PathElement& element : m_pathElements) {
    if (auto* target = std::get_if<TranslationTarget>(&element)) {
      target->translation =
          FlippingUtil::MirrorFieldPosition(target->translation);
    } else if (auto* rotation = std::get_if<RotationTarget>(&element)) {
      rotation->rotation = FlippingUtil::MirrorFieldRotation(rotation->rotation);
    } else if (auto* waypoint = std::get_if<Waypoint>(&element)) {
      waypoint->translationTarget.translation =
          FlippingUtil::MirrorFieldPosition(
              waypoint->translationTarget.translation);
      waypoint->rotationTarget.rotation = FlippingUtil::MirrorFieldRotation(
          waypoint->rotationTarget.rotation);
    }
  }
}

void Path::UndoFlip() {
  if (!IsValid()) {
    return;
  }

  if (!m_flipped) {
    return;
  }
  // A rotational flip is its own inverse, so undoing one is applying it again.
  // Clearing the latch first is what lets Flip() past its early return; setting
  // it again afterwards is what leaves the path marked un-flipped.
  m_flipped = false;
  Flip();
  m_flipped = false;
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
  copied.m_flipped = m_flipped;
  copied.m_isValid = m_isValid;
  return copied;
}

}  // namespace bline
