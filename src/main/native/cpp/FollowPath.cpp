// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/FollowPath.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/driverstation/Alliance.hpp>
#include <wpi/driverstation/MatchState.hpp>
#include <wpi/math/util/MathUtil.hpp>
#include <wpi/system/Timer.hpp>
#include <wpi/util/mutex.hpp>

#include "bline/Alerts.hpp"
#include "bline/ChassisRateLimiter.hpp"
#include "bline/detail/JavaMath.hpp"

namespace bline {

namespace {

using wpi::math::Pose2d;
using wpi::math::Rotation2d;
using wpi::math::Translation2d;

/** Shared epsilon for every segment-length degeneracy check. */
constexpr double kSegmentEpsilon = 1e-6;
/** Epsilon for t-ratio comparisons, to avoid floating-point edge jitter. */
constexpr double kTRatioEpsilon = 1e-9;

constexpr double ToRadians(double degrees) {
  return degrees * std::numbers::pi / 180.0;
}

constexpr double ToDegrees(double radians) {
  return radians * 180.0 / std::numbers::pi;
}

double AngleModulus(double radians) {
  // wpi::math::AngleModulus is the same algorithm as Java's MathUtil.angleModulus
  // -- both are InputModulus with an int truncation -- so the branch behavior at
  // plus or minus pi agrees. The golden trace checks that rather than trusting it.
  return wpi::math::AngleModulus(wpi::units::radian_t{radians}).value();
}

/**
 * Every process-wide setting the Java line holds in a static field.
 *
 * One lock covers all of them. They are written at startup and read once or
 * twice per tick, so there is nothing to gain from finer granularity and a
 * single lock is easier to reason about.
 */
struct SharedState {
  wpi::util::mutex mutex;

  std::function<double()> timestampSupplier;
  std::function<void(std::string_view, const Pose2d&)> poseLoggingConsumer;
  std::function<void(std::string_view, const std::vector<Translation2d>&)>
      translationListLoggingConsumer;
  std::function<void(std::string_view, double)> doubleLoggingConsumer;
  std::function<void(std::string_view, bool)> booleanLoggingConsumer;

  /**
   * Event trigger actions by key.
   *
   * A registered CommandPtr is kept alive here for the life of the process and
   * scheduled by raw pointer each time, which is the C++ answer to Java holding
   * a bare Command reference and relying on the collector.
   */
  std::map<std::string, std::function<void()>, std::less<>> eventTriggers;
  std::vector<wpi::cmd::CommandPtr> ownedEventCommands;

  std::function<double()> rotationOverrideSupplier;
  RotationOverrideBehavior rotationOverrideBehavior =
      RotationOverrideBehavior::kBypassConstraints;
};

SharedState& Shared() {
  static SharedState state;
  return state;
}

double Now() {
  std::function<double()> supplier;
  {
    std::scoped_lock lock{Shared().mutex};
    supplier = Shared().timestampSupplier;
  }
  if (supplier) {
    return supplier();
  }
  return wpi::Timer::GetTimestamp().value();
}

void LogDouble(std::string_view key, double value) {
  std::function<void(std::string_view, double)> consumer;
  {
    std::scoped_lock lock{Shared().mutex};
    consumer = Shared().doubleLoggingConsumer;
  }
  if (consumer) {
    consumer(key, value);
  }
}

void LogBoolean(std::string_view key, bool value) {
  std::function<void(std::string_view, bool)> consumer;
  {
    std::scoped_lock lock{Shared().mutex};
    consumer = Shared().booleanLoggingConsumer;
  }
  if (consumer) {
    consumer(key, value);
  }
}

void LogPose(std::string_view key, const Pose2d& value) {
  std::function<void(std::string_view, const Pose2d&)> consumer;
  {
    std::scoped_lock lock{Shared().mutex};
    consumer = Shared().poseLoggingConsumer;
  }
  if (consumer) {
    consumer(key, value);
  }
}

void LogTranslationList(std::string_view key,
                        const std::vector<Translation2d>& value) {
  std::function<void(std::string_view, const std::vector<Translation2d>&)>
      consumer;
  {
    std::scoped_lock lock{Shared().mutex};
    consumer = Shared().translationListLoggingConsumer;
  }
  if (consumer) {
    consumer(key, value);
  }
}

Translation2d Meters(double x, double y) {
  return Translation2d{wpi::units::meter_t{x}, wpi::units::meter_t{y}};
}

double DistanceBetween(const Translation2d& a, const Translation2d& b) {
  return a.Distance(b).value();
}

/** Clamps a t_ratio into [0, 1]. */
double ClampTRatio(double tRatio) {
  return std::max(0.0, std::min(1.0, tRatio));
}

/**
 * The clamped projection ratio of a point onto a segment.
 *
 * Note the epsilon is compared against a *squared* length here while every other
 * degeneracy check in this file compares it against a length. That asymmetry is
 * the Java line's, is arguably a latent bug, and is ported exactly as-is;
 * CPP_PORT_PLAN.md §7 says to file it rather than fix it during the port.
 */
double CalculateSegmentProjectionT(const Translation2d& segmentStart,
                                   const Translation2d& segmentEnd,
                                   const Translation2d& point) {
  double dx = segmentEnd.X().value() - segmentStart.X().value();
  double dy = segmentEnd.Y().value() - segmentStart.Y().value();
  double segmentLengthSquared = dx * dx + dy * dy;
  if (segmentLengthSquared < kSegmentEpsilon) {
    return 0.0;
  }

  double dxPoint = point.X().value() - segmentStart.X().value();
  double dyPoint = point.Y().value() - segmentStart.Y().value();
  double t = (dxPoint * dx + dyPoint * dy) / segmentLengthSquared;
  return std::max(0.0, std::min(1.0, t));
}

Translation2d CalculateProjectedPointOnSegment(const Translation2d& segmentStart,
                                               const Translation2d& segmentEnd,
                                               const Translation2d& point) {
  double t = CalculateSegmentProjectionT(segmentStart, segmentEnd, point);
  double dx = segmentEnd.X().value() - segmentStart.X().value();
  double dy = segmentEnd.Y().value() - segmentStart.Y().value();
  return Meters(segmentStart.X().value() + t * dx,
                segmentStart.Y().value() + t * dy);
}

/**
 * Java's `Math.signum`: zero and NaN pass through, everything else becomes its
 * sign. Not `std::copysign`, which would turn zero into 1.
 */
double Signum(double value) {
  if (value == 0.0 || std::isnan(value)) {
    return value;
  }
  return value > 0.0 ? 1.0 : -1.0;
}

/**
 * Raises a command output to a minimum magnitude, to overcome static friction.
 *
 * When the value is zero the sign comes from `directionWhenZero`, and if that is
 * zero too the fallback is positive. Both fallbacks matter: this is called with
 * a controller output that can legitimately be exactly zero.
 */
double ApplyMinimumMagnitude(double value, double minimumMagnitude,
                             double maximumMagnitude, double directionWhenZero,
                             bool enabled) {
  if (!enabled || minimumMagnitude <= 0) {
    return value;
  }

  double boundedMinimum = maximumMagnitude > 0
                              ? std::min(minimumMagnitude, maximumMagnitude)
                              : minimumMagnitude;
  if (std::abs(value) >= boundedMinimum) {
    return value;
  }

  double sign = Signum(value);
  if (sign == 0.0) {
    sign = Signum(directionWhenZero);
  }
  if (sign == 0.0) {
    sign = 1.0;
  }
  return sign * boundedMinimum;
}

bool ShouldFlipPath() {
  std::optional<wpi::Alliance> alliance = wpi::MatchState::GetAlliance();
  return alliance.has_value() && *alliance == wpi::Alliance::RED;
}

}  // namespace

// ---------------------------------------------------------------------------
// Process-wide configuration
// ---------------------------------------------------------------------------

void FollowPath::RegisterEventTrigger(std::string_view key,
                                      std::function<void()> action) {
  if (key.empty() || !action) {
    detail::RaiseAlert("followpath-invalid-event-registration",
                       wpi::util::Alert::Level::MEDIUM,
                       "FollowPath: Ignoring invalid event trigger "
                       "registration for key '{}'",
                       key);
    return;
  }
  std::scoped_lock lock{Shared().mutex};
  Shared().eventTriggers[std::string{key}] = std::move(action);
}

void FollowPath::RegisterEventTrigger(std::string_view key,
                                      wpi::cmd::CommandPtr&& command) {
  if (!command) {
    detail::RaiseAlert("followpath-null-event-command",
                       wpi::util::Alert::Level::MEDIUM,
                       "FollowPath: Ignoring null command registration for key "
                       "'{}'",
                       key);
    return;
  }

  wpi::cmd::Command* raw = command.get();
  {
    std::scoped_lock lock{Shared().mutex};
    Shared().ownedEventCommands.push_back(std::move(command));
  }
  // Scheduling by raw pointer, with ownership parked above for the life of the
  // process. Java gets away with holding the Command directly because a
  // collector keeps it alive for as long as the registry references it.
  RegisterEventTrigger(
      key, [raw] { wpi::cmd::CommandScheduler::GetInstance().Schedule(raw); });
}

void FollowPath::ClearEventTriggers() {
  std::scoped_lock lock{Shared().mutex};
  Shared().eventTriggers.clear();
  Shared().ownedEventCommands.clear();
}

void FollowPath::OverrideRotation(std::function<double()> supplier,
                                  RotationOverrideBehavior behavior) {
  if (!supplier) {
    throw std::invalid_argument{"Rotation override supplier must not be null"};
  }
  std::scoped_lock lock{Shared().mutex};
  Shared().rotationOverrideBehavior = behavior;
  Shared().rotationOverrideSupplier = std::move(supplier);
}

void FollowPath::ClearRotationOverride() {
  std::scoped_lock lock{Shared().mutex};
  Shared().rotationOverrideSupplier = nullptr;
  Shared().rotationOverrideBehavior =
      RotationOverrideBehavior::kBypassConstraints;
}

void FollowPath::SetPoseLoggingConsumer(
    std::function<void(std::string_view, const Pose2d&)> consumer) {
  std::scoped_lock lock{Shared().mutex};
  Shared().poseLoggingConsumer = std::move(consumer);
}

void FollowPath::SetTranslationListLoggingConsumer(
    std::function<void(std::string_view, const std::vector<Translation2d>&)>
        consumer) {
  std::scoped_lock lock{Shared().mutex};
  Shared().translationListLoggingConsumer = std::move(consumer);
}

void FollowPath::SetDoubleLoggingConsumer(
    std::function<void(std::string_view, double)> consumer) {
  std::scoped_lock lock{Shared().mutex};
  Shared().doubleLoggingConsumer = std::move(consumer);
}

void FollowPath::SetBooleanLoggingConsumer(
    std::function<void(std::string_view, bool)> consumer) {
  std::scoped_lock lock{Shared().mutex};
  Shared().booleanLoggingConsumer = std::move(consumer);
}

void FollowPath::SetTimestampSupplier(std::function<double()> supplier) {
  std::scoped_lock lock{Shared().mutex};
  Shared().timestampSupplier = std::move(supplier);
}

// ---------------------------------------------------------------------------
// Builder
// ---------------------------------------------------------------------------

FollowPath::Builder::Builder(
    wpi::cmd::Subsystem* driveSubsystem,
    std::function<Pose2d()> poseSupplier,
    std::function<wpi::math::ChassisVelocities()> robotRelativeSpeedsSupplier,
    std::function<void(const wpi::math::ChassisVelocities&)>
        robotRelativeSpeedsConsumer,
    wpi::math::PIDController translationController,
    wpi::math::PIDController rotationController,
    wpi::math::PIDController crossTrackController)
    : m_driveSubsystem{driveSubsystem},
      m_poseSupplier{std::move(poseSupplier)},
      m_robotRelativeSpeedsSupplier{std::move(robotRelativeSpeedsSupplier)},
      m_robotRelativeSpeedsConsumer{std::move(robotRelativeSpeedsConsumer)},
      m_translationController{translationController},
      m_rotationController{rotationController},
      m_crossTrackController{crossTrackController} {}

FollowPath::Builder& FollowPath::Builder::WithShouldFlip(
    std::function<bool()> shouldFlipPathSupplier) {
  m_shouldFlipPathSupplier = std::move(shouldFlipPathSupplier);
  return *this;
}

FollowPath::Builder& FollowPath::Builder::WithDefaultShouldFlip() {
  m_shouldFlipPathSupplier = &ShouldFlipPath;
  return *this;
}

FollowPath::Builder& FollowPath::Builder::WithShouldMirror(
    std::function<bool()> shouldMirrorPathSupplier) {
  m_shouldMirrorPathSupplier = std::move(shouldMirrorPathSupplier);
  return *this;
}

FollowPath::Builder& FollowPath::Builder::WithPoseReset(
    std::function<void(const Pose2d&)> poseResetConsumer) {
  m_poseResetConsumer = std::move(poseResetConsumer);
  return *this;
}

FollowPath::Builder& FollowPath::Builder::WithTRatioBasedTranslationHandoffs(
    bool enabled) {
  m_useTRatioBasedTranslationHandoffs = enabled;
  return *this;
}

wpi::cmd::CommandPtr FollowPath::Builder::Build(const Path& path) {
  return wpi::cmd::CommandPtr{std::unique_ptr<wpi::cmd::Command>{new FollowPath{
      path, m_driveSubsystem, m_poseSupplier, m_robotRelativeSpeedsSupplier,
      m_robotRelativeSpeedsConsumer, m_shouldFlipPathSupplier,
      m_shouldMirrorPathSupplier, m_poseResetConsumer,
      m_useTRatioBasedTranslationHandoffs, m_translationController,
      m_rotationController, m_crossTrackController}}};
}

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

FollowPath::FollowPath(
    const Path& path, wpi::cmd::Subsystem* driveSubsystem,
    std::function<Pose2d()> poseSupplier,
    std::function<wpi::math::ChassisVelocities()> robotRelativeSpeedsSupplier,
    std::function<void(const wpi::math::ChassisVelocities&)>
        robotRelativeSpeedsConsumer,
    std::function<bool()> shouldFlipPathSupplier,
    std::function<bool()> shouldMirrorPathSupplier,
    std::function<void(const Pose2d&)> poseResetConsumer,
    bool useTRatioBasedTranslationHandoffs,
    wpi::math::PIDController translationController,
    wpi::math::PIDController rotationController,
    wpi::math::PIDController crossTrackController)
    : m_translationController{translationController},
      m_rotationController{rotationController},
      m_crossTrackController{crossTrackController},
      m_path{path.Copy()},
      m_poseSupplier{std::move(poseSupplier)},
      m_robotRelativeSpeedsSupplier{std::move(robotRelativeSpeedsSupplier)},
      m_robotRelativeSpeedsConsumer{std::move(robotRelativeSpeedsConsumer)},
      m_shouldFlipPathSupplier{std::move(shouldFlipPathSupplier)},
      m_shouldMirrorPathSupplier{std::move(shouldMirrorPathSupplier)},
      m_poseResetConsumer{std::move(poseResetConsumer)},
      m_useTRatioBasedTranslationHandoffs{useTRatioBasedTranslationHandoffs} {
  ConfigureControllers();
  if (driveSubsystem != nullptr) {
    AddRequirements(driveSubsystem);
  }
}

void FollowPath::ConfigureControllers() {
  m_translationController.SetTolerance(
      m_path.GetEndTranslationToleranceMeters());
  m_rotationController.SetTolerance(
      ToRadians(m_path.GetEndRotationToleranceDeg()));
  m_crossTrackController.SetTolerance(m_path.GetEndTranslationToleranceMeters());
  m_rotationController.EnableContinuousInput(-std::numbers::pi,
                                             std::numbers::pi);
}

bool FollowPath::TranslationSegmentState::IsDegenerate() const {
  return segmentLength < kSegmentEpsilon;
}

// ---------------------------------------------------------------------------
// Initialize
// ---------------------------------------------------------------------------

void FollowPath::Initialize() {
  if (!m_path.IsValid()) {
    detail::RaiseAlert("followpath-invalid-path", wpi::util::Alert::Level::HIGH,
                       "FollowPath: Path invalid - skipping initialization");
    return;
  }

  if (m_shouldFlipPathSupplier && m_shouldFlipPathSupplier()) {
    m_path.Flip();
  }
  if (m_shouldMirrorPathSupplier && m_shouldMirrorPathSupplier()) {
    m_path.Mirror();
  }
  m_pathElementsWithConstraints =
      m_path.GetPathElementsWithConstraintsNoWaypoints();

  if (m_pathElementsWithConstraints.empty()) {
    throw std::runtime_error{"Path must contain at least one element"};
  }

  // Resolve and apply the start pose once, so every segment-relative
  // calculation afterwards shares one origin.
  Pose2d startPose = m_path.GetStartPose(m_poseSupplier().Rotation());
  if (m_poseResetConsumer) {
    m_poseResetConsumer(startPose);
  }

  m_rotationElementIndex = kNoActiveRotationIndex;
  m_translationElementIndex = 0;
  m_eventTriggerElementIndex = 0;
  m_firedEventTriggerIndices.clear();
  m_firedEventTriggerCount = 0;
  m_lastTimestamp = Now();
  m_pathInitStartPose = m_poseSupplier();
  m_lastSpeeds =
      m_robotRelativeSpeedsSupplier().ToFieldRelative(
          m_pathInitStartPose.Rotation());
  m_previousRotationElementTargetRad =
      m_pathInitStartPose.Rotation().Radians().value();
  m_previousRotationElementIndex = -1;
  m_currentRotationTargetInitRad =
      m_pathInitStartPose.Rotation().Radians().value();
  m_rotationController.Reset();
  m_translationController.Reset();
  ConfigureControllers();

  std::vector<Translation2d> pathTranslations;
  m_robotTranslations.clear();
  m_logCounter = 0;
  for (const ConstrainedPathElement& element : m_pathElementsWithConstraints) {
    if (const auto* target = std::get_if<TranslationTarget>(&element.first)) {
      pathTranslations.push_back(target->translation);
    }
  }
  LogBoolean("FollowPath/useTRatioBasedTranslationHandoffs",
             m_useTRatioBasedTranslationHandoffs);
  LogTranslationList("FollowPath/pathTranslations", pathTranslations);
}

// ---------------------------------------------------------------------------
// Execute
// ---------------------------------------------------------------------------

void FollowPath::Execute() {
  if (!m_path.IsValid()) {
    detail::RaiseAlert("followpath-invalid-path", wpi::util::Alert::Level::HIGH,
                       "FollowPath: Path invalid - skipping execution");
    StopCommandedMotion();
    return;
  }
  double now = Now();
  double dt = now - m_lastTimestamp;
  m_lastTimestamp = now;
  LogDouble("FollowPath/dtSeconds", dt);

  Pose2d currentPose = m_poseSupplier();

  // Phase 1: verify the translation cursor before doing any control math.
  if (m_translationElementIndex >=
      static_cast<int>(m_pathElementsWithConstraints.size())) {
    detail::RaiseAlert("followpath-translation-index-out-of-bounds",
                       wpi::util::Alert::Level::HIGH,
                       "FollowPath: Translation element index out of bounds");
    StopCommandedMotion();
    return;
  }
  if (!IsTranslationTargetAt(m_translationElementIndex)) {
    detail::RaiseAlert("followpath-expected-translation-target",
                       wpi::util::Alert::Level::HIGH,
                       "FollowPath: Expected TranslationTarget at index {}",
                       m_translationElementIndex);
    StopCommandedMotion();
    return;
  }

  // Phase 2: advance translation targets, possibly several in one cycle.
  int previousTranslationIndex = m_translationElementIndex;
  AdvanceTranslationTargets(currentPose);
  bool translationHandoffOccurred =
      m_translationElementIndex != previousTranslationIndex;
  LogBoolean("FollowPath/translationHandoffOccurred", translationHandoffOccurred);
  if (translationHandoffOccurred) {
    LogDouble("FollowPath/translationHandoffFromIndex",
              static_cast<double>(previousTranslationIndex));
    LogDouble("FollowPath/translationHandoffToIndex",
              static_cast<double>(m_translationElementIndex));
  }
  if (m_translationElementIndex >=
          static_cast<int>(m_pathElementsWithConstraints.size()) ||
      !IsTranslationTargetAt(m_translationElementIndex)) {
    detail::RaiseAlert(
        "followpath-invalid-target-after-handoff", wpi::util::Alert::Level::HIGH,
        "FollowPath: Invalid translation target after handoff at index {}",
        m_translationElementIndex);
    StopCommandedMotion();
    return;
  }

  TranslationSegmentState currentSegment =
      GetCurrentTranslationSegmentState(currentPose);
  LogDouble("FollowPath/currentSegmentLengthMeters", currentSegment.segmentLength);
  LogDouble("FollowPath/currentSegmentProgress", currentSegment.segmentProgress);
  LogBoolean("FollowPath/currentSegmentDegenerate", currentSegment.IsDegenerate());

  // Phase 3: choose this cycle's rotation target. When the current segment has
  // none, selection deliberately looks ahead to later segments.
  int lastRotationElementIndex = m_rotationElementIndex;
  RotationSelection rotationSelection = SelectRotationTarget(currentSegment);
  m_rotationElementIndex = rotationSelection.activeRotationIndex >= 0
                               ? rotationSelection.activeRotationIndex
                               : kNoActiveRotationIndex;

  // Keep the interpolation anchor synced to the most recently completed target.
  if (rotationSelection.previousRotationIndex >= 0 &&
      rotationSelection.previousRotationIndex != m_previousRotationElementIndex &&
      IsRotationTargetAt(rotationSelection.previousRotationIndex)) {
    m_previousRotationElementTargetRad =
        std::get<RotationTarget>(
            m_pathElementsWithConstraints[static_cast<std::size_t>(
                                              rotationSelection
                                                  .previousRotationIndex)]
                .first)
            .rotation.Radians()
            .value();
    m_previousRotationElementIndex = rotationSelection.previousRotationIndex;
    m_currentRotationTargetInitRad = currentPose.Rotation().Radians().value();
  }
  if (lastRotationElementIndex != m_rotationElementIndex) {
    LogDouble("FollowPath/rotationElementIndex",
              static_cast<double>(m_rotationElementIndex));
  }
  LogBoolean("FollowPath/rotationHasActiveTarget",
             rotationSelection.activeRotationIndex >= 0);
  LogDouble("FollowPath/rotationPreviousElementIndex",
            static_cast<double>(rotationSelection.previousRotationIndex));

  // Event triggers share the segment and t-ratio semantics of rotation targets.
  ProcessEventTriggers(currentPose);

  // Phase 4: the translational command vector.
  Translation2d targetTranslation =
      IsTranslationTargetAt(m_translationElementIndex)
          ? std::get<TranslationTarget>(
                m_pathElementsWithConstraints[static_cast<std::size_t>(
                                                  m_translationElementIndex)]
                    .first)
                .translation
          : currentPose.Translation();
  double remainingDistance = CalculateRemainingPathDistance();
  double angleToTarget =
      std::atan2(targetTranslation.Y().value() - currentPose.Translation().Y().value(),
                 targetTranslation.X().value() - currentPose.Translation().X().value());

  const std::optional<PathElementConstraint>& translationConstraintSlot =
      m_pathElementsWithConstraints[static_cast<std::size_t>(
                                        m_translationElementIndex)]
          .second;
  if (!translationConstraintSlot ||
      !std::holds_alternative<TranslationTargetConstraint>(
          *translationConstraintSlot)) {
    detail::RaiseAlert(
        "followpath-expected-translation-constraint",
        wpi::util::Alert::Level::HIGH,
        "FollowPath: Expected TranslationTargetConstraint at index {}",
        m_translationElementIndex);
    StopCommandedMotion();
    return;
  }
  const TranslationTargetConstraint translationConstraint =
      std::get<TranslationTargetConstraint>(*translationConstraintSlot);

  // Clamped so the translation controller cannot overpower the cross-track
  // controller during the later velocity and acceleration limiting phase.
  double rawTranslationControllerOutput =
      -m_translationController.Calculate(remainingDistance, 0);
  double clampedTranslationControllerOutput = detail::Clamp(
      rawTranslationControllerOutput, -translationConstraint.maxVelocityMetersPerSec,
      translationConstraint.maxVelocityMetersPerSec);
  bool shouldApplyTranslationMinimum =
      remainingDistance > m_path.GetEndTranslationToleranceMeters();
  double translationControllerOutput = ApplyMinimumMagnitude(
      clampedTranslationControllerOutput,
      translationConstraint.minVelocityMetersPerSec,
      translationConstraint.maxVelocityMetersPerSec, remainingDistance,
      shouldApplyTranslationMinimum);
  bool translationMinimumApplied =
      std::abs(translationControllerOutput) >
      std::abs(clampedTranslationControllerOutput) + 1e-9;
  LogDouble("FollowPath/rawTranslationControllerOutput",
            rawTranslationControllerOutput);
  LogDouble("FollowPath/clampedTranslationControllerOutput",
            clampedTranslationControllerOutput);
  LogDouble("FollowPath/translationControllerOutput", translationControllerOutput);
  LogDouble("FollowPath/minTranslationVelocityMetersPerSec",
            translationConstraint.minVelocityMetersPerSec);
  LogDouble("FollowPath/maxTranslationVelocityMetersPerSec",
            translationConstraint.maxVelocityMetersPerSec);
  LogBoolean("FollowPath/translationMinimumApplied", translationMinimumApplied);

  m_cachedRemainingDistance = remainingDistance;
  double vx = translationControllerOutput * std::cos(angleToTarget);
  double vy = translationControllerOutput * std::sin(angleToTarget);

  double crossTrackError = CalculateCrossTrackError();

  // Deliberately unclamped: teams tune this controller to be aggressive.
  double crossTrackControllerOutput =
      -m_crossTrackController.Calculate(crossTrackError, 0);
  LogDouble("FollowPath/crossTrackControllerOutput", crossTrackControllerOutput);

  // Rotate the cross-track correction into the field frame and add it in.
  vx += crossTrackControllerOutput * std::cos(angleToTarget - std::numbers::pi / 2);
  vy += crossTrackControllerOutput * std::sin(angleToTarget - std::numbers::pi / 2);

  double targetRotationRad = 0.0;
  RotationTargetConstraint rotationConstraint{};

  // Phase 5: the rotational command setpoint.
  if (rotationSelection.activeRotationIndex >= 0 &&
      IsRotationTargetAt(rotationSelection.activeRotationIndex)) {
    const auto activeIndex =
        static_cast<std::size_t>(rotationSelection.activeRotationIndex);
    const RotationTarget currentRotationTarget =
        std::get<RotationTarget>(m_pathElementsWithConstraints[activeIndex].first);

    const std::optional<PathElementConstraint>& rotationConstraintSlot =
        m_pathElementsWithConstraints[activeIndex].second;
    if (!rotationConstraintSlot ||
        !std::holds_alternative<RotationTargetConstraint>(
            *rotationConstraintSlot)) {
      detail::RaiseAlert(
          "followpath-expected-rotation-constraint",
          wpi::util::Alert::Level::HIGH,
          "FollowPath: Expected RotationTargetConstraint at index {}",
          m_rotationElementIndex);
      StopCommandedMotion();
      return;
    }
    rotationConstraint =
        std::get<RotationTargetConstraint>(*rotationConstraintSlot);
    m_currentRotationTargetRad = currentRotationTarget.rotation;

    if (currentRotationTarget.profiledRotation) {
      Translation2d rotationStart =
          rotationSelection.previousRotationIndex < 0
              ? m_pathInitStartPose.Translation()
              : CalculateRotationTargetTranslation(
                    rotationSelection.previousRotationIndex);
      Translation2d rotationEnd = CalculateRotationTargetTranslation(
          rotationSelection.activeRotationIndex);
      double rotationSegmentLength = DistanceBetween(rotationStart, rotationEnd);
      double segmentProgress =
          rotationSegmentLength < kSegmentEpsilon
              ? 1.0
              : CalculateSegmentProjectionT(rotationStart, rotationEnd,
                                            currentPose.Translation());

      // Snap the rotation to complete inside the end-translation tolerance, so
      // a translation that stops early does not leave the heading short.
      double endTranslationTolerance = m_path.GetEndTranslationToleranceMeters();
      if (rotationSegmentLength > kSegmentEpsilon && endTranslationTolerance > 0) {
        double effectiveTolerance =
            std::min(endTranslationTolerance, rotationSegmentLength);
        double toleranceThreshold =
            1.0 - (effectiveTolerance / rotationSegmentLength);
        if (segmentProgress >= toleranceThreshold) {
          segmentProgress = 1.0;
        }
      }

      LogDouble("FollowPath/segmentProgress", segmentProgress);

      double endRotation = currentRotationTarget.rotation.Radians().value();
      // Normalized to [-pi, pi] so interpolation takes the shortest way round.
      double rotationDifference =
          AngleModulus(endRotation - m_previousRotationElementTargetRad);
      targetRotationRad =
          m_previousRotationElementTargetRad + segmentProgress * rotationDifference;
    } else {
      targetRotationRad =
          AngleModulus(currentRotationTarget.rotation.Radians().value());
    }
  } else {
    // No rotation targets remain: hold the most recently completed heading.
    targetRotationRad = m_previousRotationElementTargetRad;
    m_currentRotationTargetRad =
        Rotation2d{wpi::units::radian_t{targetRotationRad}};
    DefaultGlobalConstraints globals = m_path.GetDefaultGlobalConstraints();
    rotationConstraint = RotationTargetConstraint{
        globals.maxVelocityDegPerSec, globals.maxAccelerationDegPerSec2};
  }

  targetRotationRad = AngleModulus(targetRotationRad);
  double rotationPidOutput = m_rotationController.Calculate(
      currentPose.Rotation().Radians().value(), targetRotationRad);
  double rotationErrorRad =
      AngleModulus(targetRotationRad - currentPose.Rotation().Radians().value());
  double rawOmega = rotationPidOutput;
  double maxOmegaRadPerSec = ToRadians(rotationConstraint.maxVelocityDegPerSec);
  double minOmegaRadPerSec = ToRadians(rotationConstraint.minVelocityDegPerSec);
  double clampedOmega =
      detail::Clamp(rawOmega, -maxOmegaRadPerSec, maxOmegaRadPerSec);
  bool shouldApplyRotationMinimum =
      std::abs(rotationErrorRad) > ToRadians(m_path.GetEndRotationToleranceDeg());
  double omega =
      ApplyMinimumMagnitude(clampedOmega, minOmegaRadPerSec, maxOmegaRadPerSec,
                            rotationErrorRad, shouldApplyRotationMinimum);
  bool rotationMinimumApplied =
      std::abs(omega) > std::abs(clampedOmega) + 1e-9;

  std::function<double()> activeRotationOverrideSupplier;
  RotationOverrideBehavior activeRotationOverrideBehavior;
  {
    std::scoped_lock lock{Shared().mutex};
    activeRotationOverrideSupplier = Shared().rotationOverrideSupplier;
    activeRotationOverrideBehavior = Shared().rotationOverrideBehavior;
  }
  bool rotationOverrideActive = static_cast<bool>(activeRotationOverrideSupplier);
  bool rotationOverrideBypassesConstraints =
      rotationOverrideActive &&
      activeRotationOverrideBehavior ==
          RotationOverrideBehavior::kBypassConstraints;
  double rotationOverrideOmegaRadPerSec = 0.0;
  if (rotationOverrideActive) {
    rotationOverrideOmegaRadPerSec = activeRotationOverrideSupplier();
    omega = rotationOverrideOmegaRadPerSec;
    rotationMinimumApplied = false;
  }

  // Phase 6: velocity and acceleration limiting, then output.
  wpi::math::ChassisVelocities targetSpeeds{
      wpi::units::meters_per_second_t{vx}, wpi::units::meters_per_second_t{vy},
      wpi::units::radians_per_second_t{omega}};
  targetSpeeds = ChassisRateLimiter::Limit(
      targetSpeeds, m_lastSpeeds, dt,
      translationConstraint.maxAccelerationMetersPerSec2,
      ToRadians(rotationConstraint.maxAccelerationDegPerSec2),
      translationConstraint.maxVelocityMetersPerSec,
      ToRadians(rotationConstraint.maxVelocityDegPerSec));
  if (rotationOverrideBypassesConstraints) {
    targetSpeeds = wpi::math::ChassisVelocities{
        targetSpeeds.vx, targetSpeeds.vy,
        wpi::units::radians_per_second_t{rotationOverrideOmegaRadPerSec}};
  }

  if (m_robotRelativeSpeedsConsumer) {
    m_robotRelativeSpeedsConsumer(
        targetSpeeds.ToRobotRelative(currentPose.Rotation()));
  }

  m_lastSpeeds = targetSpeeds;

  if (m_logCounter++ % 3 == 0) {
    m_robotTranslations.push_back(currentPose.Translation());

    // Bound memory: keep the most recent points only.
    if (m_robotTranslations.size() > 300) {
      m_robotTranslations.erase(
          m_robotTranslations.begin(),
          m_robotTranslations.begin() +
              static_cast<std::ptrdiff_t>(m_robotTranslations.size() - 250));
    }

    LogTranslationList("FollowPath/robotTranslations", m_robotTranslations);
  }

  LogDouble("FollowPath/remainingPathDistanceMeters", m_cachedRemainingDistance);
  LogDouble("FollowPath/translationElementIndex",
            static_cast<double>(m_translationElementIndex));
  LogDouble("FollowPath/rotationElementIndex",
            static_cast<double>(m_rotationElementIndex));
  LogDouble("FollowPath/targetRotationDeg", ToDegrees(targetRotationRad));
  LogDouble("FollowPath/rawRotationControllerOutput", rawOmega);
  LogDouble("FollowPath/clampedRotationControllerOutput", clampedOmega);
  LogDouble("FollowPath/rotationControllerOutput", omega);
  LogDouble("FollowPath/rotationPidOutputRadPerSec", rotationPidOutput);
  LogBoolean("FollowPath/rotationOverrideActive", rotationOverrideActive);
  LogBoolean("FollowPath/rotationOverrideBypassesConstraints",
             rotationOverrideBypassesConstraints);
  LogDouble("FollowPath/rotationOverrideOmegaRadPerSec",
            rotationOverrideOmegaRadPerSec);
  LogDouble("FollowPath/outputOmegaRadPerSec", targetSpeeds.omega.value());
  LogDouble("FollowPath/minRotationVelocityDegPerSec",
            rotationConstraint.minVelocityDegPerSec);
  LogDouble("FollowPath/maxRotationVelocityDegPerSec",
            rotationConstraint.maxVelocityDegPerSec);
  LogBoolean("FollowPath/rotationMinimumApplied", rotationMinimumApplied);
  LogDouble("FollowPath/rotationErrorDeg",
            ToDegrees((m_currentRotationTargetRad - currentPose.Rotation())
                          .Radians()
                          .value()));
  LogDouble("FollowPath/currentRotationTargetInitRad",
            m_currentRotationTargetInitRad);
  LogDouble("FollowPath/eventTriggerElementIndex",
            static_cast<double>(m_eventTriggerElementIndex));
  LogDouble("FollowPath/eventTriggersFiredCount",
            static_cast<double>(m_firedEventTriggerCount));
}

// ---------------------------------------------------------------------------
// Traversal helpers
// ---------------------------------------------------------------------------

void FollowPath::StopCommandedMotion() {
  wpi::math::ChassisVelocities zeroSpeeds;
  if (m_robotRelativeSpeedsConsumer) {
    m_robotRelativeSpeedsConsumer(zeroSpeeds);
  }
  m_lastSpeeds = zeroSpeeds;
}

bool FollowPath::IsTranslationTargetAt(int index) const {
  return index >= 0 &&
         index < static_cast<int>(m_pathElementsWithConstraints.size()) &&
         std::holds_alternative<TranslationTarget>(
             m_pathElementsWithConstraints[static_cast<std::size_t>(index)].first);
}

bool FollowPath::IsRotationTargetAt(int index) const {
  return index >= 0 &&
         index < static_cast<int>(m_pathElementsWithConstraints.size()) &&
         std::holds_alternative<RotationTarget>(
             m_pathElementsWithConstraints[static_cast<std::size_t>(index)].first);
}

int FollowPath::FindNextTranslationTargetIndex(int startIndex) const {
  for (int i = std::max(startIndex, 0);
       i < static_cast<int>(m_pathElementsWithConstraints.size()); ++i) {
    if (IsTranslationTargetAt(i)) {
      return i;
    }
  }
  return -1;
}

int FollowPath::FindPreviousTranslationTargetIndex(int startIndex) const {
  for (int i = std::min(startIndex,
                        static_cast<int>(m_pathElementsWithConstraints.size()) - 1);
       i >= 0; --i) {
    if (IsTranslationTargetAt(i)) {
      return i;
    }
  }
  return -1;
}

Translation2d FollowPath::GetTranslationAtIndex(int translationIndex) const {
  if (IsTranslationTargetAt(translationIndex)) {
    return std::get<TranslationTarget>(
               m_pathElementsWithConstraints[static_cast<std::size_t>(
                                                 translationIndex)]
                   .first)
        .translation;
  }
  return m_pathInitStartPose.Translation();
}

void FollowPath::AdvanceTranslationTargets(const Pose2d& currentPose) {
  // Deliberately drains through several targets in one cycle, which avoids a
  // one-cycle stall on a chain of tiny or degenerate segments.
  while (true) {
    if (!IsTranslationTargetAt(m_translationElementIndex)) {
      return;
    }

    int nextTranslationIndex =
        FindNextTranslationTargetIndex(m_translationElementIndex + 1);
    if (nextTranslationIndex < 0) {
      return;
    }

    const TranslationTarget currentTranslationTarget = std::get<TranslationTarget>(
        m_pathElementsWithConstraints[static_cast<std::size_t>(
                                          m_translationElementIndex)]
            .first);
    double handoffRadius =
        currentTranslationTarget.intermediateHandoffRadiusMeters.value_or(
            m_path.GetDefaultGlobalConstraints().intermediateHandoffRadiusMeters);

    TranslationSegmentState currentSegment =
        GetCurrentTranslationSegmentState(currentPose);
    if (!ShouldHandoffTranslationTarget(currentPose, currentTranslationTarget,
                                        currentSegment, handoffRadius)) {
      return;
    }

    m_translationElementIndex = nextTranslationIndex;
  }
}

bool FollowPath::ShouldHandoffTranslationTarget(
    const Pose2d& currentPose, const TranslationTarget& currentTranslationTarget,
    const TranslationSegmentState& currentSegment, double handoffRadius) const {
  double distanceToTarget = DistanceBetween(currentPose.Translation(),
                                            currentTranslationTarget.translation);

  // A degenerate segment always hands off, or a zero-length segment deadlocks.
  if (currentSegment.IsDegenerate()) {
    return true;
  }

  if (!m_useTRatioBasedTranslationHandoffs) {
    return distanceToTarget <= handoffRadius;
  }

  double handoffThreshold = 1.0 - (handoffRadius / currentSegment.segmentLength);
  handoffThreshold = std::max(0.0, std::min(1.0, handoffThreshold));
  return currentSegment.segmentProgress >= handoffThreshold ||
         distanceToTarget <= handoffRadius;
}

FollowPath::TranslationSegmentState FollowPath::GetCurrentTranslationSegmentState(
    const Pose2d& currentPose) const {
  if (!IsTranslationTargetAt(m_translationElementIndex)) {
    // An invalid cursor yields a degenerate segment at the robot, so every
    // caller can take one error path.
    Translation2d currentTranslation = currentPose.Translation();
    return TranslationSegmentState{-1,
                                   m_translationElementIndex,
                                   currentTranslation,
                                   currentTranslation,
                                   0.0,
                                   1.0};
  }

  int startTranslationIndex =
      FindPreviousTranslationTargetIndex(m_translationElementIndex - 1);
  Translation2d startTranslation = startTranslationIndex >= 0
                                       ? GetTranslationAtIndex(startTranslationIndex)
                                       : m_pathInitStartPose.Translation();
  Translation2d endTranslation = GetTranslationAtIndex(m_translationElementIndex);
  double segmentLength = DistanceBetween(startTranslation, endTranslation);
  double segmentProgress =
      segmentLength < kSegmentEpsilon
          ? 1.0
          : CalculateSegmentProjectionT(startTranslation, endTranslation,
                                        currentPose.Translation());

  return TranslationSegmentState{startTranslationIndex,
                                 m_translationElementIndex,
                                 startTranslation,
                                 endTranslation,
                                 segmentLength,
                                 segmentProgress};
}

FollowPath::RotationSelection FollowPath::SelectRotationTarget(
    const TranslationSegmentState& currentSegment) const {
  // Selection rule:
  //   1. Candidates on the current segment are chosen by segment progress.
  //   2. On a degenerate segment, the highest t_ratio candidate wins.
  //   3. With no candidate on the current segment, look ahead to later ones.
  int previousRotationIndex = -1;
  int activeRotationIndex = -1;
  double maxTRatioOnCurrentSegment =
      GetMaxTRatioOnSegment(currentSegment.endTranslationIndex);

  for (int i = 0; i < static_cast<int>(m_pathElementsWithConstraints.size());
       ++i) {
    if (!IsRotationTargetAt(i)) {
      continue;
    }

    std::optional<RotationSegmentBounds> bounds = GetRotationSegmentBounds(i);
    if (!bounds) {
      previousRotationIndex = i;
      continue;
    }

    if (bounds->endTranslationIndex < currentSegment.endTranslationIndex) {
      previousRotationIndex = i;
      continue;
    }

    if (bounds->endTranslationIndex > currentSegment.endTranslationIndex) {
      activeRotationIndex = i;
      break;
    }

    const RotationTarget rotationTarget = std::get<RotationTarget>(
        m_pathElementsWithConstraints[static_cast<std::size_t>(i)].first);
    double targetTRatio = ClampTRatio(rotationTarget.tRatio);
    if (currentSegment.IsDegenerate()) {
      if (targetTRatio + kTRatioEpsilon < maxTRatioOnCurrentSegment) {
        previousRotationIndex = i;
        continue;
      }
      activeRotationIndex = i;
      break;
    }

    if (targetTRatio <= currentSegment.segmentProgress + kTRatioEpsilon) {
      previousRotationIndex = i;
      continue;
    }

    activeRotationIndex = i;
    break;
  }

  return RotationSelection{activeRotationIndex, previousRotationIndex};
}

double FollowPath::GetMaxTRatioOnSegment(int segmentEndTranslationIndex) const {
  double maxTRatio = -std::numeric_limits<double>::infinity();
  for (int i = 0; i < static_cast<int>(m_pathElementsWithConstraints.size());
       ++i) {
    if (!IsRotationTargetAt(i)) {
      continue;
    }
    std::optional<RotationSegmentBounds> bounds = GetRotationSegmentBounds(i);
    if (!bounds || bounds->endTranslationIndex != segmentEndTranslationIndex) {
      continue;
    }
    double clampedTRatio = ClampTRatio(
        std::get<RotationTarget>(
            m_pathElementsWithConstraints[static_cast<std::size_t>(i)].first)
            .tRatio);
    maxTRatio = std::max(maxTRatio, clampedTRatio);
  }
  return maxTRatio;
}

std::optional<FollowPath::RotationSegmentBounds>
FollowPath::GetRotationSegmentBounds(int rotationIndex) const {
  if (!IsRotationTargetAt(rotationIndex)) {
    return std::nullopt;
  }

  int startTranslationIndex =
      FindPreviousTranslationTargetIndex(rotationIndex - 1);
  int endTranslationIndex = FindNextTranslationTargetIndex(rotationIndex + 1);
  if (endTranslationIndex < 0) {
    return std::nullopt;
  }

  Translation2d startTranslation = startTranslationIndex >= 0
                                       ? GetTranslationAtIndex(startTranslationIndex)
                                       : m_pathInitStartPose.Translation();
  Translation2d endTranslation = GetTranslationAtIndex(endTranslationIndex);
  return RotationSegmentBounds{startTranslationIndex, endTranslationIndex,
                               startTranslation, endTranslation};
}

Translation2d FollowPath::CalculateRotationTargetTranslation(int index) const {
  if (!IsRotationTargetAt(index)) {
    detail::RaiseAlert("followpath-invalid-rotation-index",
                       wpi::util::Alert::Level::MEDIUM,
                       "FollowPath: Invalid rotation target index: {}", index);
    return Translation2d{};
  }

  std::optional<RotationSegmentBounds> bounds = GetRotationSegmentBounds(index);
  if (!bounds) {
    detail::RaiseAlert(
        "followpath-missing-rotation-bounds", wpi::util::Alert::Level::MEDIUM,
        "FollowPath: Missing translation bounds for rotation target at index {}",
        index);
    return Translation2d{};
  }

  const RotationTarget rotationTarget = std::get<RotationTarget>(
      m_pathElementsWithConstraints[static_cast<std::size_t>(index)].first);
  double tRatio = ClampTRatio(rotationTarget.tRatio);
  Translation2d pointOnSegment =
      Meters(bounds->startTranslation.X().value() +
                 (bounds->endTranslation.X().value() -
                  bounds->startTranslation.X().value()) *
                     tRatio,
             bounds->startTranslation.Y().value() +
                 (bounds->endTranslation.Y().value() -
                  bounds->startTranslation.Y().value()) *
                     tRatio);
  LogPose("FollowPath/rotationTargetPose",
          Pose2d{pointOnSegment, rotationTarget.rotation});
  return pointOnSegment;
}

double FollowPath::CalculateRemainingPathDistance() const {
  // Reads the pose supplier again rather than taking the tick's pose as an
  // argument. That is Java's call count and it is preserved: a supplier backed
  // by a live pose estimator can return a different answer here.
  Translation2d previousTranslation = m_poseSupplier().Translation();
  double remainingDistance = 0;
  for (int i = m_translationElementIndex;
       i < static_cast<int>(m_pathElementsWithConstraints.size()); ++i) {
    if (IsTranslationTargetAt(i)) {
      Translation2d translation = std::get<TranslationTarget>(
                                      m_pathElementsWithConstraints[static_cast<
                                          std::size_t>(i)]
                                          .first)
                                      .translation;
      remainingDistance += DistanceBetween(previousTranslation, translation);
      previousTranslation = translation;
    }
  }
  return remainingDistance;
}

double FollowPath::CalculateCrossTrackError() const {
  Translation2d targetTranslation = std::get<TranslationTarget>(
                                        m_pathElementsWithConstraints[static_cast<
                                            std::size_t>(
                                            m_translationElementIndex)]
                                            .first)
                                        .translation;
  Translation2d prevTranslation = GetCurrentTranslationSegmentStart();

  Pose2d currentPose = m_poseSupplier();
  Translation2d robotPosition = currentPose.Translation();

  Translation2d closestPoint = CalculateProjectedPointOnSegment(
      prevTranslation, targetTranslation, robotPosition);

  double pathVectorX =
      targetTranslation.X().value() - prevTranslation.X().value();
  double pathVectorY =
      targetTranslation.Y().value() - prevTranslation.Y().value();
  double robotVectorX = robotPosition.X().value() - prevTranslation.X().value();
  double robotVectorY = robotPosition.Y().value() - prevTranslation.Y().value();

  // Cross product decides which side: positive is left, negative is right.
  double crossProduct = pathVectorX * robotVectorY - pathVectorY * robotVectorX;

  double signedError = DistanceBetween(robotPosition, closestPoint);
  if (crossProduct < 0) {
    signedError = -signedError;
  }

  LogPose("FollowPath/closestPoint", Pose2d{closestPoint, currentPose.Rotation()});
  LogDouble("FollowPath/crossTrackError", signedError);

  return signedError;
}

Translation2d FollowPath::GetCurrentTranslationSegmentStart() const {
  int previousTranslationIndex =
      FindPreviousTranslationTargetIndex(m_translationElementIndex - 1);
  return previousTranslationIndex >= 0
             ? GetTranslationAtIndex(previousTranslationIndex)
             : m_pathInitStartPose.Translation();
}

// ---------------------------------------------------------------------------
// Event triggers
// ---------------------------------------------------------------------------

void FollowPath::ProcessEventTriggers(const Pose2d& currentPose) {
  while (m_eventTriggerElementIndex <
         static_cast<int>(m_pathElementsWithConstraints.size())) {
    const auto index = static_cast<std::size_t>(m_eventTriggerElementIndex);
    const PathElement& element = m_pathElementsWithConstraints[index].first;
    if (!std::holds_alternative<EventTrigger>(element)) {
      m_eventTriggerElementIndex++;
      continue;
    }
    if (m_firedEventTriggerIndices.contains(m_eventTriggerElementIndex)) {
      m_eventTriggerElementIndex++;
      continue;
    }
    if (!IsEventTriggerTRatioReached(m_eventTriggerElementIndex, currentPose)) {
      break;
    }

    const EventTrigger& trigger = std::get<EventTrigger>(element);
    std::function<void()> action;
    {
      std::scoped_lock lock{Shared().mutex};
      auto it = Shared().eventTriggers.find(trigger.libKey);
      if (it != Shared().eventTriggers.end()) {
        action = it->second;
      }
    }
    if (action) {
      // Invoked outside the lock: the action is arbitrary user code and may
      // register triggers or schedule commands of its own.
      action();
    } else {
      detail::RaiseAlert("followpath-unregistered-event-trigger",
                         wpi::util::Alert::Level::MEDIUM,
                         "FollowPath: Unregistered event trigger key: {}",
                         trigger.libKey);
    }
    m_firedEventTriggerIndices.insert(m_eventTriggerElementIndex);
    m_firedEventTriggerCount++;
    m_eventTriggerElementIndex++;
  }
}

bool FollowPath::IsEventTriggerTRatioReached(int eventIndex,
                                             const Pose2d& currentPose) const {
  if (eventIndex >= static_cast<int>(m_pathElementsWithConstraints.size()) ||
      !std::holds_alternative<EventTrigger>(
          m_pathElementsWithConstraints[static_cast<std::size_t>(eventIndex)]
              .first)) {
    return false;
  }
  if (IsEventTriggerNextSegment(eventIndex)) {
    return false;
  }
  if (IsEventTriggerPreviousSegment(eventIndex)) {
    return true;
  }

  const Translation2d* translationA = nullptr;
  const Translation2d* translationB = nullptr;
  for (int i = eventIndex - 1; i >= 0; --i) {
    if (IsTranslationTargetAt(i)) {
      translationA = &std::get<TranslationTarget>(
                          m_pathElementsWithConstraints[static_cast<std::size_t>(
                                                            i)]
                              .first)
                          .translation;
      break;
    }
  }
  for (int i = eventIndex + 1;
       i < static_cast<int>(m_pathElementsWithConstraints.size()); ++i) {
    if (IsTranslationTargetAt(i)) {
      translationB = &std::get<TranslationTarget>(
                          m_pathElementsWithConstraints[static_cast<std::size_t>(
                                                            i)]
                              .first)
                          .translation;
      break;
    }
  }
  if (translationA == nullptr || translationB == nullptr) {
    detail::RaiseAlert(
        "followpath-missing-event-bounds", wpi::util::Alert::Level::MEDIUM,
        "FollowPath: Missing translation bounds for event trigger at index {}",
        eventIndex);
    return false;
  }

  double segmentLength = DistanceBetween(*translationA, *translationB);
  if (segmentLength < kSegmentEpsilon) {
    return true;
  }

  double segmentProgress = CalculateSegmentProjectionT(
      *translationA, *translationB, currentPose.Translation());

  double targetTRatio =
      std::get<EventTrigger>(
          m_pathElementsWithConstraints[static_cast<std::size_t>(eventIndex)]
              .first)
          .tRatio;
  return segmentProgress >= targetTRatio;
}

bool FollowPath::IsEventTriggerPreviousSegment(int eventIndex) const {
  if (eventIndex > m_translationElementIndex) {
    return false;
  }
  for (int i = eventIndex; i < m_translationElementIndex; ++i) {
    if (IsTranslationTargetAt(i)) {
      return true;
    }
  }
  return false;
}

bool FollowPath::IsEventTriggerNextSegment(int eventIndex) const {
  return eventIndex > m_translationElementIndex;
}

// ---------------------------------------------------------------------------
// Completion
// ---------------------------------------------------------------------------

bool FollowPath::IsFinished() {
  if (!m_path.IsValid()) {
    detail::RaiseAlert("followpath-invalid-path", wpi::util::Alert::Level::HIGH,
                       "FollowPath: Path invalid - finishing early");
    return true;
  }

  // Completion needs both traversals to be on their final targets.
  bool isLastRotationElement = m_rotationElementIndex == kNoActiveRotationIndex;
  if (!isLastRotationElement) {
    isLastRotationElement = true;
    for (int i = m_rotationElementIndex + 1;
         i < static_cast<int>(m_pathElementsWithConstraints.size()); ++i) {
      if (IsRotationTargetAt(i)) {
        isLastRotationElement = false;
        break;
      }
    }
  }
  bool isLastTranslationElement = true;
  for (int i = m_translationElementIndex + 1;
       i < static_cast<int>(m_pathElementsWithConstraints.size()); ++i) {
    if (IsTranslationTargetAt(i)) {
      isLastTranslationElement = false;
      break;
    }
  }
  bool translationAtSetpoint = m_translationController.AtSetpoint();
  bool rotationAtSetpoint =
      std::abs((m_currentRotationTargetRad - m_poseSupplier().Rotation())
                   .Radians()
                   .value()) < ToRadians(m_path.GetEndRotationToleranceDeg());
  bool finished = isLastRotationElement && isLastTranslationElement &&
                  translationAtSetpoint && rotationAtSetpoint;

  LogBoolean("FollowPath/finished", finished);
  LogBoolean("FollowPath/finishedIsLastRotationElement", isLastRotationElement);
  LogBoolean("FollowPath/finishedIsLastTranslationElement",
             isLastTranslationElement);
  LogBoolean("FollowPath/finishedTranslationAtSetpoint", translationAtSetpoint);
  LogBoolean("FollowPath/finishedRotationAtSetpoint", rotationAtSetpoint);
  return finished;
}

void FollowPath::End(bool interrupted) {
  StopCommandedMotion();
}

double FollowPath::GetRemainingPathDistanceMeters() const {
  if (!m_path.IsValid() || m_pathElementsWithConstraints.empty() ||
      !IsTranslationTargetAt(m_translationElementIndex)) {
    return 0.0;
  }
  return CalculateRemainingPathDistance();
}

}  // namespace bline
