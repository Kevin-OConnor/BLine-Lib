// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "Follower.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <mutex>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <variant>

#include <wpi/math/util/MathUtil.hpp>
#include <wpi/system/Timer.hpp>
#include <wpi/util/mutex.hpp>

#include "bline/Alerts.hpp"
#include "bline/detail/JavaMath.hpp"
#include "bline/path/HandoffMode.hpp"

namespace bline::following {

using path::DriveDirection;
using path::EventTrigger;
using path::HandoffMode;
using path::PreparedPath;
using path::RotationTarget;
using path::TranslationTarget;

namespace {

constexpr double ToRadians(double degrees) {
  return degrees * std::numbers::pi / 180.0;
}

constexpr double ToDegrees(double radians) {
  return radians * 180.0 / std::numbers::pi;
}

double AngleModulus(double radians) {
  return wpi::math::AngleModulus(wpi::units::radian_t{radians}).value();
}

/**
 * Every process-wide setting the Java line holds in a static field.
 *
 * One lock covers all of them. They are written at startup and read once or
 * twice per tick, so there is nothing to gain from finer granularity.
 */
struct SharedState {
  wpi::util::mutex mutex;
  std::function<double()> timestampSupplier;
  std::function<void(std::string_view, const wpi::math::Pose2d&)>
      poseLoggingConsumer;
  std::function<void(std::string_view,
                     const std::vector<wpi::math::Translation2d>&)>
      translationListLoggingConsumer;
  std::function<void(std::string_view, double)> doubleLoggingConsumer;
  std::function<void(std::string_view, bool)> booleanLoggingConsumer;
  std::function<double()> rotationOverrideSupplier;
  FollowerSession::RotationOverrideBehavior rotationOverrideBehavior =
      FollowerSession::RotationOverrideBehavior::kBypassConstraints;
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
  return supplier ? supplier() : wpi::Timer::GetTimestamp().value();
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

void LogPose(std::string_view key, const wpi::math::Pose2d& value) {
  std::function<void(std::string_view, const wpi::math::Pose2d&)> consumer;
  {
    std::scoped_lock lock{Shared().mutex};
    consumer = Shared().poseLoggingConsumer;
  }
  if (consumer) {
    consumer(key, value);
  }
}

void LogTranslations(std::string_view key,
                     const std::vector<wpi::math::Translation2d>& value) {
  std::function<void(std::string_view,
                     const std::vector<wpi::math::Translation2d>&)>
      consumer;
  {
    std::scoped_lock lock{Shared().mutex};
    consumer = Shared().translationListLoggingConsumer;
  }
  if (consumer) {
    consumer(key, value);
  }
}

bool AllFinite(std::initializer_list<double> values) {
  return std::all_of(values.begin(), values.end(),
                     [](double v) { return std::isfinite(v); });
}

wpi::math::ChassisVelocities Make(double vx, double vy, double omega) {
  return wpi::math::ChassisVelocities{
      wpi::units::meters_per_second_t{vx},
      wpi::units::meters_per_second_t{vy},
      wpi::units::radians_per_second_t{omega}};
}

}  // namespace

// ---------------------------------------------------------------------------
// Process-wide configuration
// ---------------------------------------------------------------------------

void Follower::OverrideRotation(
    std::function<double()> supplier,
    FollowerSession::RotationOverrideBehavior behavior) {
  if (!supplier) {
    throw std::invalid_argument{"Rotation override supplier must not be null"};
  }
  std::scoped_lock lock{Shared().mutex};
  Shared().rotationOverrideBehavior = behavior;
  Shared().rotationOverrideSupplier = std::move(supplier);
}

void Follower::ClearRotationOverride() {
  std::scoped_lock lock{Shared().mutex};
  Shared().rotationOverrideSupplier = nullptr;
  Shared().rotationOverrideBehavior =
      FollowerSession::RotationOverrideBehavior::kBypassConstraints;
}

void Follower::SetTimestampSupplier(std::function<double()> supplier) {
  std::scoped_lock lock{Shared().mutex};
  Shared().timestampSupplier = std::move(supplier);
}

void Follower::SetPoseLoggingConsumer(
    std::function<void(std::string_view, const wpi::math::Pose2d&)> consumer) {
  std::scoped_lock lock{Shared().mutex};
  Shared().poseLoggingConsumer = std::move(consumer);
}

void Follower::SetTranslationListLoggingConsumer(
    std::function<void(std::string_view,
                       const std::vector<wpi::math::Translation2d>&)>
        consumer) {
  std::scoped_lock lock{Shared().mutex};
  Shared().translationListLoggingConsumer = std::move(consumer);
}

void Follower::SetDoubleLoggingConsumer(
    std::function<void(std::string_view, double)> consumer) {
  std::scoped_lock lock{Shared().mutex};
  Shared().doubleLoggingConsumer = std::move(consumer);
}

void Follower::SetBooleanLoggingConsumer(
    std::function<void(std::string_view, bool)> consumer) {
  std::scoped_lock lock{Shared().mutex};
  Shared().booleanLoggingConsumer = std::move(consumer);
}

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

Follower::Follower(const path::Path& path, FollowerSession::Config config,
                   std::function<bool()> shouldFlip,
                   std::function<FollowerSession::EventRun()> events)
    : m_sourcePath{path.Copy()},
      m_config{std::move(config)},
      m_shouldFlipPathSupplier{std::move(shouldFlip)},
      m_events{std::move(events)},
      m_guidance{m_config.translation, m_config.crossTrack},
      m_rotationController{m_config.rotation} {}

void Follower::RequireInactive() const {
  if (m_active) {
    throw std::logic_error{"Cannot reconfigure a running path command"};
  }
}

void Follower::WithTankDriveDirection(DriveDirection direction) {
  RequireInactive();
  m_directionOverride = direction;
}

void Follower::WithShouldFlip(std::function<bool()> supplier) {
  RequireInactive();
  if (!supplier) {
    throw std::invalid_argument{"shouldFlip must not be null"};
  }
  m_shouldFlipPathSupplier = std::move(supplier);
}

void Follower::WithShouldMirror(std::function<bool()> supplier) {
  RequireInactive();
  if (!supplier) {
    throw std::invalid_argument{"shouldMirror must not be null"};
  }
  m_shouldMirrorPathSupplier = std::move(supplier);
}

void Follower::WithPoseReset() {
  RequireInactive();
  m_resetPose = true;
}

void Follower::ConfigureControllers() {
  m_rotationController.SetTolerance(ToRadians(m_endRotationTolerance));
  m_rotationController.EnableContinuousInput(-std::numbers::pi,
                                             std::numbers::pi);
}

// ---------------------------------------------------------------------------
// Initialize
// ---------------------------------------------------------------------------

void Follower::Initialize() {
  m_initialized = false;
  m_executed = false;
  m_rollingHandoff = false;
  m_active = true;
  m_eventExecution = m_events ? std::optional{m_events()} : std::nullopt;
  m_pathElementsWithConstraints.clear();
  m_cachedRemainingDistance = 0.0;

  if (m_config.driveType != DriveType::kTank &&
      m_directionOverride.value_or(DriveDirection::kForward) ==
          DriveDirection::kBackward) {
    detail::RaiseAlert(
        "followpath-backward-requires-tank", wpi::util::Alert::Level::HIGH,
        "FollowPath: BACKWARD tank drive direction requires DriveType::kTank");
    return;
  }

  // Optional rather than default-constructed: PreparedPath has no public
  // default state, which is deliberate -- an unprepared snapshot is not a
  // thing the follower should be able to hold.
  std::optional<PreparedPath> prepared;
  try {
    prepared = PreparedPath::Create(
        m_sourcePath,
        m_shouldFlipPathSupplier
            ? std::optional{m_shouldFlipPathSupplier()}
            : std::nullopt,
        m_shouldMirrorPathSupplier
            ? std::optional{m_shouldMirrorPathSupplier()}
            : std::nullopt);
  } catch (const std::invalid_argument& error) {
    detail::RaiseAlert("followpath-invalid-path",
                       wpi::util::Alert::Level::HIGH, "FollowPath: {}",
                       error.what());
    return;
  }

  m_direction = m_config.driveType == DriveType::kTank
                    ? m_directionOverride.value_or(prepared->GetDirection())
                    : DriveDirection::kForward;
  m_executionDefaults = prepared->GetDefaults();
  m_endTranslationTolerance = prepared->GetTranslationTolerance();
  m_endRotationTolerance = prepared->GetRotationToleranceDegrees();
  m_pathElementsWithConstraints = prepared->GetElements();
  m_rollingEnd = prepared->IsRollingEnd();
  m_tankFinalHeading = prepared->GetTankFinalHeading();

  if (m_resetPose) {
    if (prepared->GetAuthoredStart()) {
      m_config.resetPose(
          prepared->GetAuthoredStart()->Pose(m_config.pose().Rotation()));
    } else {
      detail::RaiseAlert(
          "followpath-no-authored-start", wpi::util::Alert::Level::MEDIUM,
          "FollowPath: Pose reset skipped because the path has no authored "
          "start");
    }
  }

  // Reset traversal state for a fresh run.
  m_rotationElementIndex = kNoActiveRotationIndex;
  m_eventTriggerElementIndex = 0;
  m_firedEventTriggerIndices.clear();
  m_firedEventTriggerCount = 0;
  m_lastTimestamp = Now();
  m_pathInitStartPose = m_config.pose();
  const wpi::math::ChassisVelocities initialMeasured =
      m_config.measuredVelocity();
  if (!AllFinite({m_pathInitStartPose.X().value(),
                  m_pathInitStartPose.Y().value(),
                  m_pathInitStartPose.Rotation().Radians().value(),
                  initialMeasured.vx.value(), initialMeasured.vy.value(),
                  initialMeasured.omega.value(), m_lastTimestamp})) {
    FailExecution("Non-finite initial pose, measured velocity, or timestamp");
    return;
  }

  m_holonomicController =
      m_config.driveType == DriveType::kTank
          ? std::nullopt
          : std::optional<HolonomicController>{std::in_place, initialMeasured,
                                               m_pathInitStartPose.Rotation()};
  m_tankController = m_config.driveType == DriveType::kTank
                         ? std::optional<TankController>{std::in_place,
                                                         initialMeasured}
                         : std::nullopt;
  m_translationProgress.emplace(m_pathElementsWithConstraints,
                                m_pathInitStartPose);
  std::vector<path::PathElement> bareElements;
  bareElements.reserve(m_pathElementsWithConstraints.size());
  for (const PreparedPath::Element& entry : m_pathElementsWithConstraints) {
    bareElements.push_back(entry.first);
  }
  m_rotationProgress.emplace(bareElements, m_pathInitStartPose);
  m_currentRotationTargetInitRad =
      m_pathInitStartPose.Rotation().Radians().value();
  m_rotationController.Reset();
  m_guidance.Reset(m_endTranslationTolerance);
  ConfigureControllers();
  m_initialized = true;

  std::vector<wpi::math::Translation2d> pathTranslations;
  m_robotTranslations.clear();
  m_logCounter = 0;
  for (const PreparedPath::Element& entry : m_pathElementsWithConstraints) {
    if (const auto* target = std::get_if<TranslationTarget>(&entry.first)) {
      pathTranslations.push_back(target->translation);
    }
  }
  LogBoolean("FollowPath/useTRatioBasedTranslationHandoffs",
             prepared->GetHandoffMode() == HandoffMode::kProgress);
  LogTranslations("FollowPath/pathTranslations", pathTranslations);
}

// ---------------------------------------------------------------------------
// Execute
// ---------------------------------------------------------------------------

void Follower::Execute() {  // NOLINT(readability-function-size)
  if (!m_initialized) {
    StopCommandedMotion();
    return;
  }

  const double now = Now();
  const double dt = now - m_lastTimestamp;
  m_lastTimestamp = now;
  LogDouble("FollowPath/dtSeconds", dt);

  const wpi::math::Pose2d currentPose = m_config.pose();
  const wpi::math::ChassisVelocities measured = m_config.measuredVelocity();
  if (!AllFinite({currentPose.X().value(), currentPose.Y().value(),
                  currentPose.Rotation().Radians().value(),
                  measured.vx.value(), measured.vy.value(),
                  measured.omega.value(), now, dt})) {
    FailExecution("Non-finite pose, measured velocity, or timestamp");
    return;
  }
  if (dt <= 0) {
    return;
  }
  m_executed = true;

  const int previousTranslationIndex = m_translationProgress->Index();
  m_translationProgress->Advance(currentPose);
  const bool translationHandoffOccurred =
      m_translationProgress->Index() != previousTranslationIndex;
  LogBoolean("FollowPath/translationHandoffOccurred",
             translationHandoffOccurred);
  if (translationHandoffOccurred) {
    LogDouble("FollowPath/translationHandoffFromIndex",
              static_cast<double>(previousTranslationIndex));
    LogDouble("FollowPath/translationHandoffToIndex",
              static_cast<double>(m_translationProgress->Index()));
  }
  const TranslationProgress::Segment currentSegment =
      m_translationProgress->CurrentSegment(currentPose);
  LogDouble("FollowPath/currentSegmentLengthMeters",
            currentSegment.segmentLength);
  LogDouble("FollowPath/currentSegmentProgress", currentSegment.segmentProgress);
  LogBoolean("FollowPath/currentSegmentDegenerate",
             currentSegment.IsDegenerate());

  // Translation handoff authorizes projection onto the connected next leg. It
  // never replaces the geometric heading progress with the next segment's
  // start heading.
  const int lastRotationElementIndex = m_rotationElementIndex;
  const RotationProgress::Sample rotationSample = m_rotationProgress->Update(
      currentPose.Translation(), m_translationProgress->Index());
  m_rotationElementIndex = rotationSample.activeIndex >= 0
                               ? rotationSample.activeIndex
                               : kNoActiveRotationIndex;
  if (lastRotationElementIndex != m_rotationElementIndex) {
    m_currentRotationTargetInitRad =
        currentPose.Rotation().Radians().value();
    LogDouble("FollowPath/rotationElementIndex",
              static_cast<double>(m_rotationElementIndex));
  }
  LogBoolean("FollowPath/rotationHasActiveTarget",
             rotationSample.activeIndex >= 0);
  LogDouble("FollowPath/rotationPreviousElementIndex",
            static_cast<double>(rotationSample.previousIndex));
  LogDouble("FollowPath/segmentProgress", rotationSample.intervalProgress);

  // Events retain their translation-segment progress and authored ordering.
  ProcessEventTriggers(currentPose, false);

  const wpi::math::Translation2d targetTranslation =
      m_translationProgress->Target();
  const double remainingDistance =
      m_translationProgress->RemainingDistance(currentPose);
  m_cachedRemainingDistance = remainingDistance;
  const bool finalPositionReached =
      m_translationProgress->IsLast() &&
      remainingDistance <= m_endTranslationTolerance;

  if (finalPositionReached && m_rollingEnd) {
    // Preserve the achievable incoming command, including final queued events.
    // Do not invent an instantaneous speed or heading change at the endpoint.
    m_rollingHandoff = true;
    if (m_config.driveType == DriveType::kTank) {
      // A tank retains its body-frame forward speed and turn rate.
      // Reprojecting the previous field vector at a newer heading would
      // introduce lateral motion a tank cannot produce.
      const TankRateLimiter::Velocity command =
          m_tankController->CommandedVelocity();
      m_config.output(Make(command.forward, 0, command.omega));
    } else {
      m_config.output(
          m_holonomicController->RobotRelativeCommand(currentPose.Rotation()));
    }
    return;
  }

  const auto& translationConstraint =
      std::get<PreparedPath::TranslationLimits>(
          m_pathElementsWithConstraints[static_cast<std::size_t>(
                                            m_translationProgress->Index())]
              .second);
  const TranslationProgress::CrossTrack crossTrack =
      m_translationProgress->GetCrossTrack(currentPose);
  const TranslationGuidance::Result requested = m_guidance.Calculate(
      currentPose, targetTranslation, remainingDistance, crossTrack,
      translationConstraint,
      m_rollingEnd || remainingDistance > m_endTranslationTolerance);
  double vx = requested.vx;
  double vy = requested.vy;
  LogPose("FollowPath/closestPoint",
          wpi::math::Pose2d{crossTrack.closestPoint, currentPose.Rotation()});
  LogDouble("FollowPath/crossTrackError", crossTrack.errorMeters);
  LogDouble("FollowPath/rawTranslationControllerOutput", requested.rawSpeed);
  LogDouble("FollowPath/clampedTranslationControllerOutput",
            requested.clampedSpeed);
  LogDouble("FollowPath/translationControllerOutput", requested.speed);
  LogDouble("FollowPath/minTranslationVelocityMetersPerSec",
            translationConstraint.minVelocityMetersPerSec);
  LogDouble("FollowPath/maxTranslationVelocityMetersPerSec",
            translationConstraint.maxVelocityMetersPerSec);
  LogBoolean("FollowPath/translationMinimumApplied", requested.minimumApplied);
  LogDouble("FollowPath/crossTrackControllerOutput", requested.crossTrackOutput);

  // Final settling is deliberately separate from intermediate geometric
  // interpolation.
  if (finalPositionReached && !m_rollingEnd &&
      m_config.driveType != DriveType::kTank) {
    vx = 0;
    vy = 0;
  }
  double targetRotationRad = finalPositionReached
                                 ? m_rotationProgress->FinalHeadingRadians()
                                 : rotationSample.headingRadians;
  const int constraintIndex =
      finalPositionReached ? m_rotationProgress->FinalElementIndex()
      : rotationSample.activeIndex >= 0 ? rotationSample.activeIndex
                                        : -1;
  const PreparedPath::RotationLimits rotationConstraint =
      constraintIndex >= 0
          ? std::get<PreparedPath::RotationLimits>(
                m_pathElementsWithConstraints[static_cast<std::size_t>(
                                                  constraintIndex)]
                    .second)
          : PreparedPath::RotationLimits{
                m_executionDefaults.maxVelocityDegPerSec,
                m_executionDefaults.maxAccelerationDegPerSec2};
  m_currentRotationTargetRad = wpi::math::Rotation2d{wpi::units::radian_t{
      finalPositionReached ? m_rotationProgress->FinalHeadingRadians()
      : constraintIndex >= 0
          ? std::get<RotationTarget>(
                m_pathElementsWithConstraints[static_cast<std::size_t>(
                                                  constraintIndex)]
                    .first)
                .rotation.Radians()
                .value()
          : targetRotationRad}};
  if (finalPositionReached) {
    m_rotationElementIndex = m_rotationProgress->FinalElementIndex();
  }
  if (constraintIndex >= 0) {
    LogPose("FollowPath/rotationTargetPose",
            m_rotationProgress->TargetPose(constraintIndex));
  }

  std::optional<TankController::Target> tankTarget;
  if (m_config.driveType == DriveType::kTank) {
    const double norm = std::hypot(vx, vy);
    const double scale =
        norm > translationConstraint.maxVelocityMetersPerSec
            ? translationConstraint.maxVelocityMetersPerSec / norm
            : 1;
    tankTarget = m_tankController->GetTarget(
        vx * scale, vy * scale, currentPose, finalPositionReached,
        m_tankFinalHeading, ToRadians(m_endRotationTolerance), m_direction);
    targetRotationRad = tankTarget->heading;
    m_currentRotationTargetRad =
        wpi::math::Rotation2d{wpi::units::radian_t{targetRotationRad}};
  }

  targetRotationRad = AngleModulus(targetRotationRad);
  const double rotationPidOutput =
      (tankTarget && !tankTarget->steer)
          ? 0
          : m_rotationController.Calculate(
                currentPose.Rotation().Radians().value(), targetRotationRad);
  const double rotationErrorRad = AngleModulus(
      targetRotationRad - currentPose.Rotation().Radians().value());
  const double rawOmega = rotationPidOutput;
  const double maxOmegaRadPerSec =
      ToRadians(rotationConstraint.maxVelocityDegPerSec);
  const double minOmegaRadPerSec =
      ToRadians(rotationConstraint.minVelocityDegPerSec);
  const double clampedOmega =
      detail::Clamp(rawOmega, -maxOmegaRadPerSec, maxOmegaRadPerSec);
  const bool shouldApplyRotationMinimum =
      std::abs(rotationErrorRad) > ToRadians(m_endRotationTolerance);
  double omega = TranslationGuidance::MinimumMagnitude(
      clampedOmega, minOmegaRadPerSec, maxOmegaRadPerSec, rotationErrorRad,
      shouldApplyRotationMinimum);
  bool rotationMinimumApplied = std::abs(omega) > std::abs(clampedOmega) + 1e-9;

  if ((tankTarget && !tankTarget->steer) ||
      (m_config.driveType != DriveType::kTank && finalPositionReached &&
       std::abs(rotationErrorRad) <= ToRadians(m_endRotationTolerance))) {
    omega = 0;
    rotationMinimumApplied = false;
  }

  std::function<double()> activeRotationOverrideSupplier;
  FollowerSession::RotationOverrideBehavior activeRotationOverrideBehavior;
  {
    std::scoped_lock lock{Shared().mutex};
    activeRotationOverrideSupplier = Shared().rotationOverrideSupplier;
    activeRotationOverrideBehavior = Shared().rotationOverrideBehavior;
  }
  const bool rotationOverrideActive =
      static_cast<bool>(activeRotationOverrideSupplier);
  const bool rotationOverrideBypassesConstraints =
      rotationOverrideActive &&
      activeRotationOverrideBehavior ==
          FollowerSession::RotationOverrideBehavior::kBypassConstraints;
  double rotationOverrideOmegaRadPerSec = 0.0;
  if (rotationOverrideActive) {
    rotationOverrideOmegaRadPerSec = activeRotationOverrideSupplier();
    omega = rotationOverrideOmegaRadPerSec;
    rotationMinimumApplied = false;
  }

  if (!AllFinite({vx, vy, omega})) {
    FailExecution("Non-finite controller output");
    return;
  }

  wpi::math::ChassisVelocities targetSpeeds;
  if (tankTarget) {
    const TankRateLimiter::Result limited = m_tankController->Limit(
        *tankTarget, omega,
        TankRateLimiter::Limits{
            translationConstraint.maxAccelerationMetersPerSec2,
            ToRadians(rotationConstraint.maxAccelerationDegPerSec2),
            translationConstraint.maxVelocityMetersPerSec, maxOmegaRadPerSec},
        dt, m_direction);
    double outputOmega = rotationOverrideBypassesConstraints
                             ? rotationOverrideOmegaRadPerSec
                             : limited.velocity.omega;
    if (finalPositionReached && !rotationOverrideActive &&
        !tankTarget->steer) {
      outputOmega = 0;
    }
    m_tankController->OverrideOmega(outputOmega);
    const wpi::math::ChassisVelocities robotRelative =
        Make(limited.velocity.forward, 0, outputOmega);
    m_config.output(robotRelative);
    targetSpeeds = robotRelative.ToFieldRelative(currentPose.Rotation());
  } else {
    targetSpeeds = m_holonomicController->Limit(
        vx, vy, omega, dt, translationConstraint, rotationConstraint,
        finalPositionReached,
        std::abs(rotationErrorRad) <= ToRadians(m_endRotationTolerance),
        rotationOverrideActive, rotationOverrideBypassesConstraints);
    m_config.output(targetSpeeds.ToRobotRelative(currentPose.Rotation()));
  }

  if (m_logCounter++ % 3 == 0) {
    m_robotTranslations.push_back(currentPose.Translation());
    // Bound memory: keep the most recent points only.
    if (m_robotTranslations.size() > 300) {
      m_robotTranslations.erase(
          m_robotTranslations.begin(),
          m_robotTranslations.begin() +
              static_cast<std::ptrdiff_t>(m_robotTranslations.size() - 250));
    }
    LogTranslations("FollowPath/robotTranslations", m_robotTranslations);
  }

  LogDouble("FollowPath/remainingPathDistanceMeters", m_cachedRemainingDistance);
  LogDouble("FollowPath/translationElementIndex",
            static_cast<double>(m_translationProgress->Index()));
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
// Lifecycle helpers
// ---------------------------------------------------------------------------

void Follower::StopCommandedMotion() {
  m_config.output(wpi::math::ChassisVelocities{});
  if (m_holonomicController) {
    m_holonomicController->Stop();
  }
  if (m_tankController) {
    m_tankController->Stop();
  }
}

void Follower::ProcessEventTriggers(const wpi::math::Pose2d& currentPose,
                                    bool completed) {
  while (m_eventTriggerElementIndex <
         static_cast<int>(m_pathElementsWithConstraints.size())) {
    const path::PathElement& element =
        m_pathElementsWithConstraints[static_cast<std::size_t>(
                                          m_eventTriggerElementIndex)]
            .first;
    if (!std::holds_alternative<EventTrigger>(element)) {
      m_eventTriggerElementIndex++;
      continue;
    }
    if (m_firedEventTriggerIndices.contains(m_eventTriggerElementIndex)) {
      m_eventTriggerElementIndex++;
      continue;
    }
    if (!completed && !m_translationProgress->EventReached(
                          m_eventTriggerElementIndex, currentPose)) {
      break;
    }
    if (m_eventExecution && m_eventExecution->enqueue) {
      m_eventExecution->enqueue(std::get<EventTrigger>(element).libKey);
    }
    m_firedEventTriggerIndices.insert(m_eventTriggerElementIndex);
    m_firedEventTriggerCount++;
    m_eventTriggerElementIndex++;
  }
}

bool Follower::IsFinished() {
  if (!m_initialized) {
    return true;
  }
  if (!m_executed) {
    return false;
  }
  const bool lastTranslation = m_translationProgress->IsLast();
  const bool atPosition =
      lastTranslation &&
      m_translationProgress->RemainingDistance(m_config.pose()) <=
          m_endTranslationTolerance;
  const double measuredHeading = m_config.pose().Rotation().Radians().value();
  const double finalHeading =
      m_config.driveType == DriveType::kTank
          ? m_tankFinalHeading.value_or(measuredHeading)
          : m_rotationProgress->FinalHeadingRadians();
  const bool atRotation =
      std::abs(AngleModulus(finalHeading - measuredHeading)) <=
      ToRadians(m_endRotationTolerance);
  const bool finished =
      m_rollingEnd ? m_rollingHandoff : (atPosition && atRotation);

  LogBoolean("FollowPath/finished", finished);
  LogBoolean("FollowPath/finishedIsLastRotationElement", RotationSampleAtEnd());
  LogBoolean("FollowPath/finishedIsLastTranslationElement", lastTranslation);
  LogBoolean("FollowPath/finishedTranslationAtSetpoint", atPosition);
  LogBoolean("FollowPath/finishedRotationAtSetpoint", atRotation);
  return finished;
}

bool Follower::RotationSampleAtEnd() const {
  return m_rotationElementIndex == kNoActiveRotationIndex ||
         m_rotationElementIndex == m_rotationProgress->FinalElementIndex();
}

void Follower::End(bool interrupted) {
  // Reaching the final tolerance completes the final segment, just as an
  // intermediate handoff completes its segment. Its remaining events must not
  // depend on physically crossing the exact endpoint. Faults and cancellation
  // never dispatch unreached events.
  if (m_active && !interrupted && m_initialized && IsFinished()) {
    ProcessEventTriggers(m_config.pose(), true);
  }
  m_active = false;
  if (interrupted) {
    CancelPendingEvents();
  }
  if (interrupted || !m_initialized || !m_rollingHandoff) {
    StopCommandedMotion();
  }
}

void Follower::CancelPendingEvents() {
  if (m_eventExecution && m_eventExecution->cancel) {
    m_eventExecution->cancel();
  }
}

void Follower::FailExecution(std::string_view message) {
  detail::RaiseAlert("followpath-execution-fault",
                     wpi::util::Alert::Level::HIGH, "FollowPath: {}", message);
  m_initialized = false;
  CancelPendingEvents();
  StopCommandedMotion();
}

int Follower::GetCurrentTranslationElementIndex() const {
  return m_translationProgress ? m_translationProgress->Index() : 0;
}

double Follower::GetRemainingPathDistanceMeters() const {
  if (!m_initialized || m_pathElementsWithConstraints.empty() ||
      !m_translationProgress) {
    return 0.0;
  }
  return m_translationProgress->RemainingDistance(m_config.pose());
}

}  // namespace bline::following
