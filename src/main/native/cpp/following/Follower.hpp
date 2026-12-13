// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <memory>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>

#include "HolonomicController.hpp"
#include "RotationProgress.hpp"
#include "TankController.hpp"
#include "TranslationGuidance.hpp"
#include "TranslationProgress.hpp"
#include "bline/following/FollowerSession.hpp"
#include "bline/path/PreparedPath.hpp"

/**
 * Coordinates one execution; command frameworks and robot wiring stay at its
 * boundaries.
 *
 * The C++ line of `bline.following.Follower`. Internal: FollowerSession is the
 * public face, and it holds one of these behind a pointer so this header never
 * reaches the installed include tree.
 */
namespace bline::following {

class Follower {
 public:
  Follower(const path::Path& path, FollowerSession::Config config,
           std::function<bool()> shouldFlip,
           std::function<FollowerSession::EventRun()> events);

  void WithTankDriveDirection(path::DriveDirection direction);
  void WithShouldFlip(std::function<bool()> supplier);
  void WithShouldMirror(std::function<bool()> supplier);
  void WithPoseReset();

  void Initialize();
  void Execute();
  bool IsFinished();
  void End(bool interrupted);

  int GetCurrentRotationElementIndex() const { return m_rotationElementIndex; }
  int GetCurrentTranslationElementIndex() const;
  double GetRemainingPathDistanceMeters() const;

  // Process-wide configuration, mutex-guarded here where Java relies on a
  // single-threaded robot program.
  static void OverrideRotation(
      std::function<double()> supplier,
      FollowerSession::RotationOverrideBehavior behavior);
  static void ClearRotationOverride();
  static void SetTimestampSupplier(std::function<double()> supplier);
  static void SetPoseLoggingConsumer(
      std::function<void(std::string_view, const wpi::math::Pose2d&)> consumer);
  static void SetTranslationListLoggingConsumer(
      std::function<void(std::string_view,
                         const std::vector<wpi::math::Translation2d>&)>
          consumer);
  static void SetDoubleLoggingConsumer(
      std::function<void(std::string_view, double)> consumer);
  static void SetBooleanLoggingConsumer(
      std::function<void(std::string_view, bool)> consumer);

 private:
  static constexpr int kNoActiveRotationIndex = -1;

  void RequireInactive() const;
  void ConfigureControllers();
  void StopCommandedMotion();
  void ProcessEventTriggers(const wpi::math::Pose2d& currentPose,
                            bool completed);
  void CancelPendingEvents();
  void FailExecution(std::string_view message);
  bool RotationSampleAtEnd() const;

  path::Path m_sourcePath;
  FollowerSession::Config m_config;
  std::function<bool()> m_shouldFlipPathSupplier;
  std::function<bool()> m_shouldMirrorPathSupplier;
  std::function<FollowerSession::EventRun()> m_events;
  std::optional<FollowerSession::EventRun> m_eventExecution;

  TranslationGuidance m_guidance;
  wpi::math::PIDController m_rotationController;

  bool m_initialized{false};
  bool m_active{false};
  bool m_resetPose{false};
  bool m_executed{false};
  bool m_rollingEnd{false};
  bool m_rollingHandoff{false};

  path::PreparedPath::Defaults m_executionDefaults{};
  double m_endTranslationTolerance{};
  double m_endRotationTolerance{};
  std::vector<path::PreparedPath::Element> m_pathElementsWithConstraints;

  int m_rotationElementIndex{kNoActiveRotationIndex};
  int m_eventTriggerElementIndex{0};
  std::optional<TranslationProgress> m_translationProgress;
  std::optional<RotationProgress> m_rotationProgress;
  std::optional<HolonomicController> m_holonomicController;
  std::optional<TankController> m_tankController;

  double m_lastTimestamp{0};
  wpi::math::Pose2d m_pathInitStartPose;
  std::optional<double> m_tankFinalHeading;
  wpi::math::Rotation2d m_currentRotationTargetRad;
  double m_currentRotationTargetInitRad{0};

  int m_logCounter{0};
  std::vector<wpi::math::Translation2d> m_robotTranslations;
  double m_cachedRemainingDistance{0.0};
  std::unordered_set<int> m_firedEventTriggerIndices;
  int m_firedEventTriggerCount{0};

  std::optional<path::DriveDirection> m_directionOverride;
  path::DriveDirection m_direction{path::DriveDirection::kForward};
};

}  // namespace bline::following
