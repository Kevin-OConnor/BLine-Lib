// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

#include <wpi/commands2/Command.hpp>
#include <wpi/commands2/CommandHelper.hpp>
#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/Subsystem.hpp>
#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>

#include "bline/Path.hpp"

/**
 * The C++ line of `frc.robot.lib.BLine.FollowPath`.
 *
 * A command that drives the robot along a Path with three PID controllers:
 * translation (commands speed by driving the total remaining path distance to
 * zero), rotation (holonomic heading), and cross-track (deviation from the line
 * between translation targets).
 *
 * Build commands with FollowPath::Builder, which holds the robot-specific
 * configuration once and produces a command per path.
 *
 * ```
 * bline::FollowPath::Builder builder{
 *     &driveSubsystem,
 *     [this] { return GetPose(); },
 *     [this] { return GetRobotRelativeSpeeds(); },
 *     [this](const auto& speeds) { DriveRobotRelative(speeds); },
 *     wpi::math::PIDController{5.0, 0.0, 0.0},    // translation
 *     wpi::math::PIDController{3.0, 0.0, 0.0},    // rotation
 *     wpi::math::PIDController{2.0, 0.0, 0.0}};   // cross-track
 * builder.WithDefaultShouldFlip();
 *
 * wpi::cmd::CommandPtr autoCommand = builder.Build(bline::Path{"myPath"});
 * ```
 *
 * ### Parity notes
 *
 * This is the file CPP_PORT_PLAN.md calls parity-critical, and the port is
 * deliberately literal: the same phase ordering inside `Execute()`, the same
 * epsilons, the same call counts against the supplied callbacks. Where the Java
 * line reads the robot pose three separate times in one tick, so does this one,
 * because a supplier reading a live pose estimator can return different values
 * across those reads.
 *
 * Correspondence is checked by a golden trace rather than by inspection: the
 * Java suite records every per-tick intermediate for a scripted run into
 * `src/test/resources/parity/followpath-*.trace`, and the Catch2 suite replays
 * the same inputs and asserts the same numbers.
 */
namespace bline {

/** How a rotation override interacts with BLine's normal rotation limits. */
enum class RotationOverrideBehavior {
  /**
   * The supplied omega replaces the rotation PID output *before* BLine applies
   * its rotational velocity and acceleration limits.
   */
  kRespectConstraints,
  /**
   * BLine still rate-limits translation, but the supplied omega is restored
   * after limiting, so the caller owns the final rotational command.
   */
  kBypassConstraints
};

/**
 * The path-tracking command, built from a Builder rather than constructed directly.
 *
 * One instance follows one Path. Scheduling requires the drive subsystem the
 * Builder was given, so two BLine paths cannot run at once on the same drivetrain.
 */
class FollowPath : public wpi::cmd::CommandHelper<wpi::cmd::Command, FollowPath> {
 public:
  /**
   * Holds the robot-specific configuration and produces a command per path.
   *
   * Mutable and stateful, matching the Java line: a setting configured through a
   * `With...` method persists for every later `Build` call until changed again.
   */
  class Builder {
   public:
    /**
     * @param driveSubsystem Required by every built command.
     * @param poseSupplier The robot's field-relative pose.
     * @param robotRelativeSpeedsSupplier The robot's current chassis speeds.
     * @param robotRelativeSpeedsConsumer Receives the commanded chassis speeds.
     * @param translationController Drives remaining path distance to zero.
     * @param rotationController Drives holonomic heading to the rotation target.
     * @param crossTrackController Drives deviation from the path line to zero.
     */
    Builder(wpi::cmd::Subsystem* driveSubsystem,
            std::function<wpi::math::Pose2d()> poseSupplier,
            std::function<wpi::math::ChassisVelocities()>
                robotRelativeSpeedsSupplier,
            std::function<void(const wpi::math::ChassisVelocities&)>
                robotRelativeSpeedsConsumer,
            wpi::math::PIDController translationController,
            wpi::math::PIDController rotationController,
            wpi::math::PIDController crossTrackController);

    /** Flips the path to the other alliance when the supplier returns true. */
    Builder& WithShouldFlip(std::function<bool()> shouldFlipPathSupplier);

    /** Flips the path when the driver station reports the red alliance. */
    Builder& WithDefaultShouldFlip();

    /** Mirrors the path across the field width when the supplier returns true. */
    Builder& WithShouldMirror(std::function<bool()> shouldMirrorPathSupplier);

    /**
     * Resets the robot's pose estimate to the path's start pose on initialize.
     *
     * Persists for later `Build` calls; pass a no-op to turn it back off.
     */
    Builder& WithPoseReset(
        std::function<void(const wpi::math::Pose2d&)> poseResetConsumer);

    /**
     * Hands off translation targets on projected segment progress rather than
     * raw distance, which is more robust at speed. Defaults to false.
     */
    Builder& WithTRatioBasedTranslationHandoffs(bool enabled);

    /**
     * Builds a command for `path`.
     *
     * Returns a CommandPtr rather than the concrete type so ownership transfers
     * cleanly into the scheduler and the command groups (CPP_PORT_PLAN.md D4).
     */
    wpi::cmd::CommandPtr Build(const Path& path);

   private:
    wpi::cmd::Subsystem* m_driveSubsystem;
    std::function<wpi::math::Pose2d()> m_poseSupplier;
    std::function<wpi::math::ChassisVelocities()> m_robotRelativeSpeedsSupplier;
    std::function<void(const wpi::math::ChassisVelocities&)>
        m_robotRelativeSpeedsConsumer;
    wpi::math::PIDController m_translationController;
    wpi::math::PIDController m_rotationController;
    wpi::math::PIDController m_crossTrackController;

    std::function<bool()> m_shouldFlipPathSupplier = [] { return false; };
    std::function<bool()> m_shouldMirrorPathSupplier = [] { return false; };
    std::function<void(const wpi::math::Pose2d&)> m_poseResetConsumer =
        [](const wpi::math::Pose2d&) {};
    bool m_useTRatioBasedTranslationHandoffs = false;
  };

  // -------------------------------------------------------------------------
  // Process-wide configuration
  //
  // Every one of these is a process-global in the Java line too. They are
  // mutex-guarded here (CPP_PORT_PLAN.md D3) because C++ offers none of the
  // accidental safety a single-threaded robot program gets in Java.
  // -------------------------------------------------------------------------

  /**
   * Registers an action for the `lib_key` of an EventTrigger in a path.
   *
   * The action runs inline from `Execute()` when the trigger's `tRatio` is
   * reached, so it must be quick and must not block.
   */
  static void RegisterEventTrigger(std::string_view key,
                                   std::function<void()> action);

  /**
   * Registers a command to schedule when the trigger is reached.
   *
   * BLine takes ownership and keeps the command for the life of the process,
   * scheduling the same instance each time the trigger fires. That is the
   * ownership decision CPP_PORT_PLAN.md §6 leaves open: Java holds a bare
   * `Command` reference and schedules it repeatedly, which only works because a
   * garbage collector keeps it alive.
   *
   * The command is not proxied and is not cancelled when the path ends.
   */
  static void RegisterEventTrigger(std::string_view key,
                                   wpi::cmd::CommandPtr&& command);

  /** Forgets every registered event trigger. */
  static void ClearEventTriggers();

  /**
   * Overrides the rotational output of every FollowPath command.
   *
   * The supplier is called once per `Execute()` and returns omega in radians per
   * second.
   */
  static void OverrideRotation(
      std::function<double()> supplier,
      RotationOverrideBehavior behavior =
          RotationOverrideBehavior::kBypassConstraints);

  /** Restores normal path rotation control. */
  static void ClearRotationOverride();

  /** Logging hook for poses. Pass an empty function to disable. */
  static void SetPoseLoggingConsumer(
      std::function<void(std::string_view, const wpi::math::Pose2d&)> consumer);

  /** Logging hook for translation lists. Pass an empty function to disable. */
  static void SetTranslationListLoggingConsumer(
      std::function<void(std::string_view,
                         const std::vector<wpi::math::Translation2d>&)>
          consumer);

  /** Logging hook for numeric values. Pass an empty function to disable. */
  static void SetDoubleLoggingConsumer(
      std::function<void(std::string_view, double)> consumer);

  /** Logging hook for boolean values. Pass an empty function to disable. */
  static void SetBooleanLoggingConsumer(
      std::function<void(std::string_view, bool)> consumer);

  /**
   * Replaces the time source used to compute loop `dt`.
   *
   * Passing an empty function restores `wpi::Timer::GetTimestamp`. This exists
   * so a test can drive the command deterministically without HAL timing, which
   * is what makes the golden-trace harness possible.
   */
  static void SetTimestampSupplier(std::function<double()> supplier);

  // -------------------------------------------------------------------------
  // Command
  // -------------------------------------------------------------------------

  /** Resolves the path against the current flip/mirror state and starts tracking. */
  void Initialize() override;
  /** Advances one control tick and writes the commanded chassis speeds. */
  void Execute() override;
  /** True once the final element is within the end tolerances. */
  bool IsFinished() override;
  /** Commands zero speeds, whether the path finished or was interrupted. */
  void End(bool interrupted) override;

  /**
   * The rotation target currently being tracked, or -1 when none remains.
   *
   * Indices count waypoint halves and standalone targets together, over the
   * expanded element list.
   */
  int GetCurrentRotationElementIndex() const { return m_rotationElementIndex; }

  /** The translation target currently being tracked. @see GetCurrentRotationElementIndex */
  int GetCurrentTranslationElementIndex() const {
    return m_translationElementIndex;
  }

  /**
   * Remaining path distance in meters, on the same basis the translation
   * controller uses. Zero when the command is not in a valid traversal state.
   */
  double GetRemainingPathDistanceMeters() const;

 private:
  FollowPath(const Path& path, wpi::cmd::Subsystem* driveSubsystem,
             std::function<wpi::math::Pose2d()> poseSupplier,
             std::function<wpi::math::ChassisVelocities()>
                 robotRelativeSpeedsSupplier,
             std::function<void(const wpi::math::ChassisVelocities&)>
                 robotRelativeSpeedsConsumer,
             std::function<bool()> shouldFlipPathSupplier,
             std::function<bool()> shouldMirrorPathSupplier,
             std::function<void(const wpi::math::Pose2d&)> poseResetConsumer,
             bool useTRatioBasedTranslationHandoffs,
             wpi::math::PIDController translationController,
             wpi::math::PIDController rotationController,
             wpi::math::PIDController crossTrackController);

  /** The tracked translation segment and the robot's progress along it. */
  struct TranslationSegmentState {
    int startTranslationIndex;
    int endTranslationIndex;
    wpi::math::Translation2d startTranslation;
    wpi::math::Translation2d endTranslation;
    double segmentLength;
    double segmentProgress;

    bool IsDegenerate() const;
  };

  /** The translation segment a rotation target belongs to. */
  struct RotationSegmentBounds {
    int startTranslationIndex;
    int endTranslationIndex;
    wpi::math::Translation2d startTranslation;
    wpi::math::Translation2d endTranslation;
  };

  /** This cycle's rotation target, and the most recently completed one. */
  struct RotationSelection {
    int activeRotationIndex;
    int previousRotationIndex;
  };

  void ConfigureControllers();
  void StopCommandedMotion();

  bool IsTranslationTargetAt(int index) const;
  bool IsRotationTargetAt(int index) const;
  int FindNextTranslationTargetIndex(int startIndex) const;
  int FindPreviousTranslationTargetIndex(int startIndex) const;
  wpi::math::Translation2d GetTranslationAtIndex(int translationIndex) const;

  void AdvanceTranslationTargets(const wpi::math::Pose2d& currentPose);
  bool ShouldHandoffTranslationTarget(
      const wpi::math::Pose2d& currentPose,
      const TranslationTarget& currentTranslationTarget,
      const TranslationSegmentState& currentSegment, double handoffRadius) const;
  TranslationSegmentState GetCurrentTranslationSegmentState(
      const wpi::math::Pose2d& currentPose) const;

  RotationSelection SelectRotationTarget(
      const TranslationSegmentState& currentSegment) const;
  double GetMaxTRatioOnSegment(int segmentEndTranslationIndex) const;
  std::optional<RotationSegmentBounds> GetRotationSegmentBounds(
      int rotationIndex) const;
  wpi::math::Translation2d CalculateRotationTargetTranslation(int index) const;

  double CalculateRemainingPathDistance() const;
  double CalculateCrossTrackError() const;
  wpi::math::Translation2d GetCurrentTranslationSegmentStart() const;

  void ProcessEventTriggers(const wpi::math::Pose2d& currentPose);
  bool IsEventTriggerTRatioReached(int eventIndex,
                                   const wpi::math::Pose2d& currentPose) const;
  bool IsEventTriggerPreviousSegment(int eventIndex) const;
  bool IsEventTriggerNextSegment(int eventIndex) const;

  wpi::math::PIDController m_translationController;
  wpi::math::PIDController m_rotationController;
  wpi::math::PIDController m_crossTrackController;

  Path m_path;
  std::function<wpi::math::Pose2d()> m_poseSupplier;
  std::function<wpi::math::ChassisVelocities()> m_robotRelativeSpeedsSupplier;
  std::function<void(const wpi::math::ChassisVelocities&)>
      m_robotRelativeSpeedsConsumer;
  std::function<bool()> m_shouldFlipPathSupplier;
  std::function<bool()> m_shouldMirrorPathSupplier;
  std::function<void(const wpi::math::Pose2d&)> m_poseResetConsumer;
  bool m_useTRatioBasedTranslationHandoffs;

  /** Sentinel for "no active rotation target selected". */
  static constexpr int kNoActiveRotationIndex = -1;

  int m_rotationElementIndex = kNoActiveRotationIndex;
  int m_translationElementIndex = 0;
  int m_eventTriggerElementIndex = 0;

  wpi::math::ChassisVelocities m_lastSpeeds;
  double m_lastTimestamp = 0.0;
  wpi::math::Pose2d m_pathInitStartPose;
  double m_previousRotationElementTargetRad = 0.0;
  int m_previousRotationElementIndex = 0;
  wpi::math::Rotation2d m_currentRotationTargetRad;
  double m_currentRotationTargetInitRad = 0.0;
  std::vector<ConstrainedPathElement> m_pathElementsWithConstraints;

  int m_logCounter = 0;
  std::vector<wpi::math::Translation2d> m_robotTranslations;
  double m_cachedRemainingDistance = 0.0;
  std::unordered_set<int> m_firedEventTriggerIndices;
  int m_firedEventTriggerCount = 0;
};

}  // namespace bline
