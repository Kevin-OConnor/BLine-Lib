// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <functional>
#include <memory>
#include <string_view>
#include <utility>

#include <wpi/commands2/Command.hpp>
#include <wpi/commands2/CommandHelper.hpp>
#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/Subsystem.hpp>
#include <wpi/math/controller/PIDController.hpp>

#include "bline/following/DriveType.hpp"
#include "bline/following/FollowerSession.hpp"
#include "bline/path/DriveDirection.hpp"
#include "bline/path/Path.hpp"

/**
 * Point-to-point following through WPILib Commands v2.
 *
 * The C++ line of `bline.commands.FollowPathV2`.
 *
 * Upstream's primary adapter is Commands **v3**; `FollowPathV2` is the v2
 * flavour. Only the v2 one is ported here, because WPILib ships a C++ Commands
 * v2 library and the vendordep already depends on it, while Commands v3 has no
 * C++ counterpart to build against.
 *
 * The command is a thin shell: everything that decides motion lives in
 * `bline::following::FollowerSession`, which has no dependency on a command
 * framework at all.
 *
 * ```
 * bline::commands::FollowPathV2::Builder builder{
 *     &driveSubsystem,
 *     bline::following::DriveType::kSwerve,
 *     [this] { return GetPose(); },
 *     [this](const auto& pose) { ResetPose(pose); },
 *     [this] { return GetRobotRelativeSpeeds(); },
 *     [this](const auto& speeds) { DriveRobotRelative(speeds); },
 *     wpi::math::PIDController{5.0, 0.0, 0.0},    // translation
 *     wpi::math::PIDController{3.0, 0.0, 0.0},    // rotation
 *     wpi::math::PIDController{2.0, 0.0, 0.0}};   // cross-track
 * builder.WithDefaultShouldFlip();
 *
 * wpi::cmd::CommandPtr autoCommand = builder.Build(bline::path::Path{"myPath"});
 * ```
 */
namespace bline::commands {

class FollowPathV2
    : public wpi::cmd::CommandHelper<wpi::cmd::Command, FollowPathV2> {
 public:
  /** How a rotation override interacts with BLine's normal constraints. */
  using RotationOverrideBehavior =
      following::FollowerSession::RotationOverrideBehavior;

  /**
   * Holds the robot wiring once and produces a command per path.
   *
   * Mutable and stateful, matching the other lines: a setting configured
   * through a `With...` method persists for every later `Build` call.
   */
  class Builder {
   public:
    Builder(wpi::cmd::Subsystem* driveSubsystem, following::DriveType driveType,
            std::function<wpi::math::Pose2d()> poseSupplier,
            std::function<void(const wpi::math::Pose2d&)> poseResetConsumer,
            std::function<wpi::math::ChassisVelocities()>
                robotRelativeSpeedsSupplier,
            std::function<void(const wpi::math::ChassisVelocities&)>
                robotRelativeSpeedsConsumer,
            wpi::math::PIDController translationController,
            wpi::math::PIDController rotationController,
            wpi::math::PIDController crossTrackController);

    /** Flips the path when the supplier returns true, evaluated per execution. */
    Builder& WithShouldFlip(std::function<bool()> shouldFlip);

    /** Flips for the red alliance; an unknown alliance means unflipped. */
    Builder& WithDefaultShouldFlip();

    /** Builds a command for `path`. Later builder changes do not affect it. */
    wpi::cmd::CommandPtr Build(const path::Path& path);

   private:
    wpi::cmd::Subsystem* m_driveSubsystem;
    following::FollowerSession::Config m_config;
    std::function<bool()> m_shouldFlip;
  };

  // -------------------------------------------------------------------------
  // Process-wide event registry
  // -------------------------------------------------------------------------

  /**
   * Registers a short, non-blocking action for an EventTrigger's `lib_key`.
   *
   * Reached events run on the scheduler's next cycle, outside the follower, so
   * an action that schedules or cancels commands cannot re-enter the tracking
   * loop. Re-registering a key affects future queued events.
   */
  static void RegisterEventTrigger(std::string_view key,
                                   std::function<void()> action);

  /**
   * Registers a command to schedule when the trigger is reached.
   *
   * BLine takes ownership and keeps the command for the life of the process,
   * scheduling the same instance each time. Completing the path does not
   * cancel it; the robot program owns cleanup.
   */
  static void RegisterEventTrigger(std::string_view key,
                                   wpi::cmd::CommandPtr&& command);

  /** Drops queued events without cancelling already scheduled commands. */
  static void ClearPendingEventTriggers();

  /** Forgets every registered event trigger and drops anything queued. */
  static void ClearEventTriggers();

  /** Overrides rotation globally. @see FollowerSession::OverrideRotation */
  static void OverrideRotation(
      std::function<double()> supplier,
      RotationOverrideBehavior behavior =
          RotationOverrideBehavior::kBypassConstraints);
  static void ClearRotationOverride();

  // -------------------------------------------------------------------------
  // Per-command configuration
  // -------------------------------------------------------------------------

  /** Resets the pose to the authored start on every execution. */
  FollowPathV2& WithPoseReset();
  /** Overrides only this command's flip policy. */
  FollowPathV2& WithShouldFlip(std::function<bool()> shouldFlip);
  /** Sets only this command's reflection policy. */
  FollowPathV2& WithShouldMirror(std::function<bool()> shouldMirror);
  /** Overrides this command's tank travel direction. */
  FollowPathV2& WithTankDriveDirection(path::DriveDirection direction);

  int GetCurrentRotationElementIndex() const;
  int GetCurrentTranslationElementIndex() const;
  double GetRemainingPathDistanceMeters() const;

  void Initialize() override;
  void Execute() override;
  bool IsFinished() override;
  void End(bool interrupted) override;

  FollowPathV2(wpi::cmd::Subsystem* driveSubsystem,
               following::FollowerSession follower);

 private:
  following::FollowerSession m_follower;
};

}  // namespace bline::commands
