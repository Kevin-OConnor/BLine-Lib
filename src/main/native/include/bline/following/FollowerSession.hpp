// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <functional>
#include <memory>
#include <string_view>
#include <vector>

#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>

#include "bline/following/DriveType.hpp"
#include "bline/path/DriveDirection.hpp"
#include "bline/path/Path.hpp"

/**
 * The whole tracking engine, with no dependency on a command framework.
 *
 * The C++ line of `bline.following.FollowerSession`. Upstream split this away
 * from the command adapters, and that split is what makes the rest of the
 * library portable: `bline::commands::FollowPathV2` is a thin shell over one of
 * these, and the Python line wraps this type directly rather than
 * re-implementing the loop.
 *
 * Robot code should normally use FollowPathV2 rather than driving a session by
 * hand. Driving it by hand is supported, and is what the parity harness does:
 * call Initialize, then Execute and IsFinished once per loop, then End.
 */
namespace bline::following {

class Follower;

class FollowerSession {
 public:
  /**
   * One execution's reached events.
   *
   * The engine only *enqueues* keys; dispatching them, and owning whatever they
   * schedule, belongs to the adapter. Two `std::function`s rather than an
   * abstract base class, because that is far easier to supply from Python and
   * the interface has no state of its own.
   */
  struct EventRun {
    std::function<void(std::string_view)> enqueue;
    std::function<void()> cancel;
  };

  /** How a rotation override interacts with BLine's normal constraints. */
  enum class RotationOverrideBehavior {
    kRespectConstraints,
    kBypassConstraints
  };

  /**
   * The robot wiring.
   *
   * The three PID controllers are held by value, where the Java line holds
   * references to the caller's. Tuning still carries over, because the copy is
   * taken when the session is built, and accumulated state is reset at every
   * Initialize. It also removes the hazard Java has to check for by hand: two
   * roles cannot accidentally share one controller.
   */
  struct Config {
    DriveType driveType{DriveType::kSwerve};
    std::function<wpi::math::Pose2d()> pose;
    std::function<void(const wpi::math::Pose2d&)> resetPose;
    std::function<wpi::math::ChassisVelocities()> measuredVelocity;
    std::function<void(const wpi::math::ChassisVelocities&)> output;
    wpi::math::PIDController translation{0, 0, 0};
    wpi::math::PIDController rotation{0, 0, 0};
    wpi::math::PIDController crossTrack{0, 0, 0};
  };

  /**
   * @throws std::invalid_argument if any callback in `config` is empty.
   */
  FollowerSession(const path::Path& path, Config config,
                  std::function<bool()> shouldFlip,
                  std::function<EventRun()> events);

  FollowerSession(FollowerSession&&) noexcept;
  FollowerSession& operator=(FollowerSession&&) noexcept;
  ~FollowerSession();

  /** Resets the robot's pose to the authored start when the path has one. */
  void WithPoseReset();
  /** Overrides which end of a tank robot leads. */
  void WithTankDriveDirection(path::DriveDirection direction);
  /** Flips the path to the other alliance when the supplier returns true. */
  void WithShouldFlip(std::function<bool()> shouldFlip);
  /** Mirrors the path across the field width when the supplier returns true. */
  void WithShouldMirror(std::function<bool()> shouldMirror);

  void Initialize();
  void Execute();
  bool IsFinished();
  void End(bool interrupted);

  int GetCurrentTranslationElementIndex() const;
  int GetCurrentRotationElementIndex() const;
  double GetRemainingPathDistanceMeters() const;

  /** Whether the driver station reports the red alliance. */
  static bool RedAlliance();

  /**
   * Overrides the rotational output of every running follower.
   *
   * @throws std::invalid_argument if `supplier` is empty.
   */
  static void OverrideRotation(
      std::function<double()> supplier,
      RotationOverrideBehavior behavior =
          RotationOverrideBehavior::kBypassConstraints);
  static void ClearRotationOverride();

  /**
   * Replaces the time source used to compute loop `dt`.
   *
   * An empty function restores `wpi::Timer::GetTimestamp`. This is what lets
   * the golden-trace harness drive the engine deterministically with no HAL.
   */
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
  std::unique_ptr<Follower> m_follower;
};

}  // namespace bline::following
