// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// The follower's surface and its process-wide configuration. The numbers are
// pinned by the golden traces in FollowPathTraceTest.cpp; what is checked here
// is everything around them.

#include <optional>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "BLineTestSupport.hpp"
#include "bline/following/DriveType.hpp"
#include "bline/following/FollowerSession.hpp"
#include "bline/path/Path.hpp"
#include "bline/path/ProjectDefaults.hpp"

using bline::following::DriveType;
using bline::following::FollowerSession;
using bline::path::DefaultGlobalConstraints;
using bline::path::DriveDirection;
using bline::path::EventTrigger;
using bline::path::HandoffMode;
using bline::path::Path;
using bline::path::PathElement;
using bline::path::ProjectDefaults;
using bline::path::TranslationTarget;
using bline::path::Waypoint;
using bline::testsupport::GlobalConstraintsGuard;
using wpi::math::ChassisVelocities;
using wpi::math::Pose2d;
using wpi::math::Rotation2d;

namespace {

constexpr DefaultGlobalConstraints kGlobals{4.0, 4.0, 720.0, 1440.0,
                                            0.05, 2.0, 0.20};

Pose2d PoseOf(double x, double y, double degrees = 0.0) {
  return Pose2d{wpi::units::meter_t{x}, wpi::units::meter_t{y},
                Rotation2d{wpi::units::degree_t{degrees}}};
}

/**
 * A scriptable stand-in for a drivetrain.
 *
 * The pose is set by the test rather than integrated, the same way the golden
 * traces do it: it keeps every tick an independent comparison.
 */
struct ScriptedRobot {
  Pose2d pose = PoseOf(0, 0);
  ChassisVelocities measured;
  ChassisVelocities commanded;
  std::optional<Pose2d> resetTo;
  double timestamp = 0.0;

  FollowerSession::Config Config(DriveType driveType = DriveType::kSwerve) {
    return FollowerSession::Config{
        driveType,
        [this] { return pose; },
        [this](const Pose2d& p) { resetTo = p; },
        [this] { return measured; },
        [this](const ChassisVelocities& speeds) { commanded = speeds; },
        wpi::math::PIDController{5.0, 0.0, 0.0},
        wpi::math::PIDController{5.0, 0.0, 0.0},
        wpi::math::PIDController{2.0, 0.0, 0.0}};
  }
};

/** Records the keys the engine enqueues; dispatch belongs to the adapter. */
struct RecordingEvents {
  std::vector<std::string> fired;
  int cancels = 0;

  FollowerSession::EventRun Run() {
    return FollowerSession::EventRun{
        [this](std::string_view key) { fired.emplace_back(key); },
        [this] { cancels++; }};
  }
};

Path StraightPath() {
  return Path{std::vector<PathElement>{TranslationTarget{0.0, 0.0},
                                       TranslationTarget{2.0, 0.0},
                                       TranslationTarget{4.0, 0.0}},
              std::nullopt, kGlobals};
}

/** Installs the fixture globals and restores whatever was there afterwards. */
struct DefaultsFixture {
  GlobalConstraintsGuard guard;
  DefaultsFixture() {
    Path::SetProjectDefaults(ProjectDefaults{kGlobals, HandoffMode::kRadius});
    FollowerSession::ClearRotationOverride();
    FollowerSession::SetTimestampSupplier(nullptr);
  }
  ~DefaultsFixture() {
    FollowerSession::ClearRotationOverride();
    FollowerSession::SetTimestampSupplier(nullptr);
    FollowerSession::SetDoubleLoggingConsumer(nullptr);
    FollowerSession::SetBooleanLoggingConsumer(nullptr);
  }
};

}  // namespace

TEST_CASE("A session rejects missing robot wiring", "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;

  FollowerSession::Config config = robot.Config();
  config.pose = nullptr;
  REQUIRE_THROWS_AS(
      (FollowerSession{StraightPath(), config, [] { return false; },
                       [] { return FollowerSession::EventRun{}; }}),
      std::invalid_argument);
}

TEST_CASE("A session does not mutate the path it was built from",
          "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;
  RecordingEvents events;
  Path path = StraightPath();

  FollowerSession session{path, robot.Config(), [] { return true; },
                          [&events] { return events.Run(); }};
  session.Initialize();

  // Flipping happens on the prepared snapshot, so the caller's path is
  // untouched and can be followed again next match.
  REQUIRE_FALSE(path.IsFlipped());
  REQUIRE(path.GetTranslations().front().X().value() == 0.0);
}

TEST_CASE("Pose reset uses the authored start and skips when there is none",
          "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;
  robot.pose = PoseOf(9.0, 9.0, 30.0);
  RecordingEvents events;

  Path path = StraightPath();
  FollowerSession session{path, robot.Config(), [] { return false; },
                          [&events] { return events.Run(); }};
  session.WithPoseReset();
  session.Initialize();

  REQUIRE(robot.resetTo.has_value());
  REQUIRE(robot.resetTo->X().value() == 0.0);
  REQUIRE(robot.resetTo->Y().value() == 0.0);
  // A bare translation target authors no heading, so the measured one is kept.
  REQUIRE_THAT(robot.resetTo->Rotation().Degrees().value(),
               Catch::Matchers::WithinAbs(30.0, 1e-9));
}

TEST_CASE("A single destination has no authored start to reset to",
          "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;
  RecordingEvents events;

  // One element: the path says where to go, not where it begins.
  Path path{std::vector<PathElement>{TranslationTarget{4.0, 0.0}},
            std::nullopt, kGlobals};
  FollowerSession session{path, robot.Config(), [] { return false; },
                          [&events] { return events.Run(); }};
  session.WithPoseReset();
  session.Initialize();

  REQUIRE_FALSE(robot.resetTo.has_value());
}

TEST_CASE("A backward direction is rejected for holonomic drivetrains",
          "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;
  RecordingEvents events;
  bline::ClearAlerts();

  Path path = StraightPath();
  FollowerSession session{path, robot.Config(DriveType::kSwerve),
                          [] { return false; },
                          [&events] { return events.Run(); }};
  session.WithTankDriveDirection(DriveDirection::kBackward);
  session.Initialize();

  // Initialization is refused rather than silently driving forward, and the
  // command reports finished so a routine does not stall on it.
  REQUIRE(session.IsFinished());
}

TEST_CASE("An invalid path refuses to initialize and never throws from Execute",
          "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;
  RecordingEvents events;

  // A lone rotation target has no destination.
  Path path{std::vector<PathElement>{
                bline::path::RotationTarget{Rotation2d{}, 0.0}},
            std::nullopt, kGlobals};
  REQUIRE_FALSE(path.IsValid());

  FollowerSession session{path, robot.Config(), [] { return false; },
                          [&events] { return events.Run(); }};
  session.Initialize();
  REQUIRE_NOTHROW(session.Execute());
  REQUIRE(session.IsFinished());
  REQUIRE(robot.commanded.vx.value() == 0.0);
}

TEST_CASE("Events are enqueued once and cancelled on interruption",
          "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;
  RecordingEvents events;
  double timestamp = 0.0;
  FollowerSession::SetTimestampSupplier([&timestamp] { return timestamp; });

  Path path{std::vector<PathElement>{TranslationTarget{0.0, 0.0},
                                     EventTrigger{0.5, "shoot"},
                                     TranslationTarget{4.0, 0.0}},
            std::nullopt, kGlobals};
  FollowerSession session{path, robot.Config(), [] { return false; },
                          [&events] { return events.Run(); }};
  session.Initialize();

  timestamp += 0.02;
  session.Execute();
  REQUIRE(events.fired.empty());

  robot.pose = PoseOf(2.5, 0.0);
  timestamp += 0.02;
  session.Execute();
  REQUIRE(events.fired == std::vector<std::string>{"shoot"});

  // Fires once, not once per tick.
  timestamp += 0.02;
  session.Execute();
  REQUIRE(events.fired.size() == 1);

  session.End(true);
  REQUIRE(events.cancels == 1);
}

TEST_CASE("A bypassing rotation override owns the final omega", "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;
  RecordingEvents events;
  double timestamp = 0.0;
  FollowerSession::SetTimestampSupplier([&timestamp] { return timestamp; });

  Path path = StraightPath();
  FollowerSession session{path, robot.Config(), [] { return false; },
                          [&events] { return events.Run(); }};
  session.Initialize();

  FollowerSession::OverrideRotation(
      [] { return 1.25; },
      FollowerSession::RotationOverrideBehavior::kBypassConstraints);
  timestamp += 0.02;
  session.Execute();

  // Restored after the rate limiter, so it survives untouched.
  REQUIRE_THAT(robot.commanded.omega.value(),
               Catch::Matchers::WithinAbs(1.25, 1e-9));
}

TEST_CASE("A constraint-respecting override is rate limited", "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;
  RecordingEvents events;
  double timestamp = 0.0;
  FollowerSession::SetTimestampSupplier([&timestamp] { return timestamp; });

  Path path = StraightPath();
  FollowerSession session{path, robot.Config(), [] { return false; },
                          [&events] { return events.Run(); }};
  session.Initialize();

  FollowerSession::OverrideRotation(
      [] { return 50.0; },
      FollowerSession::RotationOverrideBehavior::kRespectConstraints);
  timestamp += 0.02;
  session.Execute();

  REQUIRE(robot.commanded.omega.value() > 0.0);
  REQUIRE(robot.commanded.omega.value() < 50.0);
}

TEST_CASE("An empty rotation override supplier is rejected", "[follower]") {
  REQUIRE_THROWS_AS(FollowerSession::OverrideRotation(nullptr),
                    std::invalid_argument);
}

TEST_CASE("The logging hooks receive the documented keys", "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;
  RecordingEvents events;
  double timestamp = 0.0;
  FollowerSession::SetTimestampSupplier([&timestamp] { return timestamp; });

  std::map<std::string, double, std::less<>> doubles;
  std::map<std::string, bool, std::less<>> booleans;
  FollowerSession::SetDoubleLoggingConsumer(
      [&doubles](std::string_view key, double value) {
        doubles[std::string{key}] = value;
      });
  FollowerSession::SetBooleanLoggingConsumer(
      [&booleans](std::string_view key, bool value) {
        booleans[std::string{key}] = value;
      });

  Path path = StraightPath();
  FollowerSession session{path, robot.Config(), [] { return false; },
                          [&events] { return events.Run(); }};
  session.Initialize();
  timestamp += 0.02;
  session.Execute();

  REQUIRE_THAT(doubles.at("FollowPath/dtSeconds"),
               Catch::Matchers::WithinAbs(0.02, 1e-12));
  REQUIRE_THAT(doubles.at("FollowPath/remainingPathDistanceMeters"),
               Catch::Matchers::WithinAbs(4.0, 1e-9));
  // Always logged now: the arc-length rotation model reports interval progress
  // every tick, where the previous follower logged it only when profiling.
  REQUIRE(doubles.contains("FollowPath/segmentProgress"));
  REQUIRE(booleans.contains("FollowPath/translationHandoffOccurred"));
}

TEST_CASE("Remaining distance is zero before initialization", "[follower]") {
  DefaultsFixture fixture;
  ScriptedRobot robot;
  RecordingEvents events;

  Path path = StraightPath();
  FollowerSession session{path, robot.Config(), [] { return false; },
                          [&events] { return events.Run(); }};
  REQUIRE(session.GetRemainingPathDistanceMeters() == 0.0);
}
