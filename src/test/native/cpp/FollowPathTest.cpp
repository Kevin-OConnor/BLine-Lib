// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// The C++ line of src/test/java/frc/robot/lib/BLine/FollowPathTest.java.
//
// These carry the structural assertions -- which cursor advanced, which target
// was selected, which event fired, what the command did at a boundary. The
// numerical correspondence between the two lines is carried by the golden traces
// in FollowPathTraceTest.cpp instead, because no reasonable number of
// hand-written assertions would pin 1,500 lines of interacting state.

#include <cmath>
#include <map>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "BLineTestSupport.hpp"
#include "bline/FlippingUtil.hpp"
#include "bline/FollowPath.hpp"
#include "bline/Path.hpp"

using namespace wpi::units::literals;  // NOLINT(build/namespaces)

using bline::DefaultGlobalConstraints;
using bline::EventTrigger;
using bline::FollowPath;
using bline::Path;
using bline::PathConstraints;
using bline::PathElement;
using bline::RotationOverrideBehavior;
using bline::RotationTarget;
using bline::TranslationTarget;
using bline::Waypoint;
using bline::testsupport::FieldConfigGuard;
using bline::testsupport::GlobalConstraintsGuard;
using wpi::math::ChassisVelocities;
using wpi::math::Pose2d;
using wpi::math::Rotation2d;
using wpi::math::Translation2d;

namespace {

const DefaultGlobalConstraints kTestGlobalConstraints{4.0,  4.0, 720.0, 1440.0,
                                                      0.05, 2.0, 0.20};

void RequireNear(double expected, double actual, double tolerance = 1e-9) {
  REQUIRE_THAT(actual, Catch::Matchers::WithinAbs(expected, tolerance));
}

double ToRadians(double degrees) {
  return degrees * std::numbers::pi / 180.0;
}

Pose2d MakePose(double x, double y, double degrees) {
  return Pose2d{wpi::units::meter_t{x}, wpi::units::meter_t{y},
                Rotation2d{wpi::units::degree_t{degrees}}};
}

/**
 * The scripted robot the Java suite calls MutableRobot, plus the logging capture
 * and command ownership the C++ side needs.
 *
 * Resets every process-global FollowPath setting on construction and destruction,
 * because Catch2 runs the whole suite in one process and these tests set
 * timestamp suppliers, logging consumers, rotation overrides and event triggers.
 */
class Harness {
 public:
  explicit Harness(const Pose2d& pose) : m_pose{pose} {
    Path::SetDefaultGlobalConstraints(kTestGlobalConstraints);
    FollowPath::ClearRotationOverride();
    FollowPath::ClearEventTriggers();
    FollowPath::SetDoubleLoggingConsumer(
        [this](std::string_view key, double value) {
          m_doubleLogs[std::string{key}] = value;
        });
    FollowPath::SetBooleanLoggingConsumer(
        [this](std::string_view key, bool value) {
          m_booleanLogs[std::string{key}] = value;
        });
    FollowPath::SetPoseLoggingConsumer(
        [this](std::string_view key, const Pose2d& value) {
          m_poseLogs.insert_or_assign(std::string{key}, value);
        });
    FollowPath::SetTranslationListLoggingConsumer(
        [this](std::string_view key, const std::vector<Translation2d>& value) {
          m_translationListLogs[std::string{key}] = value;
        });
    FollowPath::SetTimestampSupplier([this] { return m_timestamp; });
  }

  ~Harness() {
    FollowPath::SetTimestampSupplier(nullptr);
    FollowPath::SetDoubleLoggingConsumer(nullptr);
    FollowPath::SetBooleanLoggingConsumer(nullptr);
    FollowPath::SetPoseLoggingConsumer(nullptr);
    FollowPath::SetTranslationListLoggingConsumer(nullptr);
    FollowPath::ClearRotationOverride();
    FollowPath::ClearEventTriggers();
  }

  Harness(const Harness&) = delete;
  Harness& operator=(const Harness&) = delete;
  Harness(Harness&&) = delete;
  Harness& operator=(Harness&&) = delete;

  void SetPose(const Pose2d& pose) { m_pose = pose; }
  const Pose2d& GetPose() const { return m_pose; }

  void SetSpeeds(const ChassisVelocities& speeds) { m_speeds = speeds; }
  const ChassisVelocities& GetSpeeds() const { return m_speeds; }

  /** Builds a command, keeping ownership here so the raw pointer stays valid. */
  FollowPath* Build(const Path& path, bool tRatioHandoffs = false,
                    std::function<bool()> shouldFlip = nullptr,
                    std::function<bool()> shouldMirror = nullptr,
                    double crossTrackP = 0.0) {
    FollowPath::Builder builder{
        nullptr,
        [this] { return m_pose; },
        [this] { return m_speeds; },
        [this](const ChassisVelocities& speeds) { m_speeds = speeds; },
        wpi::math::PIDController{5.0, 0.0, 0.0},
        wpi::math::PIDController{5.0, 0.0, 0.0},
        wpi::math::PIDController{crossTrackP, 0.0, 0.0}};
    builder.WithTRatioBasedTranslationHandoffs(tRatioHandoffs);
    if (shouldFlip) {
      builder.WithShouldFlip(std::move(shouldFlip));
    }
    if (shouldMirror) {
      builder.WithShouldMirror(std::move(shouldMirror));
    }
    m_commands.push_back(builder.Build(path));
    // Safe: Builder::Build always produces a FollowPath. The downcast is here
    // rather than in the library because the index getters are FollowPath's, and
    // CommandPtr deliberately hands back the base type.
    return static_cast<FollowPath*>(m_commands.back().get());
  }

  /** One scheduler tick: advance time, then execute. */
  void RunExecute(FollowPath* command) {
    m_timestamp += 0.02;
    m_doubleLogs.clear();
    m_booleanLogs.clear();
    command->Execute();
  }

  double Logged(const std::string& key) const {
    auto it = m_doubleLogs.find(key);
    INFO("double log: " << key);
    REQUIRE(it != m_doubleLogs.end());
    return it->second;
  }

  bool LoggedFlag(const std::string& key) const {
    auto it = m_booleanLogs.find(key);
    INFO("boolean log: " << key);
    REQUIRE(it != m_booleanLogs.end());
    return it->second;
  }

  bool HasPoseLog(const std::string& key) const {
    return m_poseLogs.contains(key);
  }

  Pose2d PoseLog(const std::string& key) const {
    auto it = m_poseLogs.find(key);
    INFO("pose log: " << key);
    REQUIRE(it != m_poseLogs.end());
    return it->second;
  }

  const std::vector<Translation2d>& TranslationListLog(
      const std::string& key) const {
    auto it = m_translationListLogs.find(key);
    INFO("translation list log: " << key);
    REQUIRE(it != m_translationListLogs.end());
    return it->second;
  }

  bool SpeedsNearZero(double epsilon = 1e-9) const {
    return std::abs(m_speeds.vx.value()) <= epsilon &&
           std::abs(m_speeds.vy.value()) <= epsilon &&
           std::abs(m_speeds.omega.value()) <= epsilon;
  }

 private:
  Pose2d m_pose;
  ChassisVelocities m_speeds;
  double m_timestamp = 0.0;
  std::map<std::string, double> m_doubleLogs;
  std::map<std::string, bool> m_booleanLogs;
  std::map<std::string, Pose2d> m_poseLogs;
  std::map<std::string, std::vector<Translation2d>> m_translationListLogs;
  std::vector<wpi::cmd::CommandPtr> m_commands;
};

Path MakePath(std::vector<PathElement> elements) {
  return Path{std::move(elements), std::nullopt, kTestGlobalConstraints};
}

Path MakePath(PathConstraints constraints, std::vector<PathElement> elements) {
  return Path{std::move(elements), std::move(constraints),
              kTestGlobalConstraints};
}

/** The Java suite's createDegenerateRotationPath. */
Path DegenerateRotationPath(double targetDegrees) {
  return MakePath({TranslationTarget{0.0, 0.0},
                   RotationTarget{Rotation2d{wpi::units::degree_t{targetDegrees}},
                                  1.0},
                   TranslationTarget{0.0, 0.0}});
}

}  // namespace

// --- Rotation selection ----------------------------------------------------

TEST_CASE("Rotation looks ahead when the current segment has no targets",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0},
                        RotationTarget{Rotation2d{90_deg}, 0.5},
                        TranslationTarget{2.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE(command->GetCurrentTranslationElementIndex() == 1);
  REQUIRE(command->GetCurrentRotationElementIndex() == 2);
}

TEST_CASE("Rotation looks ahead across multiple segments", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0},
                        TranslationTarget{2.0, 0.0},
                        RotationTarget{Rotation2d{180_deg}, 0.5},
                        TranslationTarget{3.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE(command->GetCurrentTranslationElementIndex() == 1);
  REQUIRE(command->GetCurrentRotationElementIndex() == 3);
}

TEST_CASE("A zero-length segment uses the highest t_ratio rotation",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{0.0, 0.0},
                        RotationTarget{Rotation2d{30_deg}, 0.2},
                        RotationTarget{Rotation2d{120_deg}, 0.9},
                        TranslationTarget{0.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE(command->GetCurrentTranslationElementIndex() == 3);
  REQUIRE(command->GetCurrentRotationElementIndex() == 2);
  REQUIRE_FALSE(command->IsFinished());

  robot.SetPose(MakePose(0.0, 0.0, 120.0));
  robot.RunExecute(command);
  REQUIRE(command->IsFinished());
}

TEST_CASE("The rotation index drops to none after the last target",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{0.0, 0.0},
                        RotationTarget{Rotation2d{90_deg}, 0.5},
                        TranslationTarget{1.0, 0.0},
                        TranslationTarget{2.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);
  REQUIRE(command->GetCurrentRotationElementIndex() == 1);

  robot.SetPose(MakePose(1.0, 0.0, 90.0));
  robot.RunExecute(command);
  REQUIRE(command->GetCurrentRotationElementIndex() == -1);
  REQUIRE_FALSE(command->IsFinished());

  robot.SetPose(MakePose(2.0, 0.0, 90.0));
  robot.RunExecute(command);
  REQUIRE(command->IsFinished());
}

// --- Completion ------------------------------------------------------------

TEST_CASE("A multi-waypoint path finishes normally", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({Waypoint{MakePose(0.0, 0.0, 0.0)},
                        Waypoint{MakePose(1.0, 0.0, 45.0)},
                        Waypoint{MakePose(2.0, 1.0, 90.0)}});
  FollowPath* command = robot.Build(path);
  command->Initialize();

  robot.RunExecute(command);
  robot.SetPose(MakePose(1.0, 0.0, 45.0));
  robot.RunExecute(command);
  robot.SetPose(MakePose(2.0, 1.0, 90.0));
  robot.RunExecute(command);
  robot.RunExecute(command);

  REQUIRE(command->IsFinished());
}

TEST_CASE("A single translation target path finishes", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(1.0, 2.0, 15.0)};

  Path path = MakePath({TranslationTarget{1.0, 2.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE(command->GetCurrentTranslationElementIndex() == 0);
  REQUIRE(command->IsFinished());
}

TEST_CASE("A single waypoint path finishes", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(1.0, 2.0, 90.0)};

  Path path = MakePath({Waypoint{MakePose(1.0, 2.0, 90.0)}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE(command->GetCurrentTranslationElementIndex() == 0);
  REQUIRE(command->IsFinished());
}

TEST_CASE("Both translation and rotation must be satisfied to finish",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(1.0, 2.0, 0.0)};

  Path path = MakePath({Waypoint{MakePose(1.0, 2.0, 90.0)}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);
  REQUIRE_FALSE(command->IsFinished());

  robot.SetPose(MakePose(1.0, 2.0, 90.0));
  robot.RunExecute(command);
  REQUIRE(command->IsFinished());
}

TEST_CASE("Translation error alone prevents finishing", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({Waypoint{MakePose(2.0, 0.0, 0.0)}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE_FALSE(command->IsFinished());
}

// --- Handoffs ---------------------------------------------------------------

TEST_CASE("A t_ratio handoff advances from inside the current radius",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path =
      MakePath({TranslationTarget{0.0005, 0.0}, TranslationTarget{1.0, 0.0}});
  FollowPath* command = robot.Build(path, /*tRatioHandoffs=*/true);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE(command->GetCurrentTranslationElementIndex() == 1);
}

TEST_CASE("A radius handoff needs real distance to the target", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{0.0, 0.0, 0.20},
                        TranslationTarget{10.0, 0.0, 0.20},
                        TranslationTarget{20.0, 0.0, 0.20}});
  FollowPath* command = robot.Build(path, /*tRatioHandoffs=*/false);
  command->Initialize();

  robot.RunExecute(command);
  REQUIRE(command->GetCurrentTranslationElementIndex() == 1);

  // Nearly there in projected progress, but well off to the side.
  robot.SetPose(MakePose(9.9, 5.0, 0.0));
  robot.RunExecute(command);
  REQUIRE(command->GetCurrentTranslationElementIndex() == 1);
}

TEST_CASE("A t_ratio handoff uses projected segment progress", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{0.0, 0.0, 0.20},
                        TranslationTarget{10.0, 0.0, 0.20},
                        TranslationTarget{20.0, 0.0, 0.20}});
  FollowPath* command = robot.Build(path, /*tRatioHandoffs=*/true);
  command->Initialize();

  robot.RunExecute(command);
  REQUIRE(command->GetCurrentTranslationElementIndex() == 1);

  // The same pose the radius test rejects: this mode accepts it.
  robot.SetPose(MakePose(9.9, 5.0, 0.0));
  robot.RunExecute(command);
  REQUIRE(command->GetCurrentTranslationElementIndex() == 2);
}

// --- Remaining distance -----------------------------------------------------

TEST_CASE("Remaining distance is zero before initialization", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0}});
  FollowPath* command = robot.Build(path);

  RequireNear(0.0, command->GetRemainingPathDistanceMeters());
}

TEST_CASE("Remaining distance shrinks as the robot progresses", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0},
                        TranslationTarget{2.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();

  robot.RunExecute(command);
  double first = command->GetRemainingPathDistanceMeters();

  robot.SetPose(MakePose(1.0, 0.0, 0.0));
  robot.RunExecute(command);
  double second = command->GetRemainingPathDistanceMeters();

  robot.SetPose(MakePose(2.0, 0.0, 0.0));
  robot.RunExecute(command);
  double last = command->GetRemainingPathDistanceMeters();

  REQUIRE(first > second);
  REQUIRE(second > last);
  RequireNear(0.0, last, 1e-6);
}

TEST_CASE("Remaining distance is zero for an invalid path", "[followpath]") {
  GlobalConstraintsGuard guard;
  bline::testsupport::AlertCapture alerts;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path invalid = MakePath({RotationTarget{Rotation2d{45_deg}, 0.5}});
  FollowPath* command = robot.Build(invalid);
  command->Initialize();

  RequireNear(0.0, command->GetRemainingPathDistanceMeters());
}

// --- Logging ---------------------------------------------------------------

TEST_CASE("The rotation target pose log carries the target heading",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{0.0, 0.0},
                        RotationTarget{Rotation2d{90_deg}, 0.5},
                        TranslationTarget{2.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE(robot.HasPoseLog("FollowPath/rotationTargetPose"));
  RequireNear(90.0,
              robot.PoseLog("FollowPath/rotationTargetPose").Rotation().Degrees().value());
  // The old key is gone and must stay gone.
  REQUIRE_FALSE(robot.HasPoseLog("FollowPath/calculateRotationTargetTranslation"));
}

// --- Minimum velocity baselines ---------------------------------------------

TEST_CASE("A translation minimum raises the output outside tolerance",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath(PathConstraints{}
                           .SetMaxVelocityMetersPerSec(2.0)
                           .SetMinVelocityMetersPerSec(1.25)
                           .SetMaxAccelerationMetersPerSec2(1000.0)
                           .SetEndTranslationToleranceMeters(0.01),
                       {TranslationTarget{0.10, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE(robot.Logged("FollowPath/rawTranslationControllerOutput") < 1.25);
  RequireNear(1.25, robot.Logged("FollowPath/translationControllerOutput"));
  REQUIRE(robot.LoggedFlag("FollowPath/translationMinimumApplied"));
}

TEST_CASE("A translation minimum turns off inside tolerance", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath(PathConstraints{}
                           .SetMaxVelocityMetersPerSec(2.0)
                           .SetMinVelocityMetersPerSec(1.25),
                       {TranslationTarget{0.02, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  RequireNear(robot.Logged("FollowPath/clampedTranslationControllerOutput"),
              robot.Logged("FollowPath/translationControllerOutput"));
  REQUIRE_FALSE(robot.LoggedFlag("FollowPath/translationMinimumApplied"));
}

TEST_CASE("A rotation minimum raises the output outside tolerance",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath(PathConstraints{}
                           .SetMaxVelocityDegPerSec(180.0)
                           .SetMinVelocityDegPerSec(60.0)
                           .SetMaxAccelerationDegPerSec2(10000.0)
                           .SetEndRotationToleranceDeg(0.5),
                       {TranslationTarget{0.0, 0.0},
                        RotationTarget{Rotation2d{5_deg}, 0.5, false},
                        TranslationTarget{1.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE(robot.Logged("FollowPath/rawRotationControllerOutput") <
          ToRadians(60.0));
  RequireNear(ToRadians(60.0), robot.Logged("FollowPath/rotationControllerOutput"));
  REQUIRE(robot.LoggedFlag("FollowPath/rotationMinimumApplied"));
}

TEST_CASE("A rotation minimum turns off inside tolerance", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 4.8)};

  Path path = MakePath(PathConstraints{}
                           .SetMaxVelocityDegPerSec(180.0)
                           .SetMinVelocityDegPerSec(60.0),
                       {TranslationTarget{0.0, 0.0},
                        RotationTarget{Rotation2d{5_deg}, 0.5, false},
                        TranslationTarget{1.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  RequireNear(robot.Logged("FollowPath/clampedRotationControllerOutput"),
              robot.Logged("FollowPath/rotationControllerOutput"));
  REQUIRE_FALSE(robot.LoggedFlag("FollowPath/rotationMinimumApplied"));
}

// --- Event triggers ---------------------------------------------------------

TEST_CASE("Event triggers fire once, in path order, as progress advances",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  std::vector<std::string> fired;
  FollowPath::RegisterEventTrigger("event-order-a",
                                   [&fired] { fired.push_back("A"); });
  FollowPath::RegisterEventTrigger("event-order-b",
                                   [&fired] { fired.push_back("B"); });

  Path path = MakePath({TranslationTarget{0.0, 0.0},
                        EventTrigger{0.2, "event-order-a"},
                        EventTrigger{0.7, "event-order-b"},
                        TranslationTarget{10.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();

  robot.RunExecute(command);
  REQUIRE(fired.empty());

  robot.SetPose(MakePose(3.0, 0.0, 0.0));
  robot.RunExecute(command);
  REQUIRE(fired == std::vector<std::string>{"A"});

  robot.SetPose(MakePose(8.0, 0.0, 0.0));
  robot.RunExecute(command);
  REQUIRE(fired == std::vector<std::string>{"A", "B"});

  robot.SetPose(MakePose(9.5, 0.0, 0.0));
  robot.RunExecute(command);
  REQUIRE(fired == std::vector<std::string>{"A", "B"});
}

TEST_CASE("An event on a degenerate segment fires immediately and once",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  int fireCount = 0;
  FollowPath::RegisterEventTrigger("event-degenerate",
                                   [&fireCount] { fireCount++; });

  Path path = MakePath({TranslationTarget{0.0, 0.0},
                        EventTrigger{0.5, "event-degenerate"},
                        TranslationTarget{0.0, 0.0},
                        TranslationTarget{1.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();

  robot.RunExecute(command);
  REQUIRE(fireCount == 1);

  robot.RunExecute(command);
  REQUIRE(fireCount == 1);
}

TEST_CASE("An event on a future segment does not fire early", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  int fireCount = 0;
  FollowPath::RegisterEventTrigger("event-future", [&fireCount] { fireCount++; });

  Path path = MakePath({TranslationTarget{0.0, 0.0}, TranslationTarget{1.0, 0.0},
                        EventTrigger{0.1, "event-future"},
                        TranslationTarget{2.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();

  robot.RunExecute(command);
  robot.SetPose(MakePose(0.6, 0.0, 0.0));
  robot.RunExecute(command);
  REQUIRE(fireCount == 0);

  robot.SetPose(MakePose(1.2, 0.0, 0.0));
  robot.RunExecute(command);
  REQUIRE(fireCount == 1);
}

// --- Failure and shutdown ---------------------------------------------------

TEST_CASE("An invalid path finishes immediately and commands zero",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  bline::testsupport::AlertCapture alerts;
  Harness robot{MakePose(0.0, 0.0, 0.0)};
  robot.SetSpeeds(ChassisVelocities{1.5_mps, -0.3_mps, 0.7_rad_per_s});

  Path invalid = MakePath({RotationTarget{Rotation2d{30_deg}, 0.5}});
  FollowPath* command = robot.Build(invalid);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE(command->IsFinished());
  REQUIRE(robot.SpeedsNearZero());
}

TEST_CASE("End stops commanded motion", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{3.0, 0.0}});
  FollowPath* command = robot.Build(path);
  command->Initialize();
  robot.RunExecute(command);

  REQUIRE_FALSE(robot.SpeedsNearZero());
  command->End(false);
  REQUIRE(robot.SpeedsNearZero());
}

// --- Rotation override ------------------------------------------------------

TEST_CASE("A null rotation override supplier is rejected", "[followpath]") {
  // Java also rejects a null behavior. C++ takes an enum by value, so that half
  // of the Java test has no counterpart: there is no null to pass.
  REQUIRE_THROWS_AS(FollowPath::OverrideRotation(nullptr), std::invalid_argument);
}

TEST_CASE("Normal rotation runs when no override is active", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  FollowPath* command = robot.Build(DegenerateRotationPath(1.0));
  command->Initialize();
  robot.RunExecute(command);

  double expectedOmega = 5.0 * ToRadians(1.0);
  RequireNear(expectedOmega, robot.GetSpeeds().omega.value());
  RequireNear(expectedOmega, robot.Logged("FollowPath/rotationPidOutputRadPerSec"));
  RequireNear(expectedOmega, robot.Logged("FollowPath/rotationControllerOutput"));
  RequireNear(expectedOmega, robot.Logged("FollowPath/outputOmegaRadPerSec"));
  RequireNear(0.0, robot.Logged("FollowPath/rotationOverrideOmegaRadPerSec"));
  REQUIRE_FALSE(robot.LoggedFlag("FollowPath/rotationOverrideActive"));
  REQUIRE_FALSE(robot.LoggedFlag("FollowPath/rotationOverrideBypassesConstraints"));
}

TEST_CASE("The override supplier is sampled every execute", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  int supplierCalls = 0;
  FollowPath::OverrideRotation([&supplierCalls] {
    supplierCalls++;
    return 0.25;
  });

  FollowPath* command = robot.Build(DegenerateRotationPath(1.0));
  command->Initialize();
  robot.RunExecute(command);
  robot.RunExecute(command);

  REQUIRE(supplierCalls == 2);
  RequireNear(0.25, robot.GetSpeeds().omega.value());
}

TEST_CASE("A constraint-respecting override is still rate limited",
          "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  FollowPath::OverrideRotation([] { return 10.0; },
                               RotationOverrideBehavior::kRespectConstraints);

  FollowPath* command = robot.Build(DegenerateRotationPath(1.0));
  command->Initialize();
  robot.RunExecute(command);

  double expectedLimitedOmega =
      ToRadians(kTestGlobalConstraints.maxAccelerationDegPerSec2) * 0.02;
  RequireNear(expectedLimitedOmega, robot.GetSpeeds().omega.value());
  RequireNear(10.0, robot.Logged("FollowPath/rotationOverrideOmegaRadPerSec"));
  RequireNear(expectedLimitedOmega, robot.Logged("FollowPath/outputOmegaRadPerSec"));
  REQUIRE(robot.LoggedFlag("FollowPath/rotationOverrideActive"));
  REQUIRE_FALSE(robot.LoggedFlag("FollowPath/rotationOverrideBypassesConstraints"));
}

TEST_CASE("The default override bypasses the omega limits", "[followpath]") {
  GlobalConstraintsGuard guard;
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  FollowPath::OverrideRotation([] { return 10.0; });

  FollowPath* command = robot.Build(DegenerateRotationPath(1.0));
  command->Initialize();
  robot.RunExecute(command);

  RequireNear(0.0, robot.GetSpeeds().vx.value());
  RequireNear(0.0, robot.GetSpeeds().vy.value());
  RequireNear(10.0, robot.GetSpeeds().omega.value());
  RequireNear(10.0, robot.Logged("FollowPath/rotationOverrideOmegaRadPerSec"));
  RequireNear(10.0, robot.Logged("FollowPath/rotationControllerOutput"));
  RequireNear(10.0, robot.Logged("FollowPath/outputOmegaRadPerSec"));
  REQUIRE(robot.LoggedFlag("FollowPath/rotationOverrideActive"));
  REQUIRE(robot.LoggedFlag("FollowPath/rotationOverrideBypassesConstraints"));
}

TEST_CASE("Clearing the override restores normal rotation", "[followpath]") {
  GlobalConstraintsGuard guard;

  {
    Harness overrideRobot{MakePose(0.0, 0.0, 0.0)};
    FollowPath::OverrideRotation([] { return 10.0; });
    FollowPath* overrideCommand =
        overrideRobot.Build(DegenerateRotationPath(1.0));
    overrideCommand->Initialize();
    overrideRobot.RunExecute(overrideCommand);
    RequireNear(10.0, overrideRobot.GetSpeeds().omega.value());
    FollowPath::ClearRotationOverride();
  }

  Harness normalRobot{MakePose(0.0, 0.0, 0.0)};
  FollowPath* normalCommand = normalRobot.Build(DegenerateRotationPath(1.0));
  normalCommand->Initialize();
  normalRobot.RunExecute(normalCommand);

  RequireNear(5.0 * ToRadians(1.0), normalRobot.GetSpeeds().omega.value());
}

// --- Flip and mirror --------------------------------------------------------

TEST_CASE("The path mirrors when the supplier says so", "[followpath]") {
  GlobalConstraintsGuard globalsGuard;
  FieldConfigGuard fieldGuard;
  bline::FlippingUtil::SetSymmetryType(
      bline::FlippingUtil::FieldSymmetry::kRotational);
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{1.0, 2.0}, TranslationTarget{3.0, 4.0}});
  FollowPath* command =
      robot.Build(path, false, nullptr, [] { return true; });
  command->Initialize();

  const std::vector<Translation2d>& logged =
      robot.TranslationListLog("FollowPath/pathTranslations");
  REQUIRE(logged.size() == 2);
  RequireNear(1.0, logged[0].X().value());
  RequireNear(bline::FlippingUtil::GetFieldSizeY() - 2.0, logged[0].Y().value());
  RequireNear(3.0, logged[1].X().value());
  RequireNear(bline::FlippingUtil::GetFieldSizeY() - 4.0, logged[1].Y().value());
}

TEST_CASE("The path is untouched when the mirror supplier says no",
          "[followpath]") {
  GlobalConstraintsGuard globalsGuard;
  FieldConfigGuard fieldGuard;
  bline::FlippingUtil::SetSymmetryType(
      bline::FlippingUtil::FieldSymmetry::kRotational);
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{1.0, 2.0}, TranslationTarget{3.0, 4.0}});
  FollowPath* command =
      robot.Build(path, false, nullptr, [] { return false; });
  command->Initialize();

  const std::vector<Translation2d>& logged =
      robot.TranslationListLog("FollowPath/pathTranslations");
  REQUIRE(logged.size() == 2);
  RequireNear(1.0, logged[0].X().value());
  RequireNear(2.0, logged[0].Y().value());
  RequireNear(3.0, logged[1].X().value());
  RequireNear(4.0, logged[1].Y().value());
}

TEST_CASE("Flip uses rotational symmetry even when the field is mirrored",
          "[followpath]") {
  GlobalConstraintsGuard globalsGuard;
  FieldConfigGuard fieldGuard;
  bline::FlippingUtil::SetSymmetryType(
      bline::FlippingUtil::FieldSymmetry::kMirrored);
  Harness robot{MakePose(0.0, 0.0, 0.0)};

  Path path = MakePath({TranslationTarget{1.0, 2.0}, TranslationTarget{3.0, 4.0}});
  FollowPath* command = robot.Build(path, false, [] { return true; });
  command->Initialize();

  const std::vector<Translation2d>& logged =
      robot.TranslationListLog("FollowPath/pathTranslations");
  REQUIRE(logged.size() == 2);
  RequireNear(bline::FlippingUtil::GetFieldSizeX() - 1.0, logged[0].X().value());
  RequireNear(bline::FlippingUtil::GetFieldSizeY() - 2.0, logged[0].Y().value());
  RequireNear(bline::FlippingUtil::GetFieldSizeX() - 3.0, logged[1].X().value());
  RequireNear(bline::FlippingUtil::GetFieldSizeY() - 4.0, logged[1].Y().value());
  // And the caller's symmetry setting survives the flip.
  REQUIRE(bline::FlippingUtil::GetSymmetryType() ==
          bline::FlippingUtil::FieldSymmetry::kMirrored);
}
