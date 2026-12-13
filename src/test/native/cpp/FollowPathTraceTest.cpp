// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// The C++ half of the golden-trace harness. The Java line records every
// per-tick intermediate of a scripted run into
// src/test/resources/parity/followpath-*.trace; this replays the identical
// inputs through this line and asserts the identical numbers.
//
// The run drives FollowerSession directly, not a command adapter: the engine is
// what the three lines share, and pinning an adapter would pin WPILib's
// scheduler instead.

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "BLineTestSupport.hpp"
#include "bline/following/DriveType.hpp"
#include "bline/following/FollowerSession.hpp"
#include "bline/path/JsonPathCodec.hpp"
#include "bline/path/Path.hpp"
#include "bline/path/ProjectDefaults.hpp"

using bline::following::DriveType;
using bline::following::FollowerSession;
using bline::path::DefaultGlobalConstraints;
using bline::path::DriveDirection;
using bline::path::HandoffMode;
using bline::path::Path;
using bline::path::ProjectDefaults;
using bline::testsupport::GlobalConstraintsGuard;
using wpi::math::ChassisVelocities;
using wpi::math::Pose2d;
using wpi::math::Rotation2d;

namespace {

/** The repository root, five directories above this source file. */
std::filesystem::path RepoRoot() {
  std::filesystem::path here{__FILE__};
  return here.parent_path()
      .parent_path()
      .parent_path()
      .parent_path()
      .parent_path();
}

/** A value recorded in a trace: a number, or explicitly absent. */
using TraceValue = std::optional<double>;

TraceValue ParseValue(const std::string& token) {
  if (token == "absent") {
    return std::nullopt;
  }
  if (token == "NaN") {
    return std::numeric_limits<double>::quiet_NaN();
  }
  if (token == "Infinity") {
    return std::numeric_limits<double>::infinity();
  }
  if (token == "-Infinity") {
    return -std::numeric_limits<double>::infinity();
  }
  char* end = nullptr;
  const double value = std::strtod(token.c_str(), &end);
  INFO("token: " << token);
  REQUIRE(end == token.c_str() + token.size());
  return value;
}

double RequireValue(const std::string& token) {
  const TraceValue value = ParseValue(token);
  REQUIRE(value.has_value());
  return *value;
}

struct Tick {
  double poseX;
  double poseY;
  double poseRad;
  double outVx;
  double outVy;
  double outOmega;
  bool finished;
  int eventsFired;
  std::vector<TraceValue> values;
};

struct Trace {
  std::string scenario;
  std::string pathFixture;
  HandoffMode handoffMode = HandoffMode::kRadius;
  DriveType driveType = DriveType::kSwerve;
  DriveDirection direction = DriveDirection::kForward;
  DefaultGlobalConstraints globals{};
  double translationP = 0;
  double rotationP = 0;
  double crossTrackP = 0;
  std::vector<std::string> keys;
  std::vector<Tick> ticks;
  int eventsAfterEnd = 0;
};

std::vector<std::string> Split(const std::string& line) {
  std::istringstream in{line};
  std::vector<std::string> tokens;
  std::string token;
  while (in >> token) {
    tokens.push_back(token);
  }
  return tokens;
}

Trace ReadTrace(const std::filesystem::path& file) {
  std::ifstream in{file};
  INFO("trace: " << file.string());
  REQUIRE(in.is_open());

  Trace trace;
  std::string line;
  while (std::getline(in, line)) {
    const std::vector<std::string> f = Split(line);
    if (f.empty() || f[0].starts_with('#')) {
      continue;
    }

    if (f[0] == "SCENARIO") {
      trace.scenario = f[1];
    } else if (f[0] == "PATH") {
      trace.pathFixture = f[1];
    } else if (f[0] == "HANDOFF_MODE") {
      trace.handoffMode =
          f[1] == "PROGRESS" ? HandoffMode::kProgress : HandoffMode::kRadius;
    } else if (f[0] == "DRIVE_TYPE") {
      trace.driveType = f[1] == "TANK"      ? DriveType::kTank
                        : f[1] == "MECANUM" ? DriveType::kMecanum
                                            : DriveType::kSwerve;
    } else if (f[0] == "DRIVE_DIRECTION") {
      trace.direction = f[1] == "BACKWARD" ? DriveDirection::kBackward
                                           : DriveDirection::kForward;
    } else if (f[0] == "GLOBALS") {
      REQUIRE(f.size() == 8);
      trace.globals = DefaultGlobalConstraints{
          RequireValue(f[1]), RequireValue(f[2]), RequireValue(f[3]),
          RequireValue(f[4]), RequireValue(f[5]), RequireValue(f[6]),
          RequireValue(f[7])};
    } else if (f[0] == "PID_TRANSLATION") {
      trace.translationP = RequireValue(f[1]);
    } else if (f[0] == "PID_ROTATION") {
      trace.rotationP = RequireValue(f[1]);
    } else if (f[0] == "PID_CROSSTRACK") {
      trace.crossTrackP = RequireValue(f[1]);
    } else if (f[0] == "KEYS") {
      trace.keys.assign(f.begin() + 1, f.end());
    } else if (f[0] == "EVENTS_AFTER_END") {
      trace.eventsAfterEnd = std::stoi(f[1]);
    } else if (f[0] == "TICK") {
      REQUIRE(f.size() == 9 + trace.keys.size());
      Tick tick;
      tick.poseX = RequireValue(f[1]);
      tick.poseY = RequireValue(f[2]);
      tick.poseRad = RequireValue(f[3]);
      tick.outVx = RequireValue(f[4]);
      tick.outVy = RequireValue(f[5]);
      tick.outOmega = RequireValue(f[6]);
      tick.finished = f[7] == "1";
      tick.eventsFired = std::stoi(f[8]);
      for (std::size_t i = 0; i < trace.keys.size(); ++i) {
        tick.values.push_back(ParseValue(f[9 + i]));
      }
      trace.ticks.push_back(std::move(tick));
    }
  }
  return trace;
}

Pose2d PoseOf(double x, double y, double radians) {
  return Pose2d{wpi::units::meter_t{x}, wpi::units::meter_t{y},
                Rotation2d{wpi::units::radian_t{radians}}};
}

/** Replays one trace and asserts every recorded field of every tick. */
void ReplayTrace(const std::string& scenario) {
  GlobalConstraintsGuard guard;

  const std::filesystem::path traceFile = RepoRoot() / "src" / "test" /
                                          "resources" / "parity" /
                                          ("followpath-" + scenario + ".trace");
  Trace trace = ReadTrace(traceFile);
  REQUIRE(trace.scenario == scenario);
  REQUIRE_FALSE(trace.ticks.empty());
  REQUIRE_FALSE(trace.keys.empty());

  Path::SetProjectDefaults(ProjectDefaults{trace.globals, trace.handoffMode});

  // Captured per tick, then compared against what Java logged for the same tick.
  std::map<std::string, double, std::less<>> logged;
  FollowerSession::SetDoubleLoggingConsumer(
      [&logged](std::string_view key, double value) {
        logged[std::string{key}] = value;
      });
  FollowerSession::SetPoseLoggingConsumer(nullptr);
  FollowerSession::SetBooleanLoggingConsumer(nullptr);
  FollowerSession::SetTranslationListLoggingConsumer(nullptr);
  FollowerSession::ClearRotationOverride();

  double timestamp = 0.0;
  FollowerSession::SetTimestampSupplier([&timestamp] { return timestamp; });

  Pose2d pose =
      PoseOf(trace.ticks[0].poseX, trace.ticks[0].poseY, trace.ticks[0].poseRad);
  ChassisVelocities measuredSpeeds;
  ChassisVelocities commandedSpeeds;
  std::vector<std::string> firedEvents;

  // Read the document and hand it the trace's globals, exactly as the
  // generator does. Going through the directory loader would also pull a
  // config.json out of the fixture directory, which is not what the recorded
  // run did.
  std::ifstream pathFile{RepoRoot() / trace.pathFixture};
  INFO("path fixture: " << trace.pathFixture);
  REQUIRE(pathFile.is_open());
  std::ostringstream pathContents;
  pathContents << pathFile.rdbuf();
  Path path = bline::path::JsonPathCodec::LoadPathFromJsonString(
      pathContents.str(), trace.globals);
  path.SetHandoffMode(trace.handoffMode);
  path.SetTankDriveDirection(trace.direction);

  FollowerSession::Config config{
      trace.driveType,
      [&pose] { return pose; },
      [](const Pose2d&) {},
      [&measuredSpeeds] { return measuredSpeeds; },
      [&commandedSpeeds](const ChassisVelocities& speeds) {
        commandedSpeeds = speeds;
      },
      wpi::math::PIDController{trace.translationP, 0.0, 0.0},
      wpi::math::PIDController{trace.rotationP, 0.0, 0.0},
      wpi::math::PIDController{trace.crossTrackP, 0.0, 0.0}};

  FollowerSession session{
      path, config, [] { return false; },
      [&firedEvents] {
        return FollowerSession::EventRun{
            [&firedEvents](std::string_view key) {
              firedEvents.emplace_back(key);
            },
            [] {}};
      }};
  session.WithTankDriveDirection(trace.direction);
  session.Initialize();

  constexpr double kDt = 0.02;
  for (std::size_t t = 0; t < trace.ticks.size(); ++t) {
    const Tick& tick = trace.ticks[t];
    INFO("scenario " << scenario << " tick " << t);

    pose = PoseOf(tick.poseX, tick.poseY, tick.poseRad);
    timestamp += kDt;
    logged.clear();
    session.Execute();
    const bool finished = session.IsFinished();

    // The logged intermediates are checked before the outputs on purpose. They
    // are computed earlier in the tick and in a known order, so the first
    // failure names the earliest point where the two lines part company rather
    // than the end of the pipeline where everything downstream is already
    // wrong.
    for (std::size_t i = 0; i < trace.keys.size(); ++i) {
      const std::string& key = trace.keys[i];
      auto it = logged.find(key);
      if (!tick.values[i]) {
        // Java did not log this key on this tick, so neither may this line. A
        // key that appears on only one side is a real behavioral difference.
        INFO("key " << key << " was absent in the trace");
        REQUIRE(it == logged.end());
        continue;
      }
      INFO("key " << key);
      bline::testsupport::RequireMatchesJava(*tick.values[i], it->second);
    }

    INFO("field: outVx");
    bline::testsupport::RequireMatchesJava(tick.outVx, commandedSpeeds.vx.value());
    INFO("field: outVy");
    bline::testsupport::RequireMatchesJava(tick.outVy, commandedSpeeds.vy.value());
    INFO("field: outOmega");
    bline::testsupport::RequireMatchesJava(tick.outOmega,
                                           commandedSpeeds.omega.value());
    REQUIRE(finished == tick.finished);
    REQUIRE(static_cast<int>(firedEvents.size()) == tick.eventsFired);
  }

  // end() dispatches any final-segment events that completing inside the
  // endpoint tolerance left unreached, so the total is taken after it.
  session.End(false);
  REQUIRE(static_cast<int>(firedEvents.size()) == trace.eventsAfterEnd);

  FollowerSession::SetTimestampSupplier(nullptr);
  FollowerSession::SetDoubleLoggingConsumer(nullptr);
}

}  // namespace

TEST_CASE("A straight run on the line matches the Java trace",
          "[followpath][parity]") {
  ReplayTrace("straight-on-line");
}

TEST_CASE("A run bowing off the line matches the Java trace",
          "[followpath][parity]") {
  // Drives the cross-track controller through a full sign change rather than
  // only its zero, which is where a sign convention error would hide.
  ReplayTrace("straight-cross-track");
}

TEST_CASE("Progress-based handoffs match the Java trace",
          "[followpath][parity]") {
  ReplayTrace("straight-tratio-handoffs");
}

TEST_CASE("Rotation targets and event triggers match the Java trace",
          "[followpath][parity]") {
  // The richest holonomic scenario: waypoints expanded into halves, an
  // interpolated rotation target across an early handoff, a direct one, an
  // event trigger, and ranged constraints.
  ReplayTrace("behavior-parity-rotation-and-events");
}

TEST_CASE("A forward tank run matches the Java trace", "[followpath][parity]") {
  ReplayTrace("tank-straight-forward");
}

TEST_CASE("A backward tank run matches the Java trace", "[followpath][parity]") {
  // Backward travel is rear-first along the same elements in the same order,
  // which is the part a reimplementation is most likely to get wrong by
  // reversing the path instead.
  ReplayTrace("tank-straight-backward");
}

TEST_CASE("Tank rotation and events match the Java trace",
          "[followpath][parity]") {
  ReplayTrace("tank-rotation-and-events");
}

TEST_CASE("A mecanum run matches the Java trace", "[followpath][parity]") {
  ReplayTrace("mecanum-straight-on-line");
}
