// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// The C++ half of the FollowPath golden-trace harness (CPP_PORT_PLAN.md section
// 7). The Java line records every per-tick intermediate of a scripted run into
// src/test/resources/parity/followpath-*.trace; this replays the identical
// inputs through the C++ command and asserts the identical numbers.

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
#include "bline/FollowPath.hpp"
#include "bline/JsonUtils.hpp"
#include "bline/Path.hpp"

using bline::DefaultGlobalConstraints;
using bline::FollowPath;
using bline::Path;
using bline::testsupport::GlobalConstraintsGuard;
using bline::testsupport::kParityTolerance;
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
  double value = std::strtod(token.c_str(), &end);
  INFO("token: " << token);
  REQUIRE(end == token.c_str() + token.size());
  return value;
}

double RequireValue(const std::string& token) {
  TraceValue value = ParseValue(token);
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
  std::vector<TraceValue> values;
};

struct Trace {
  std::string scenario;
  std::string pathFixture;
  bool tRatioHandoffs = false;
  DefaultGlobalConstraints globals{};
  double translationP = 0, translationI = 0, translationD = 0;
  double rotationP = 0, rotationI = 0, rotationD = 0;
  double crossTrackP = 0, crossTrackI = 0, crossTrackD = 0;
  std::vector<std::string> keys;
  std::vector<Tick> ticks;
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
    std::vector<std::string> f = Split(line);
    if (f.empty() || f[0].starts_with('#')) {
      continue;
    }

    if (f[0] == "SCENARIO") {
      trace.scenario = f[1];
    } else if (f[0] == "PATH") {
      trace.pathFixture = f[1];
    } else if (f[0] == "TRATIO_HANDOFFS") {
      trace.tRatioHandoffs = f[1] == "1";
    } else if (f[0] == "GLOBALS") {
      REQUIRE(f.size() == 8);
      trace.globals = DefaultGlobalConstraints{
          RequireValue(f[1]), RequireValue(f[2]), RequireValue(f[3]),
          RequireValue(f[4]), RequireValue(f[5]), RequireValue(f[6]),
          RequireValue(f[7])};
    } else if (f[0] == "PID_TRANSLATION") {
      trace.translationP = RequireValue(f[1]);
      trace.translationI = RequireValue(f[2]);
      trace.translationD = RequireValue(f[3]);
    } else if (f[0] == "PID_ROTATION") {
      trace.rotationP = RequireValue(f[1]);
      trace.rotationI = RequireValue(f[2]);
      trace.rotationD = RequireValue(f[3]);
    } else if (f[0] == "PID_CROSSTRACK") {
      trace.crossTrackP = RequireValue(f[1]);
      trace.crossTrackI = RequireValue(f[2]);
      trace.crossTrackD = RequireValue(f[3]);
    } else if (f[0] == "KEYS") {
      trace.keys.assign(f.begin() + 1, f.end());
    } else if (f[0] == "TICK") {
      REQUIRE(f.size() == 8 + trace.keys.size());
      Tick tick;
      tick.poseX = RequireValue(f[1]);
      tick.poseY = RequireValue(f[2]);
      tick.poseRad = RequireValue(f[3]);
      tick.outVx = RequireValue(f[4]);
      tick.outVy = RequireValue(f[5]);
      tick.outOmega = RequireValue(f[6]);
      tick.finished = f[7] == "1";
      for (std::size_t i = 0; i < trace.keys.size(); ++i) {
        tick.values.push_back(ParseValue(f[8 + i]));
      }
      trace.ticks.push_back(std::move(tick));
    }
  }
  return trace;
}

/**
 * Asserts one recorded number against what this line produced.
 *
 * NaN matches NaN and signed zeros must agree, the same contract the leaf
 * fixture uses. Everything else is within kParityTolerance.
 */
void RequireMatches(std::string_view what, double expected, double actual) {
  INFO("field: " << what);
  bline::testsupport::RequireMatchesJava(expected, actual);
}

/** Replays one trace and asserts every recorded field of every tick. */
void ReplayTrace(const std::string& scenario) {
  GlobalConstraintsGuard guard;

  const std::filesystem::path traceFile =
      RepoRoot() / "src" / "test" / "resources" / "parity" /
      ("followpath-" + scenario + ".trace");
  Trace trace = ReadTrace(traceFile);
  REQUIRE(trace.scenario == scenario);
  REQUIRE_FALSE(trace.ticks.empty());
  REQUIRE_FALSE(trace.keys.empty());

  Path::SetDefaultGlobalConstraints(trace.globals);

  // Captured per tick, then compared against what Java logged for the same tick.
  std::map<std::string, double, std::less<>> logged;
  FollowPath::SetDoubleLoggingConsumer(
      [&logged](std::string_view key, double value) {
        logged[std::string{key}] = value;
      });
  FollowPath::SetPoseLoggingConsumer(nullptr);
  FollowPath::SetBooleanLoggingConsumer(nullptr);
  FollowPath::SetTranslationListLoggingConsumer(nullptr);
  FollowPath::ClearRotationOverride();
  FollowPath::ClearEventTriggers();

  int firedEvents = 0;
  FollowPath::RegisterEventTrigger("behavior-parity-marker",
                                   [&firedEvents] { firedEvents++; });

  double timestamp = 0.0;
  FollowPath::SetTimestampSupplier([&timestamp] { return timestamp; });

  Pose2d pose{wpi::units::meter_t{trace.ticks[0].poseX},
              wpi::units::meter_t{trace.ticks[0].poseY},
              Rotation2d{wpi::units::radian_t{trace.ticks[0].poseRad}}};
  ChassisVelocities measuredSpeeds;
  ChassisVelocities commandedSpeeds;

  // Read the document and hand it the trace's globals, exactly as the generator
  // does. Going through LoadPath(dir, name) instead would also pull a config.json
  // out of the fixture directory, which is not what the recorded run did.
  std::ifstream pathFile{RepoRoot() / trace.pathFixture};
  INFO("path fixture: " << trace.pathFixture);
  REQUIRE(pathFile.is_open());
  std::ostringstream pathContents;
  pathContents << pathFile.rdbuf();
  Path path =
      bline::JsonUtils::LoadPathFromJsonString(pathContents.str(), trace.globals);

  FollowPath::Builder builder{
      nullptr,
      [&pose] { return pose; },
      [&measuredSpeeds] { return measuredSpeeds; },
      [&commandedSpeeds](const ChassisVelocities& speeds) {
        commandedSpeeds = speeds;
      },
      wpi::math::PIDController{trace.translationP, trace.translationI,
                               trace.translationD},
      wpi::math::PIDController{trace.rotationP, trace.rotationI,
                               trace.rotationD},
      wpi::math::PIDController{trace.crossTrackP, trace.crossTrackI,
                               trace.crossTrackD}};
  builder.WithTRatioBasedTranslationHandoffs(trace.tRatioHandoffs);

  wpi::cmd::CommandPtr command = builder.Build(path);
  wpi::cmd::Command* raw = command.get();
  raw->Initialize();

  constexpr double kDt = 0.02;
  for (std::size_t t = 0; t < trace.ticks.size(); ++t) {
    const Tick& tick = trace.ticks[t];
    INFO("scenario " << scenario << " tick " << t);

    pose = Pose2d{wpi::units::meter_t{tick.poseX},
                  wpi::units::meter_t{tick.poseY},
                  Rotation2d{wpi::units::radian_t{tick.poseRad}}};
    timestamp += kDt;
    logged.clear();
    raw->Execute();
    bool finished = raw->IsFinished();

    // The logged intermediates are checked before the outputs on purpose. They
    // are computed earlier in the tick and in a known order, so the first
    // failure names the earliest point where the two lines part company rather
    // than the end of the pipeline where everything downstream is already wrong.
    for (std::size_t i = 0; i < trace.keys.size(); ++i) {
      const std::string& key = trace.keys[i];
      auto it = logged.find(key);
      if (!tick.values[i]) {
        // Java did not log this key on this tick, so neither may this line. A
        // key that appears on only one side is a real behavioral difference --
        // it means a branch was taken here that was not taken there.
        INFO("key " << key << " was absent in the trace");
        REQUIRE(it == logged.end());
        continue;
      }
      INFO("key " << key);
      REQUIRE(it != logged.end());
      RequireMatches(key, *tick.values[i], it->second);
    }

    RequireMatches("outVx", tick.outVx, commandedSpeeds.vx.value());
    RequireMatches("outVy", tick.outVy, commandedSpeeds.vy.value());
    RequireMatches("outOmega", tick.outOmega, commandedSpeeds.omega.value());
    REQUIRE(finished == tick.finished);
  }

  FollowPath::SetTimestampSupplier(nullptr);
  FollowPath::SetDoubleLoggingConsumer(nullptr);
  FollowPath::ClearEventTriggers();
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

TEST_CASE("t_ratio-based handoffs match the Java trace",
          "[followpath][parity]") {
  ReplayTrace("straight-tratio-handoffs");
}

TEST_CASE("Rotation targets and event triggers match the Java trace",
          "[followpath][parity]") {
  // The richest scenario: waypoints expanded into halves, a profiled rotation
  // target, a non-profiled one, an event trigger, and ranged constraints.
  ReplayTrace("behavior-parity-rotation-and-events");
}
