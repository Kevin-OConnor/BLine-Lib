// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "BLineTestSupport.hpp"
#include "bline/following/HolonomicRateLimiter.hpp"
#include "bline/field/FlippingUtil.hpp"
#include "bline/detail/JavaMath.hpp"

using namespace wpi::units::literals;  // NOLINT(build/namespaces)

using bline::field::FlippingUtil::FieldSymmetry;
using bline::testsupport::FieldConfigGuard;
using bline::testsupport::RequireMatchesJava;
using wpi::math::ChassisVelocities;
using wpi::math::Rotation2d;
using wpi::math::Translation2d;

/**
 * The C++ half of the leaf-utility parity fixture.
 *
 * `src/test/resources/parity/leaf-utilities.txt` records input vectors and the
 * outputs the Java line produces for them. This replays every record through the
 * C++ line and asserts the same outputs. The Java half,
 * `src/test/java/frc/robot/lib/BLine/LeafUtilityParityTest.java`, asserts the same
 * file bit-for-bit, so a change to either line that the other does not match
 * breaks the build on one side or the other.
 *
 * Rotations are recorded as a cosine/sine pair and as radians, and all three are
 * asserted: as of WPILib 2027 alpha 7 both lines store a Rotation2d as cosine and
 * sine only and derive radians through atan2, so they agree even on rotations
 * handed in outside (-pi, pi].
 *
 * Only the Java line may regenerate the file; see that class for how and why.
 */
namespace {

/** The fixture's path inside the repository. */
constexpr std::string_view kFixtureRelativePath =
    "src/test/resources/parity/leaf-utilities.txt";

/**
 * Locates the fixture without any build wiring.
 *
 * `__FILE__` is the reliable route: Gradle compiles these sources by absolute
 * path, so the repository root is five directories above this file. The walk up
 * from the working directory is the fallback for any toolchain that passes a
 * relative path instead. If neither finds the file the caller fails the test
 * rather than skipping it: phase 1 established that this suite is one that
 * degrades to silent skips, and a parity harness that can vanish is worse than
 * none.
 */
std::filesystem::path FindFixture() {
  const std::filesystem::path relative{kFixtureRelativePath};

  std::filesystem::path here{__FILE__};
  if (here.is_absolute()) {
    // .../src/test/native/cpp/LeafUtilityParityTest.cpp -> repository root
    std::filesystem::path root = here.parent_path()
                                     .parent_path()
                                     .parent_path()
                                     .parent_path()
                                     .parent_path();
    std::error_code ec;
    if (std::filesystem::exists(root / relative, ec)) {
      return root / relative;
    }
  }

  std::error_code ec;
  std::filesystem::path dir = std::filesystem::current_path(ec);
  while (!ec && !dir.empty()) {
    if (std::filesystem::exists(dir / relative, ec)) {
      return dir / relative;
    }
    std::filesystem::path parent = dir.parent_path();
    if (parent == dir) {
      break;
    }
    dir = parent;
  }
  return {};
}

/**
 * Parses one hexadecimal double as written by Java's `Double.toHexString`.
 *
 * The three non-finite spellings are handled by name rather than left to
 * `strtod`, whose acceptance of them is implementation-defined enough not to
 * want to depend on.
 */
double ParseDouble(const std::string& token) {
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

FieldSymmetry ParseSymmetry(const std::string& token) {
  if (token == "rotational") {
    return FieldSymmetry::kRotational;
  }
  if (token == "mirrored") {
    return FieldSymmetry::kMirrored;
  }
  INFO("token: " << token);
  FAIL("unknown symmetry token");
  return FieldSymmetry::kRotational;
}

using Record = std::vector<std::string>;

std::vector<Record> ReadRecords(const std::filesystem::path& path) {
  std::vector<Record> records;
  std::ifstream in{path};
  REQUIRE(in.is_open());
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream fields{line};
    Record record;
    std::string token;
    while (fields >> token) {
      record.push_back(token);
    }
    if (record.empty() || record[0].starts_with('#')) {
      continue;
    }
    records.push_back(std::move(record));
  }
  return records;
}

std::string Describe(const Record& record) {
  std::string out;
  for (const std::string& token : record) {
    if (!out.empty()) {
      out += ' ';
    }
    out += token;
  }
  return out;
}

Rotation2d FromRadians(double radians) {
  return Rotation2d{wpi::units::radian_t{radians}};
}

void Replay(const Record& f) {
  INFO(Describe(f));
  const std::string& type = f[0];

  if (type == "FLIP_POSITION") {
    bline::field::FlippingUtil::SetSymmetryType(ParseSymmetry(f[1]));
    bline::field::FlippingUtil::SetFieldSizeX(ParseDouble(f[2]));
    bline::field::FlippingUtil::SetFieldSizeY(ParseDouble(f[3]));
    Translation2d out = bline::field::FlippingUtil::FlipFieldPosition(Translation2d{
        wpi::units::meter_t{ParseDouble(f[4])},
        wpi::units::meter_t{ParseDouble(f[5])}});
    RequireMatchesJava(ParseDouble(f[6]), out.X().value());
    RequireMatchesJava(ParseDouble(f[7]), out.Y().value());
  } else if (type == "FLIP_ROTATION") {
    bline::field::FlippingUtil::SetSymmetryType(ParseSymmetry(f[1]));
    Rotation2d out =
        bline::field::FlippingUtil::FlipFieldRotation(FromRadians(ParseDouble(f[2])));
    RequireMatchesJava(ParseDouble(f[3]), out.Cos());
    RequireMatchesJava(ParseDouble(f[4]), out.Sin());
    RequireMatchesJava(ParseDouble(f[5]), out.Radians().value());
  } else if (type == "MIRROR_POSITION") {
    bline::field::FlippingUtil::SetFieldSizeY(ParseDouble(f[1]));
    Translation2d out = bline::field::FlippingUtil::MirrorFieldPosition(Translation2d{
        wpi::units::meter_t{ParseDouble(f[2])},
        wpi::units::meter_t{ParseDouble(f[3])}});
    RequireMatchesJava(ParseDouble(f[4]), out.X().value());
    RequireMatchesJava(ParseDouble(f[5]), out.Y().value());
  } else if (type == "MIRROR_ROTATION") {
    Rotation2d out =
        bline::field::FlippingUtil::MirrorFieldRotation(FromRadians(ParseDouble(f[1])));
    RequireMatchesJava(ParseDouble(f[2]), out.Cos());
    RequireMatchesJava(ParseDouble(f[3]), out.Sin());
    RequireMatchesJava(ParseDouble(f[4]), out.Radians().value());
  } else if (type == "FLIP_SPEEDS") {
    bline::field::FlippingUtil::SetSymmetryType(ParseSymmetry(f[1]));
    ChassisVelocities out = bline::field::FlippingUtil::FlipFieldSpeeds(
        ChassisVelocities{wpi::units::meters_per_second_t{ParseDouble(f[2])},
                          wpi::units::meters_per_second_t{ParseDouble(f[3])},
                          wpi::units::radians_per_second_t{ParseDouble(f[4])}});
    RequireMatchesJava(ParseDouble(f[5]), out.vx.value());
    RequireMatchesJava(ParseDouble(f[6]), out.vy.value());
    RequireMatchesJava(ParseDouble(f[7]), out.omega.value());
  } else if (type == "FLIP_FEEDFORWARDS" || type == "FLIP_FEEDFORWARD_YS") {
    bline::field::FlippingUtil::SetSymmetryType(ParseSymmetry(f[1]));
    std::size_t n = static_cast<std::size_t>(std::stoul(f[2]));
    std::vector<double> in;
    in.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
      in.push_back(ParseDouble(f[3 + i]));
    }
    std::vector<double> out = type == "FLIP_FEEDFORWARDS"
                                  ? bline::field::FlippingUtil::FlipFeedforwards(in)
                                  : bline::field::FlippingUtil::FlipFeedforwardYs(in);
    REQUIRE(out.size() == n);
    for (std::size_t i = 0; i < n; ++i) {
      RequireMatchesJava(ParseDouble(f[3 + n + i]), out[i]);
    }
  } else if (type == "RATE_LIMIT") {
    ChassisVelocities out = bline::following::HolonomicRateLimiter::Limit(
        ChassisVelocities{wpi::units::meters_per_second_t{ParseDouble(f[1])},
                          wpi::units::meters_per_second_t{ParseDouble(f[2])},
                          wpi::units::radians_per_second_t{ParseDouble(f[3])}},
        ChassisVelocities{wpi::units::meters_per_second_t{ParseDouble(f[4])},
                          wpi::units::meters_per_second_t{ParseDouble(f[5])},
                          wpi::units::radians_per_second_t{ParseDouble(f[6])}},
        ParseDouble(f[7]), ParseDouble(f[8]), ParseDouble(f[9]),
        ParseDouble(f[10]), ParseDouble(f[11]));
    RequireMatchesJava(ParseDouble(f[12]), out.vx.value());
    RequireMatchesJava(ParseDouble(f[13]), out.vy.value());
    RequireMatchesJava(ParseDouble(f[14]), out.omega.value());
  } else if (type == "CLAMP") {
    RequireMatchesJava(ParseDouble(f[4]),
                       bline::detail::Clamp(ParseDouble(f[1]), ParseDouble(f[2]),
                                            ParseDouble(f[3])));
  } else if (type == "MIN") {
    RequireMatchesJava(ParseDouble(f[3]),
                       bline::detail::Min(ParseDouble(f[1]), ParseDouble(f[2])));
  } else if (type == "MAX") {
    RequireMatchesJava(ParseDouble(f[3]),
                       bline::detail::Max(ParseDouble(f[1]), ParseDouble(f[2])));
  } else {
    FAIL("unknown fixture record type");
  }
}

}  // namespace

TEST_CASE("The leaf-utility parity fixture is present and non-trivial",
          "[parity]") {
  std::filesystem::path fixture = FindFixture();
  INFO("looked for " << kFixtureRelativePath << " next to " << __FILE__
                     << " and above "
                     << std::filesystem::current_path().string());
  REQUIRE_FALSE(fixture.empty());
  // A guard against the harness silently emptying out: the generator currently
  // writes well over a hundred records, so anything near zero means the fixture
  // was truncated rather than that the port shrank.
  REQUIRE(ReadRecords(fixture).size() > 100);
}

TEST_CASE("Every recorded Java output is reproduced by the C++ line",
          "[parity]") {
  FieldConfigGuard guard;

  std::filesystem::path fixture = FindFixture();
  REQUIRE_FALSE(fixture.empty());

  for (const Record& record : ReadRecords(fixture)) {
    Replay(record);
  }
}
