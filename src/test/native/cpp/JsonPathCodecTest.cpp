// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// The C++ line of src/test/java/frc/robot/lib/BLine/JsonUtilsTest.java. The five
// Java cases are ported first; what follows covers the parts of the loader the
// Java suite never asserted, plus the one place the two lines can disagree.

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "BLineTestSupport.hpp"
#include "bline/path/JsonPathCodec.hpp"
#include "bline/path/Path.hpp"

using bline::path::DefaultGlobalConstraints;
using bline::path::EventTrigger;
using bline::path::Path;
using bline::path::PathConstraints;
using bline::path::RotationTarget;
using bline::path::TranslationTarget;
using bline::path::Waypoint;
using bline::testsupport::AlertCapture;
using bline::testsupport::GlobalConstraintsGuard;
using wpi::math::Translation2d;

namespace {

void RequireNear(double expected, double actual) {
  REQUIRE_THAT(actual, Catch::Matchers::WithinAbs(expected, 1e-9));
}

/**
 * A directory that deletes itself, for the configs these tests write.
 *
 * The Java suite gets this from JUnit's @TempDir. Catch2 has no equivalent, so
 * it is a few lines here.
 */
class TempDir {
 public:
  TempDir() {
    static int counter = 0;
    m_path = std::filesystem::temp_directory_path() /
             ("bline-jsonutils-" + std::to_string(counter++) + "-" +
              std::to_string(
                  reinterpret_cast<std::uintptr_t>(static_cast<void*>(this))));
    std::filesystem::create_directories(m_path);
  }

  ~TempDir() {
    std::error_code ec;
    std::filesystem::remove_all(m_path, ec);
  }

  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;
  TempDir(TempDir&&) = delete;
  TempDir& operator=(TempDir&&) = delete;

  const std::filesystem::path& Get() const { return m_path; }

  /** Writes `contents` to `<dir>/<name>`, creating parents as needed. */
  void Write(const std::filesystem::path& name, std::string_view contents) const {
    std::filesystem::path file = m_path / name;
    std::filesystem::create_directories(file.parent_path());
    std::ofstream out{file, std::ios::binary};
    REQUIRE(out.is_open());
    out << contents;
  }

  void WriteConfig(std::string_view contents) const {
    Write("config.json", contents);
  }

 private:
  std::filesystem::path m_path;
};

/** Where the repository's committed fixtures live. */
std::filesystem::path FixtureAutosDir() {
  // Same approach as LeafUtilityParityTest.cpp: Gradle compiles these sources by
  // absolute path, so the repository root is five directories up.
  std::filesystem::path here{__FILE__};
  std::filesystem::path root = here.parent_path()
                                   .parent_path()
                                   .parent_path()
                                   .parent_path()
                                   .parent_path();
  return root / "src" / "test" / "resources" / "behavior-parity" / "autos";
}

}  // namespace

// --- Ported from JsonUtilsTest.java ---------------------------------------

TEST_CASE("Global constraints load from a kinematic_constraints block",
          "[jsonutils]") {
  TempDir dir;
  dir.WriteConfig(R"({
      "gui": {
        "robot": {
          "length_meters": 0.8,
          "width_meters": 0.7
        }
      },
      "kinematic_constraints": {
        "default_max_velocity_meters_per_sec": 5.1,
        "default_max_acceleration_meters_per_sec2": 6.2,
        "default_max_velocity_deg_per_sec": 710.0,
        "default_max_acceleration_deg_per_sec2": 1410.0,
        "default_end_translation_tolerance_meters": 0.08,
        "default_end_rotation_tolerance_deg": 1.9,
        "default_intermediate_handoff_radius_meters": 0.33
      }
    })");

  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get());

  RequireNear(5.1, constraints.maxVelocityMetersPerSec);
  RequireNear(6.2, constraints.maxAccelerationMetersPerSec2);
  RequireNear(710.0, constraints.maxVelocityDegPerSec);
  RequireNear(1410.0, constraints.maxAccelerationDegPerSec2);
  RequireNear(0.08, constraints.endTranslationToleranceMeters);
  RequireNear(1.9, constraints.endRotationToleranceDeg);
  RequireNear(0.33, constraints.intermediateHandoffRadiusMeters);
}

TEST_CASE("Global constraints fall back to a recursive alias lookup",
          "[jsonutils]") {
  TempDir dir;
  // No kinematic_constraints block and no `default_` prefixes: the values are
  // three levels down under their bare spellings, and the loader has to find
  // them anyway.
  dir.WriteConfig(R"({
      "future": {
        "layout": {
          "profile": {
            "max_velocity_meters_per_sec": 3.2,
            "max_acceleration_meters_per_sec2": 4.4,
            "max_velocity_deg_per_sec": 620.0,
            "max_acceleration_deg_per_sec2": 1300.0,
            "end_translation_tolerance_meters": 0.04,
            "end_rotation_tolerance_deg": 2.3,
            "intermediate_handoff_radius_meters": 0.27
          }
        }
      }
    })");

  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get());

  RequireNear(3.2, constraints.maxVelocityMetersPerSec);
  RequireNear(4.4, constraints.maxAccelerationMetersPerSec2);
  RequireNear(620.0, constraints.maxVelocityDegPerSec);
  RequireNear(1300.0, constraints.maxAccelerationDegPerSec2);
  RequireNear(0.04, constraints.endTranslationToleranceMeters);
  RequireNear(2.3, constraints.endRotationToleranceDeg);
  RequireNear(0.27, constraints.intermediateHandoffRadiusMeters);
}

TEST_CASE("kinematic_constraints wins over legacy top-level values",
          "[jsonutils]") {
  TempDir dir;
  dir.WriteConfig(R"({
      "default_max_velocity_meters_per_sec": 1.0,
      "default_max_acceleration_meters_per_sec2": 1.1,
      "default_max_velocity_deg_per_sec": 100.0,
      "default_max_acceleration_deg_per_sec2": 110.0,
      "default_end_translation_tolerance_meters": 0.2,
      "default_end_rotation_tolerance_deg": 9.0,
      "default_intermediate_handoff_radius_meters": 0.9,
      "kinematic_constraints": {
        "default_max_velocity_meters_per_sec": 5.6,
        "default_max_acceleration_meters_per_sec2": 7.7,
        "default_max_velocity_deg_per_sec": 780.0,
        "default_max_acceleration_deg_per_sec2": 1550.0,
        "default_end_translation_tolerance_meters": 0.03,
        "default_end_rotation_tolerance_deg": 1.2,
        "default_intermediate_handoff_radius_meters": 0.25
      }
    })");

  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get());

  RequireNear(5.6, constraints.maxVelocityMetersPerSec);
  RequireNear(7.7, constraints.maxAccelerationMetersPerSec2);
  RequireNear(780.0, constraints.maxVelocityDegPerSec);
  RequireNear(1550.0, constraints.maxAccelerationDegPerSec2);
  RequireNear(0.03, constraints.endTranslationToleranceMeters);
  RequireNear(1.2, constraints.endRotationToleranceDeg);
  RequireNear(0.25, constraints.intermediateHandoffRadiusMeters);
}

TEST_CASE("A path finds nested constraint keys with no constraints block",
          "[jsonutils]") {
  GlobalConstraintsGuard guard;

  Path path = bline::path::JsonPathCodec::LoadPathFromJsonString(
      R"({
        "path_elements": [
          { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
          { "type": "translation", "x_meters": 2.0, "y_meters": 0.0 }
        ],
        "future": {
          "constraints_bundle": {
            "max_velocity_meters_per_sec": [
              { "value": 2.5, "start_ordinal": 0, "end_ordinal": 1 }
            ],
            "max_acceleration_meters_per_sec2": [
              { "value": 3.5, "start_ordinal": 0, "end_ordinal": 1 }
            ],
            "max_velocity_deg_per_sec": [
              { "value": 400.0, "start_ordinal": 0, "end_ordinal": 1 }
            ],
            "max_acceleration_deg_per_sec2": [
              { "value": 900.0, "start_ordinal": 0, "end_ordinal": 1 }
            ],
            "min_velocity_meters_per_sec": [
              { "value": 0.7, "start_ordinal": 0, "end_ordinal": 1 }
            ],
            "min_velocity_deg_per_sec": [
              { "value": 55.0, "start_ordinal": 0, "end_ordinal": 1 }
            ],
            "end_translation_tolerance_meters": 0.06,
            "end_rotation_tolerance_deg": 2.7
          }
        }
      })",
      DefaultGlobalConstraints{4.0, 6.0, 720.0, 1440.0, 0.05, 2.0, 0.2});

  PathConstraints constraints = path.GetPathConstraints();

  REQUIRE(constraints.GetMaxVelocityMetersPerSec().has_value());
  RequireNear(2.5, constraints.GetMaxVelocityMetersPerSec()->at(0).value);
  RequireNear(3.5, constraints.GetMaxAccelerationMetersPerSec2()->at(0).value);
  RequireNear(400.0, constraints.GetMaxVelocityDegPerSec()->at(0).value);
  RequireNear(900.0, constraints.GetMaxAccelerationDegPerSec2()->at(0).value);
  RequireNear(0.7, constraints.GetMinVelocityMetersPerSec()->at(0).value);
  RequireNear(55.0, constraints.GetMinVelocityDegPerSec()->at(0).value);
  RequireNear(0.06, *constraints.GetEndTranslationToleranceMeters());
  RequireNear(2.7, *constraints.GetEndRotationToleranceDeg());
}

TEST_CASE("Missing global constraint keys fall back individually",
          "[jsonutils]") {
  TempDir dir;
  AlertCapture alerts;
  dir.WriteConfig(R"({
      "kinematic_constraints": {
        "default_max_velocity_meters_per_sec": 6.0
      }
    })");

  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get());

  RequireNear(6.0, constraints.maxVelocityMetersPerSec);
  // The other six come from the library fallback, one key at a time.
  RequireNear(7.0, constraints.maxAccelerationMetersPerSec2);
  RequireNear(720.0, constraints.maxVelocityDegPerSec);
  RequireNear(1500.0, constraints.maxAccelerationDegPerSec2);
  RequireNear(0.03, constraints.endTranslationToleranceMeters);
  RequireNear(2.0, constraints.endRotationToleranceDeg);
  RequireNear(0.2, constraints.intermediateHandoffRadiusMeters);

  // Java writes this to System.err where nobody sees it. Here it is an alert.
  REQUIRE(alerts.Contains("Missing constraint key"));
}

// --- The committed fixtures, which both lines must load identically --------

TEST_CASE("The behavior-parity config loads the values the Java suite asserts",
          "[jsonutils][parity]") {
  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(FixtureAutosDir());

  // The same seven numbers BehavioralCompatibilityTest pins on the Java side.
  RequireNear(4.80, constraints.maxVelocityMetersPerSec);
  RequireNear(6.40, constraints.maxAccelerationMetersPerSec2);
  RequireNear(690.0, constraints.maxVelocityDegPerSec);
  RequireNear(1320.0, constraints.maxAccelerationDegPerSec2);
  RequireNear(0.06, constraints.endTranslationToleranceMeters);
  RequireNear(2.25, constraints.endRotationToleranceDeg);
  RequireNear(0.28, constraints.intermediateHandoffRadiusMeters);
}

TEST_CASE("The behavior-parity path loads the geometry the Java suite asserts",
          "[jsonutils][parity]") {
  GlobalConstraintsGuard guard;

  Path path =
      bline::path::JsonPathCodec::LoadPath(FixtureAutosDir(), "behavior-parity.json");

  REQUIRE(path.IsValid());

  std::vector<Translation2d> translations = path.GetTranslations();
  REQUIRE(translations.size() == 3);
  RequireNear(1.25, translations[0].X().value());
  RequireNear(2.50, translations[0].Y().value());
  RequireNear(4.75, translations[1].X().value());
  RequireNear(3.25, translations[1].Y().value());
  RequireNear(7.00, translations[2].X().value());
  RequireNear(1.50, translations[2].Y().value());

  RequireNear(0.04, path.GetEndTranslationToleranceMeters());
  RequireNear(1.75, path.GetEndRotationToleranceDeg());
}

TEST_CASE("The behavior-parity path loads every element type",
          "[jsonutils][parity]") {
  GlobalConstraintsGuard guard;

  Path path =
      bline::path::JsonPathCodec::LoadPath(FixtureAutosDir(), "behavior-parity.json");
  const std::vector<bline::path::PathElement>& elements = path.GetPathElements();
  REQUIRE(elements.size() == 5);

  const auto& first = std::get<Waypoint>(elements[0]);
  RequireNear(1.25, first.translationTarget.translation.X().value());
  REQUIRE(first.translationTarget.intermediateHandoffRadiusMeters.has_value());
  RequireNear(0.3, *first.translationTarget.intermediateHandoffRadiusMeters);
  RequireNear(0.0, first.rotationTarget.tRatio);
  REQUIRE_FALSE(first.rotationTarget.profiledRotation);

  const auto& trigger = std::get<EventTrigger>(elements[1]);
  RequireNear(0.45, trigger.tRatio);
  REQUIRE(trigger.libKey == "behavior-parity-marker");

  const auto& rotation = std::get<RotationTarget>(elements[2]);
  RequireNear(0.55, rotation.tRatio);
  REQUIRE(rotation.profiledRotation);

  const auto& translation = std::get<TranslationTarget>(elements[3]);
  RequireNear(4.75, translation.translation.X().value());
  RequireNear(0.22, *translation.intermediateHandoffRadiusMeters);

  // The last waypoint omits the handoff radius, so it stays empty rather than
  // picking up a zero.
  const auto& last = std::get<Waypoint>(elements[4]);
  REQUIRE_FALSE(last.translationTarget.intermediateHandoffRadiusMeters.has_value());
}

TEST_CASE("The behavior-parity path resolves the constraints the Java suite "
          "asserts",
          "[jsonutils][parity]") {
  GlobalConstraintsGuard guard;

  Path path =
      bline::path::JsonPathCodec::LoadPath(FixtureAutosDir(), "behavior-parity.json");
  PathConstraints constraints = path.GetPathConstraints();

  REQUIRE(constraints.GetMaxVelocityMetersPerSec()->size() == 2);
  RequireNear(2.40, constraints.GetMaxVelocityMetersPerSec()->at(0).value);
  REQUIRE(constraints.GetMaxVelocityMetersPerSec()->at(0).startOrdinal == 0);
  REQUIRE(constraints.GetMaxVelocityMetersPerSec()->at(0).endOrdinal == 0);
  RequireNear(3.10, constraints.GetMaxVelocityMetersPerSec()->at(1).value);
  RequireNear(3.60, constraints.GetMaxAccelerationMetersPerSec2()->at(0).value);
  RequireNear(420.0, constraints.GetMaxVelocityDegPerSec()->at(0).value);
  RequireNear(880.0, constraints.GetMaxAccelerationDegPerSec2()->at(0).value);
  RequireNear(0.55, constraints.GetMinVelocityMetersPerSec()->at(0).value);
  RequireNear(35.0, constraints.GetMinVelocityDegPerSec()->at(0).value);

  // And the resolved per-element values BehavioralCompatibilityTest checks.
  std::vector<bline::path::ConstrainedPathElement> resolved =
      path.GetPathElementsWithConstraintsNoWaypoints();
  std::vector<bline::path::TranslationTargetConstraint> translationConstraints;
  for (const bline::path::ConstrainedPathElement& element : resolved) {
    if (std::holds_alternative<TranslationTarget>(element.first)) {
      translationConstraints.push_back(
          std::get<bline::path::TranslationTargetConstraint>(*element.second));
    }
  }
  REQUIRE(translationConstraints.size() >= 2);
  RequireNear(2.40, translationConstraints[0].maxVelocityMetersPerSec);
  RequireNear(3.60, translationConstraints[0].maxAccelerationMetersPerSec2);
  RequireNear(0.55, translationConstraints[0].minVelocityMetersPerSec);
  RequireNear(3.10, translationConstraints[1].maxVelocityMetersPerSec);
}

TEST_CASE("Path's file-name constructor appends the extension", "[jsonutils]") {
  GlobalConstraintsGuard guard;

  // Path takes the stem; JsonUtils::LoadPath takes the full file name. Both
  // reach the same document.
  Path fromPath{FixtureAutosDir(), "behavior-parity"};
  Path fromUtils =
      bline::path::JsonPathCodec::LoadPath(FixtureAutosDir(), "behavior-parity.json");

  REQUIRE(fromPath.IsValid());
  REQUIRE(fromPath.GetTranslations().size() ==
          fromUtils.GetTranslations().size());
  RequireNear(fromUtils.GetTranslations()[0].X().value(),
              fromPath.GetTranslations()[0].X().value());
}

// --- Beyond the Java suite -------------------------------------------------

TEST_CASE("A document's own default_global_constraints win over the argument",
          "[jsonutils]") {
  GlobalConstraintsGuard guard;

  Path path = bline::path::JsonPathCodec::LoadPathFromJsonString(
      R"({
        "path_elements": [
          { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
          { "type": "translation", "x_meters": 1.0, "y_meters": 0.0 }
        ],
        "default_global_constraints": {
          "kinematic_constraints": {
            "default_max_velocity_meters_per_sec": 9.5,
            "default_max_acceleration_meters_per_sec2": 9.6,
            "default_max_velocity_deg_per_sec": 950.0,
            "default_max_acceleration_deg_per_sec2": 1950.0,
            "default_end_translation_tolerance_meters": 0.09,
            "default_end_rotation_tolerance_deg": 9.1,
            "default_intermediate_handoff_radius_meters": 0.91
          }
        }
      })",
      DefaultGlobalConstraints{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0});

  RequireNear(9.5, path.GetDefaultGlobalConstraints().maxVelocityMetersPerSec);
}

TEST_CASE("Numeric strings are coerced", "[jsonutils]") {
  TempDir dir;
  // Both lines accept a constraint written as a string, because editors have
  // produced them. Whitespace is trimmed.
  dir.WriteConfig(R"({
      "kinematic_constraints": {
        "default_max_velocity_meters_per_sec": "3.75",
        "default_max_acceleration_meters_per_sec2": "  4.25  "
      }
    })");

  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get());

  RequireNear(3.75, constraints.maxVelocityMetersPerSec);
  RequireNear(4.25, constraints.maxAccelerationMetersPerSec2);
}

TEST_CASE("A non-numeric string falls back and says so", "[jsonutils]") {
  TempDir dir;
  AlertCapture alerts;
  dir.WriteConfig(R"({
      "kinematic_constraints": {
        "default_max_velocity_meters_per_sec": "fast"
      }
    })");

  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get());

  RequireNear(bline::path::JsonPathCodec::FallbackGlobalConstraints().maxVelocityMetersPerSec,
              constraints.maxVelocityMetersPerSec);
  REQUIRE(alerts.Contains("must be numeric"));
}

TEST_CASE("Trailing garbage in a numeric string is rejected", "[jsonutils]") {
  TempDir dir;
  AlertCapture alerts;
  // Java's Double.parseDouble rejects this, so the C++ strtod path checks that
  // the whole token was consumed rather than accepting the leading number.
  dir.WriteConfig(R"({
      "kinematic_constraints": {
        "default_max_velocity_meters_per_sec": "3.5 m/s"
      }
    })");

  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get());

  RequireNear(bline::path::JsonPathCodec::FallbackGlobalConstraints().maxVelocityMetersPerSec,
              constraints.maxVelocityMetersPerSec);
}

TEST_CASE("Element defaults match the Java line", "[jsonutils]") {
  GlobalConstraintsGuard guard;

  Path path = bline::path::JsonPathCodec::LoadPathFromJsonString(
      R"({
        "path_elements": [
          { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
          { "type": "rotation", "rotation_radians": 1.0 },
          { "type": "event_trigger", "lib_key": "k" },
          { "type": "translation", "x_meters": 1.0, "y_meters": 0.0 }
        ]
      })",
      DefaultGlobalConstraints{4.0, 6.0, 720.0, 1440.0, 0.05, 2.0, 0.2});

  const std::vector<bline::path::PathElement>& elements = path.GetPathElements();
  REQUIRE(elements.size() == 4);

  // An absent t_ratio is 0.5, not 0.
  RequireNear(0.5, std::get<RotationTarget>(elements[1]).tRatio);
  RequireNear(0.5, std::get<EventTrigger>(elements[2]).tRatio);
  // An absent profiled_rotation is false, which is the opposite of the
  // RotationTarget constructor's own default. The document wins.
  REQUIRE_FALSE(std::get<RotationTarget>(elements[1]).profiledRotation);
  // An absent handoff radius stays empty rather than becoming zero.
  REQUIRE_FALSE(std::get<TranslationTarget>(elements[0])
                    .intermediateHandoffRadiusMeters.has_value());
}

TEST_CASE("Malformed elements are skipped, not fatal", "[jsonutils]") {
  GlobalConstraintsGuard guard;

  Path path = bline::path::JsonPathCodec::LoadPathFromJsonString(
      R"({
        "path_elements": [
          { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
          { "type": "event_trigger", "t_ratio": 0.5 },
          { "type": "waypoint", "translation_target": { "x_meters": 1.0, "y_meters": 1.0 } },
          "not an object",
          { "type": "unknown_kind" },
          { "type": "translation", "x_meters": 2.0, "y_meters": 0.0 }
        ]
      })",
      DefaultGlobalConstraints{4.0, 6.0, 720.0, 1440.0, 0.05, 2.0, 0.2});

  // An event trigger with no lib_key, a waypoint with no rotation_target, a
  // non-object entry and an unrecognized type are all dropped; the two valid
  // translation targets survive.
  REQUIRE(path.GetPathElements().size() == 2);
  REQUIRE(path.IsValid());
}

TEST_CASE("A document with no path_elements yields an empty, invalid path",
          "[jsonutils]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  Path path = bline::path::JsonPathCodec::LoadPathFromJsonString(
      R"({ "constraints": {} })",
      DefaultGlobalConstraints{4.0, 6.0, 720.0, 1440.0, 0.05, 2.0, 0.2});

  REQUIRE(path.GetPathElements().empty());
  REQUIRE_FALSE(path.IsValid());
}

TEST_CASE("Unparseable JSON throws rather than yielding a silent empty path",
          "[jsonutils]") {
  REQUIRE_THROWS_AS(
      bline::path::JsonPathCodec::LoadPathFromJsonString(
          "{ not json",
          DefaultGlobalConstraints{4.0, 6.0, 720.0, 1440.0, 0.05, 2.0, 0.2}),
      std::runtime_error);
}

TEST_CASE("A missing file throws", "[jsonutils]") {
  TempDir dir;
  REQUIRE_THROWS_AS(bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get()),
                    std::runtime_error);
  REQUIRE_THROWS_AS(bline::path::JsonPathCodec::LoadPath(dir.Get(), "nope.json"),
                    std::runtime_error);
}

TEST_CASE("A ranged constraint entry missing a field is skipped",
          "[jsonutils]") {
  GlobalConstraintsGuard guard;

  Path path = bline::path::JsonPathCodec::LoadPathFromJsonString(
      R"({
        "path_elements": [
          { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
          { "type": "translation", "x_meters": 1.0, "y_meters": 0.0 }
        ],
        "constraints": {
          "max_velocity_meters_per_sec": [
            { "value": 1.0, "start_ordinal": 0 },
            { "value": 2.0, "start_ordinal": 0, "end_ordinal": 1 }
          ]
        }
      })",
      DefaultGlobalConstraints{4.0, 6.0, 720.0, 1440.0, 0.05, 2.0, 0.2});

  PathConstraints constraints = path.GetPathConstraints();
  REQUIRE(constraints.GetMaxVelocityMetersPerSec()->size() == 1);
  RequireNear(2.0, constraints.GetMaxVelocityMetersPerSec()->at(0).value);
}

TEST_CASE("An empty ranged-constraint array leaves the constraint unset",
          "[jsonutils]") {
  GlobalConstraintsGuard guard;

  Path path = bline::path::JsonPathCodec::LoadPathFromJsonString(
      R"({
        "path_elements": [
          { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
          { "type": "translation", "x_meters": 1.0, "y_meters": 0.0 }
        ],
        "constraints": { "max_velocity_meters_per_sec": [] }
      })",
      DefaultGlobalConstraints{4.0, 6.0, 720.0, 1440.0, 0.05, 2.0, 0.2});

  REQUIRE_FALSE(
      path.GetPathConstraints().GetMaxVelocityMetersPerSec().has_value());
}

TEST_CASE("A JSON null is treated as absent", "[jsonutils]") {
  TempDir dir;
  AlertCapture alerts;
  dir.WriteConfig(R"({
      "kinematic_constraints": {
        "default_max_velocity_meters_per_sec": null
      },
      "elsewhere": {
        "max_velocity_meters_per_sec": 2.75
      }
    })");

  // The null does not satisfy the lookup, so the recursive stage finds the real
  // value further down instead of stopping at the null.
  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get());
  RequireNear(2.75, constraints.maxVelocityMetersPerSec);
}

// --- The one place the two lines can disagree ------------------------------

TEST_CASE("An ambiguous document resolves in sorted key order", "[jsonutils]") {
  TempDir dir;
  // Two sibling objects tie on score, so the winner is whichever the search
  // visits first -- and neither line visits in document order. This line walks a
  // std::map, so "alpha" comes before "bb" and wins. The Java line walks a
  // HashMap, which for exactly these two keys yields [bb, alpha], so it picks
  // the other one.
  //
  // The key pair is chosen to make that visible. Most pairs happen to agree,
  // which is precisely why this is worth pinning: a document like this is
  // malformed input rather than anything either editor writes, but if it ever
  // shows up the two lines will quietly disagree, and the disagreement is
  // deterministic rather than flaky.
  //
  // JsonUtilsBehaviorTest.ambiguousDocumentsResolveDifferentlyFromTheCppLine
  // holds the other half of this.
  dir.WriteConfig(R"({
      "bb": { "max_velocity_meters_per_sec": 1.0 },
      "alpha": { "max_velocity_meters_per_sec": 2.0 }
    })");

  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get());

  RequireNear(2.0, constraints.maxVelocityMetersPerSec);
}

TEST_CASE("The best-scoring object wins regardless of position", "[jsonutils]") {
  TempDir dir;
  // "sparse" sorts before "rich" and carries one wanted key; "rich" carries
  // three. Scoring, not ordering, decides, so ordering only matters on a tie.
  dir.WriteConfig(R"({
      "sparse": { "max_velocity_meters_per_sec": 1.0 },
      "rich": {
        "max_velocity_meters_per_sec": 8.0,
        "max_acceleration_meters_per_sec2": 8.5,
        "max_velocity_deg_per_sec": 800.0
      }
    })");

  DefaultGlobalConstraints constraints =
      bline::path::JsonPathCodec::LoadGlobalConstraints(dir.Get());

  RequireNear(8.0, constraints.maxVelocityMetersPerSec);
  RequireNear(8.5, constraints.maxAccelerationMetersPerSec2);
  RequireNear(800.0, constraints.maxVelocityDegPerSec);
}
