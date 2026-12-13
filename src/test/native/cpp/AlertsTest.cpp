// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// The library's diagnostics go to wpi::util::Alert. These cases pin the parts of
// that choice which are not obvious from the call sites: that the alerts reach
// the backend at all with nothing else started, that repeating a diagnostic
// updates one entry instead of accumulating, and that the urgency levels are
// what the Path call sites intended.

#include <cstdint>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "BLineTestSupport.hpp"
#include "bline/Alerts.hpp"
#include "bline/path/Path.hpp"

using bline::ClearAlerts;
using bline::path::Path;
using bline::path::PathConstraints;
using bline::path::RotationTarget;
using bline::path::TranslationTarget;
using bline::testsupport::ActiveAlerts;
using bline::testsupport::AlertCapture;
using bline::testsupport::CapturedAlert;
using bline::testsupport::GlobalConstraintsGuard;
using bline::testsupport::kTestGlobals;
using wpi::math::Rotation2d;
using wpi::util::Alert;

TEST_CASE("Alerts reach the backend with nothing else started", "[alerts]") {
  AlertCapture alerts;

  // No NetworkTables, no dashboard, no robot program: the alert backend lives in
  // wpiutil and works on its own. That is the whole reason diagnostics go here
  // rather than to a logger nobody reads during a match.
  bline::detail::RaiseAlert("test-smoke", Alert::Level::LOW, "a smoke alert");

  REQUIRE(alerts.Contains("a smoke alert"));
  REQUIRE(alerts.LevelOf("a smoke alert") == Alert::Level::LOW);
}

TEST_CASE("Alerts are published under the BLine group", "[alerts]") {
  AlertCapture alerts;

  bline::detail::RaiseAlert("test-group", Alert::Level::LOW, "grouped");

  // ActiveAlerts filters on the group, so finding it here is the assertion.
  REQUIRE(alerts.Contains("grouped"));
}

TEST_CASE("Repeating a diagnostic updates one alert rather than accumulating",
          "[alerts]") {
  AlertCapture alerts;

  bline::detail::RaiseAlert("test-repeat", Alert::Level::MEDIUM, "first detail");
  bline::detail::RaiseAlert("test-repeat", Alert::Level::MEDIUM, "second detail");

  // Same id, so the text moves on and there is still exactly one entry. Creating
  // a second alert with the same group and id would have been rejected by the
  // backend anyway, which is why the registry is keyed by id.
  std::vector<CapturedAlert> active = alerts.All();
  REQUIRE(active.size() == 1);
  REQUIRE(active[0].text == "second detail");
}

TEST_CASE("Distinct ids produce distinct alerts", "[alerts]") {
  AlertCapture alerts;

  bline::detail::RaiseAlert("test-a", Alert::Level::LOW, "alert a");
  bline::detail::RaiseAlert("test-b", Alert::Level::HIGH, "alert b");

  REQUIRE(alerts.All().size() == 2);
  REQUIRE(alerts.LevelOf("alert a") == Alert::Level::LOW);
  REQUIRE(alerts.LevelOf("alert b") == Alert::Level::HIGH);
}

TEST_CASE("Formatted alerts carry their arguments", "[alerts]") {
  AlertCapture alerts;

  bline::detail::RaiseAlert("test-format", Alert::Level::LOW,
                            "ordinal {} value {}", 3, 1.5);

  REQUIRE(alerts.Contains("ordinal 3 value 1.5"));
}

TEST_CASE("ClearAlerts destroys the backend alerts rather than hiding them",
          "[alerts]") {
  AlertCapture alerts;

  const std::int32_t before = WPI_GetNumAlerts();

  bline::detail::RaiseAlert("test-clear", Alert::Level::LOW, "transient");
  REQUIRE(alerts.Contains("transient"));
  REQUIRE(WPI_GetNumAlerts() == before + 1);

  ClearAlerts();
  REQUIRE_FALSE(alerts.Contains("transient"));

  // The count returning to where it started is the part that matters: the alert
  // was released through CloseAlertHandle, not merely deactivated or abandoned.
  REQUIRE(WPI_GetNumAlerts() == before);

  // And the id is reusable, which it would not be if the backend still held the
  // old one -- WPI_CreateAlert rejects a duplicate group and id.
  bline::detail::RaiseAlert("test-clear", Alert::Level::LOW, "again");
  REQUIRE(alerts.Contains("again"));
}

TEST_CASE("Building an unfollowable path is silent", "[alerts]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  // Construction and validation no longer raise anything. Upstream moved
  // validation onto a fresh snapshot taken at each execution, so a dashboard
  // that polls IsValid(), or a test that asks, would otherwise fill the alert
  // group with conditions nobody is acting on. The HIGH alert for a path that
  // cannot be followed is raised where it matters, by the follower refusing to
  // initialize; FollowerTest.cpp covers that.
  Path path{{RotationTarget{Rotation2d{}, 0.5}}, std::nullopt, kTestGlobals};
  REQUIRE_FALSE(path.IsValid());

  REQUIRE(alerts.Texts().empty());
}

TEST_CASE("A constraint the library worked around raises a MEDIUM alert",
          "[alerts]") {
  GlobalConstraintsGuard guard;
  AlertCapture alerts;

  // The path still runs, just against the global limit, so this is the milder
  // of the two levels.
  Path path{{TranslationTarget{1.0, 0.0}},
            PathConstraints{}
                .SetMaxVelocityMetersPerSec(1.0)
                .SetMinVelocityMetersPerSec(2.0),
            kTestGlobals};
  (void)path.GetPathElementsWithConstraints();

  REQUIRE(alerts.LevelOf("Path constraint conflict") == Alert::Level::MEDIUM);
}
