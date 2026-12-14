// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include <cmath>
#include <stdexcept>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "bline/following/HolonomicRateLimiter.hpp"

using namespace wpi::units::literals;  // NOLINT(build/namespaces)

using bline::following::HolonomicRateLimiter::Limit;
using wpi::math::ChassisVelocities;

namespace {

constexpr double kEpsilon = 1e-12;

void RequireNear(double expected, double actual) {
  REQUIRE_THAT(actual, Catch::Matchers::WithinAbs(expected, kEpsilon));
}

}  // namespace

TEST_CASE("Speeds inside every limit pass through unchanged",
          "[ratelimiter]") {
  ChassisVelocities out = Limit(ChassisVelocities{1.0_mps, 0.5_mps, 0.3_rad_per_s},
                                ChassisVelocities{1.0_mps, 0.5_mps, 0.3_rad_per_s},
                                0.02, 4.0, 8.0, 5.0, 6.28);
  RequireNear(1.0, out.vx.value());
  RequireNear(0.5, out.vy.value());
  RequireNear(0.3, out.omega.value());
}

TEST_CASE("Translational velocity limiting scales the vector, preserving its "
          "direction",
          "[ratelimiter]") {
  // dt of zero isolates the velocity phase from the acceleration phase.
  ChassisVelocities out = Limit(ChassisVelocities{6.0_mps, 8.0_mps, 0.0_rad_per_s},
                                ChassisVelocities{}, 0.0, 4.0, 8.0, 5.0, 6.28);
  // hypot(6, 8) is 10, so everything scales by one half and the heading holds.
  RequireNear(3.0, out.vx.value());
  RequireNear(4.0, out.vy.value());
  RequireNear(5.0, std::hypot(out.vx.value(), out.vy.value()));
}

TEST_CASE("Translational velocity limiting uses a strict comparison",
          "[ratelimiter]") {
  // hypot(3, 4) is exactly 5.0, and the Java line tests `> max`, so a speed
  // sitting exactly on the limit must not be rescaled.
  ChassisVelocities out = Limit(ChassisVelocities{3.0_mps, 4.0_mps, 0.0_rad_per_s},
                                ChassisVelocities{}, 0.0, 4.0, 8.0, 5.0, 6.28);
  REQUIRE(out.vx.value() == 3.0);
  REQUIRE(out.vy.value() == 4.0);
}

TEST_CASE("Angular velocity is clamped in both directions", "[ratelimiter]") {
  RequireNear(6.28, Limit(ChassisVelocities{0.0_mps, 0.0_mps, 20.0_rad_per_s},
                          ChassisVelocities{}, 0.0, 4.0, 8.0, 5.0, 6.28)
                        .omega.value());
  RequireNear(-6.28, Limit(ChassisVelocities{0.0_mps, 0.0_mps, -20.0_rad_per_s},
                           ChassisVelocities{}, 0.0, 4.0, 8.0, 5.0, 6.28)
                         .omega.value());
}

TEST_CASE("Velocity limiting is disabled unless both caps are positive",
          "[ratelimiter]") {
  // The Java line guards the whole velocity phase on both caps at once, so a
  // non-positive angular cap also disables translational scaling.
  for (double angularCap : {0.0, -1.0}) {
    ChassisVelocities out =
        Limit(ChassisVelocities{50.0_mps, 0.0_mps, 50.0_rad_per_s},
              ChassisVelocities{}, 0.0, 4.0, 8.0, 5.0, angularCap);
    REQUIRE(out.vx.value() == 50.0);
    REQUIRE(out.omega.value() == 50.0);
  }
  for (double translationalCap : {0.0, -1.0}) {
    ChassisVelocities out =
        Limit(ChassisVelocities{50.0_mps, 0.0_mps, 50.0_rad_per_s},
              ChassisVelocities{}, 0.0, 4.0, 8.0, translationalCap, 6.28);
    REQUIRE(out.vx.value() == 50.0);
    REQUIRE(out.omega.value() == 50.0);
  }
}

TEST_CASE("A non-positive dt skips acceleration limiting entirely",
          "[ratelimiter]") {
  for (double dt : {0.0, -0.02}) {
    ChassisVelocities out =
        Limit(ChassisVelocities{10.0_mps, 0.0_mps, 0.0_rad_per_s},
              ChassisVelocities{1.0_mps, 1.0_mps, 1.0_rad_per_s}, dt, 4.0, 8.0,
              5.0, 6.28);
    // Velocity limiting still applied; nothing was pulled back toward the
    // previous speeds.
    RequireNear(5.0, out.vx.value());
    RequireNear(0.0, out.vy.value());
  }
}

TEST_CASE("Translational acceleration limiting holds the direction of the "
          "velocity change",
          "[ratelimiter]") {
  ChassisVelocities out = Limit(ChassisVelocities{5.0_mps, 5.0_mps, 0.0_rad_per_s},
                                ChassisVelocities{}, 0.02, 4.0, 8.0, 9.0, 6.28);
  // The requested change is 7.07 m/s in 20ms, far past the 4 m/s^2 cap, so the
  // output is 4 * 0.02 = 0.08 m/s along the 45 degree diagonal.
  RequireNear(0.08, std::hypot(out.vx.value(), out.vy.value()));
  RequireNear(out.vx.value(), out.vy.value());
}

TEST_CASE("Angular acceleration is limited in both directions",
          "[ratelimiter]") {
  RequireNear(0.16, Limit(ChassisVelocities{0.0_mps, 0.0_mps, 20.0_rad_per_s},
                          ChassisVelocities{}, 0.02, 4.0, 8.0, 5.0, 100.0)
                        .omega.value());
  RequireNear(-0.16, Limit(ChassisVelocities{0.0_mps, 0.0_mps, -20.0_rad_per_s},
                           ChassisVelocities{}, 0.02, 4.0, 8.0, 5.0, 100.0)
                         .omega.value());
}

TEST_CASE("A zero velocity delta leaves the speeds alone", "[ratelimiter]") {
  // theta comes from atan2(0, 0), which is 0, but the obtainable acceleration is
  // also 0, so the direction it picks cannot matter.
  ChassisVelocities last{1.0_mps, 1.0_mps, 1.0_rad_per_s};
  ChassisVelocities out = Limit(last, last, 0.02, 4.0, 8.0, 5.0, 6.28);
  REQUIRE(out.vx.value() == 1.0);
  REQUIRE(out.vy.value() == 1.0);
  REQUIRE(out.omega.value() == 1.0);
}

TEST_CASE("A zero acceleration cap pins the output to the previous speeds",
          "[ratelimiter]") {
  // The angular half of this makes the clamp bounds -0.0 and +0.0. That is
  // legal for std::clamp -- the bounds are not inverted -- and a zero cap is a
  // legitimate "hold the previous speeds" request, so it must not be rejected
  // along with the genuinely negative caps below.
  ChassisVelocities out = Limit(ChassisVelocities{1.0_mps, 1.0_mps, 5.0_rad_per_s},
                                ChassisVelocities{}, 0.02, 0.0, 0.0, 5.0, 6.28);
  RequireNear(0.0, out.vx.value());
  RequireNear(0.0, out.vy.value());
  RequireNear(0.0, out.omega.value());
}

TEST_CASE("A negative acceleration cap is rejected rather than undefined",
          "[ratelimiter]") {
  // A negative cap would invert std::clamp's bounds, which is undefined
  // behavior, so Limit checks its caps instead of walking into it. Java's
  // Math.clamp throws on the same inputs. See CPP_PORT_PLAN.md D7: constraints
  // are validated when a Path is built, so reaching this is a programming
  // error, not a match-time condition.
  REQUIRE_THROWS_AS(Limit(ChassisVelocities{1.0_mps, 0.0_mps, 0.0_rad_per_s},
                          ChassisVelocities{}, 0.02, -1.0, 8.0, 5.0, 6.28),
                    std::invalid_argument);
  REQUIRE_THROWS_AS(Limit(ChassisVelocities{1.0_mps, 0.0_mps, 0.0_rad_per_s},
                          ChassisVelocities{}, 0.02, 4.0, -1.0, 5.0, 6.28),
                    std::invalid_argument);
}

TEST_CASE("The input is not modified", "[ratelimiter]") {
  // The Java line writes the clamped omega back through its parameter. This one
  // takes a const reference; the header explains why that is unobservable.
  ChassisVelocities desired{0.0_mps, 0.0_mps, 20.0_rad_per_s};
  ChassisVelocities out =
      Limit(desired, ChassisVelocities{}, 0.02, 4.0, 8.0, 5.0, 6.28);
  REQUIRE(desired.omega.value() == 20.0);
  RequireNear(0.16, out.omega.value());
}
