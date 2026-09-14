// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include <cmath>
#include <limits>
#include <stdexcept>

#include <catch2/catch_test_macros.hpp>

#include "bline/detail/JavaMath.hpp"

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

/**
 * Launders a value through memory so the optimizer cannot constant-fold the call
 * that consumes it.
 *
 * Without this, every assertion below with literal arguments is evaluated by the
 * constexpr interpreter and proves nothing about the code the compiler actually
 * emits. That is not hypothetical: the release build once disagreed with the
 * debug build about Max(+0.0, -0.0), because MSVC contracted the comparison into
 * a maxsd, and these tests all passed anyway while the cross-language fixture
 * was the only thing that caught it.
 */
double Opaque(double value) {
  volatile double sink = value;
  return sink;
}

/** Exact equality that also distinguishes -0.0 from +0.0. */
bool Identical(double a, double b) {
  if (std::isnan(a) || std::isnan(b)) {
    return std::isnan(a) && std::isnan(b);
  }
  return a == b && std::signbit(a) == std::signbit(b);
}

}  // namespace

// The cross-language fixture already pins these against the values Java produces.
// What it cannot carry is the behavior on inputs where Java throws, and it cannot
// show why these helpers exist at all, so both are covered here.

TEST_CASE("Compare orders signed zeros and NaN the way Double.compare does",
          "[javamath]") {
  using bline::detail::Compare;

  REQUIRE(Compare(Opaque(-0.0), Opaque(0.0)) == -1);
  REQUIRE(Compare(Opaque(0.0), Opaque(-0.0)) == 1);
  REQUIRE(Compare(Opaque(0.0), Opaque(0.0)) == 0);
  REQUIRE(Compare(Opaque(-0.0), Opaque(-0.0)) == 0);
  REQUIRE(Compare(Opaque(1.0), Opaque(2.0)) == -1);
  REQUIRE(Compare(Opaque(2.0), Opaque(1.0)) == 1);
  // NaN sorts above everything, including positive infinity, and equals itself.
  REQUIRE(Compare(Opaque(kNaN), Opaque(kInf)) == 1);
  REQUIRE(Compare(Opaque(kInf), Opaque(kNaN)) == -1);
  REQUIRE(Compare(Opaque(kNaN), Opaque(kNaN)) == 0);
}

TEST_CASE("Min and Max propagate NaN, unlike std::fmin and std::fmax",
          "[javamath]") {
  using bline::detail::Max;
  using bline::detail::Min;

  REQUIRE(std::isnan(Min(Opaque(kNaN), Opaque(1.0))));
  REQUIRE(std::isnan(Min(Opaque(1.0), Opaque(kNaN))));
  REQUIRE(std::isnan(Max(Opaque(kNaN), Opaque(1.0))));
  REQUIRE(std::isnan(Max(Opaque(1.0), Opaque(kNaN))));

  // This is the divergence, stated as a test so it cannot be quietly "fixed"
  // back to the standard-library spelling.
  REQUIRE_FALSE(std::isnan(std::fmin(Opaque(kNaN), Opaque(1.0))));
  REQUIRE_FALSE(std::isnan(std::fmax(Opaque(kNaN), Opaque(1.0))));
}

TEST_CASE("Min and Max distinguish signed zeros at run time", "[javamath]") {
  using bline::detail::Max;
  using bline::detail::Min;

  // Every argument goes through Opaque: this is the case the optimizer breaks,
  // so it has to be the optimized code under test.
  REQUIRE(Identical(Min(Opaque(-0.0), Opaque(0.0)), -0.0));
  REQUIRE(Identical(Min(Opaque(0.0), Opaque(-0.0)), -0.0));
  REQUIRE(Identical(Max(Opaque(-0.0), Opaque(0.0)), 0.0));
  REQUIRE(Identical(Max(Opaque(0.0), Opaque(-0.0)), 0.0));
  REQUIRE(Identical(Min(Opaque(-0.0), Opaque(-0.0)), -0.0));
  REQUIRE(Identical(Max(Opaque(-0.0), Opaque(-0.0)), -0.0));

  // And the composition that actually failed: Clamp routes both zeros through
  // Max and then Min.
  REQUIRE(Identical(bline::detail::Clamp(Opaque(0.0), Opaque(-0.0), Opaque(0.0)),
                    0.0));
  REQUIRE(Identical(bline::detail::Clamp(Opaque(-0.0), Opaque(-0.0), Opaque(0.0)),
                    -0.0));
}

TEST_CASE("Clamp rejects the bounds Math.clamp rejects", "[javamath]") {
  using bline::detail::Clamp;

  // std::clamp is undefined behavior on each of these. Math.clamp throws, so
  // this does too; see CPP_PORT_PLAN.md D7 for why that is the right call here.
  REQUIRE_THROWS_AS(Clamp(Opaque(0.0), Opaque(1.0), Opaque(-1.0)),
                    std::invalid_argument);
  REQUIRE_THROWS_AS(Clamp(Opaque(0.0), Opaque(kNaN), Opaque(1.0)),
                    std::invalid_argument);
  REQUIRE_THROWS_AS(Clamp(Opaque(0.0), Opaque(0.0), Opaque(kNaN)),
                    std::invalid_argument);
  // +0.0 as a lower bound with -0.0 as an upper bound is inverted under the
  // total order Double.compare imposes, even though 0.0 == -0.0.
  REQUIRE_THROWS_AS(Clamp(Opaque(0.0), Opaque(0.0), Opaque(-0.0)),
                    std::invalid_argument);
}

TEST_CASE("Clamp accepts the bounds Math.clamp accepts", "[javamath]") {
  using bline::detail::Clamp;

  REQUIRE(Clamp(Opaque(5.0), Opaque(0.0), Opaque(10.0)) == 5.0);
  REQUIRE(Clamp(Opaque(-5.0), Opaque(0.0), Opaque(10.0)) == 0.0);
  REQUIRE(Clamp(Opaque(15.0), Opaque(0.0), Opaque(10.0)) == 10.0);
  // Equal bounds are legal and pin the result.
  REQUIRE(Clamp(Opaque(1.0), Opaque(2.0), Opaque(2.0)) == 2.0);
  REQUIRE(Identical(Clamp(Opaque(1.0), Opaque(0.0), Opaque(0.0)), 0.0));
  // -0.0 below +0.0 is in order, so this is legal rather than an error. It is
  // the bound pair ChassisRateLimiter produces from a zero acceleration cap.
  REQUIRE(Identical(Clamp(Opaque(3.0), Opaque(-0.0), Opaque(0.0)), 0.0));
  REQUIRE(Identical(Clamp(Opaque(-3.0), Opaque(-0.0), Opaque(0.0)), -0.0));
  // A NaN value propagates rather than raising.
  REQUIRE(std::isnan(Clamp(Opaque(kNaN), Opaque(0.0), Opaque(10.0))));
}

TEST_CASE("Clamp is usable at compile time", "[javamath]") {
  // Everything above runs at runtime. This pins the constexpr contract, which is
  // what lets the helpers sit on the hot path without costing anything.
  static_assert(bline::detail::Clamp(15.0, 0.0, 10.0) == 10.0);
  static_assert(bline::detail::Min(1.0, 2.0) == 1.0);
  static_assert(bline::detail::Max(1.0, 2.0) == 2.0);
  static_assert(bline::detail::Compare(-0.0, 0.0) == -1);
  SUCCEED();
}
