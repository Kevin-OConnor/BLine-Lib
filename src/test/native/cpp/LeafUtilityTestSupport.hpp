// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <cmath>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "bline/FlippingUtil.hpp"

namespace bline::testsupport {

/**
 * Saves and restores FlippingUtil's three process-global settings.
 *
 * Catch2 runs every test in one process, so a test that changes the symmetry type
 * or a field dimension and does not put it back corrupts every test after it. The
 * Java suite has the same hazard and handles it with `@AfterEach`; this is the
 * same discipline with a destructor.
 */
class FieldConfigGuard {
 public:
  FieldConfigGuard()
      : m_symmetry{FlippingUtil::GetSymmetryType()},
        m_fieldSizeX{FlippingUtil::GetFieldSizeX()},
        m_fieldSizeY{FlippingUtil::GetFieldSizeY()} {}

  ~FieldConfigGuard() {
    FlippingUtil::SetSymmetryType(m_symmetry);
    FlippingUtil::SetFieldSizeX(m_fieldSizeX);
    FlippingUtil::SetFieldSizeY(m_fieldSizeY);
  }

  FieldConfigGuard(const FieldConfigGuard&) = delete;
  FieldConfigGuard& operator=(const FieldConfigGuard&) = delete;
  FieldConfigGuard(FieldConfigGuard&&) = delete;
  FieldConfigGuard& operator=(FieldConfigGuard&&) = delete;

 private:
  FlippingUtil::FieldSymmetry m_symmetry;
  double m_fieldSizeX;
  double m_fieldSizeY;
};

/**
 * Tolerance for values the two lines reach through different libm calls.
 *
 * Measured, not guessed. Run against the current fixture with this set to 0.0,
 * exactly one of 1325 assertions fails: the diagonal acceleration case, where
 * Java's Math.sin(atan2(5, 5)) and MSVC's std::sin of the same argument differ by
 * two units in the last place, about 2.5e-16 relative. Everything else -- every
 * flip, every mirror, every clamp, every other rate-limiter case -- is bit-exact.
 *
 * 1e-12 is therefore roughly four thousand times the only observed disagreement,
 * which leaves room for the other platforms' libm without leaving room for a real
 * behavioral divergence. CPP_PORT_PLAN.md section 7 asks for 1e-9 as a starting
 * point and for any loosening to be explained; this is tighter than that, and the
 * number above is why.
 */
inline constexpr double kParityTolerance = 1e-12;

/**
 * Asserts that `actual` matches a value produced by the Java line.
 *
 * NaN matches NaN, signed zeros must agree in sign, and anything else must be
 * within `kParityTolerance` relatively or absolutely. The signed-zero check is
 * not pedantry: the Math.clamp and Math.min/max records exist precisely because
 * -0.0 is where std::clamp, std::fmin and std::fmax part company with Java.
 */
inline void RequireMatchesJava(double expected, double actual) {
  if (std::isnan(expected)) {
    REQUIRE(std::isnan(actual));
    return;
  }
  REQUIRE_FALSE(std::isnan(actual));
  if (expected == actual) {
    REQUIRE(std::signbit(expected) == std::signbit(actual));
    return;
  }
  REQUIRE_THAT(actual,
               Catch::Matchers::WithinRel(expected, kParityTolerance) ||
                   Catch::Matchers::WithinAbs(expected, kParityTolerance));
}

}  // namespace bline::testsupport
