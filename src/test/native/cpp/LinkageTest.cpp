// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include <catch2/catch_test_macros.hpp>

#include "bline/BLine.hpp"

TEST_CASE("The test suite links against the BLine library", "[linkage]") {
  // Deliberately reaches through the umbrella header and calls an out-of-line
  // symbol from each translation unit in the library. Its real job is to prove
  // that the suite compiles, links against the BLine component and runs on every
  // published platform; a header-only assertion would prove none of that.
  REQUIRE(bline::field::FlippingUtil::GetFieldSizeX() > 0.0);
  REQUIRE(bline::following::HolonomicRateLimiter::Limit({}, {}, 0.02, 4.0, 8.0, 5.0, 6.28)
              .vx.value() == 0.0);
}
