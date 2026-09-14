// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include <catch2/catch_test_macros.hpp>

#include "bline/BLine.hpp"

TEST_CASE("The test suite links against the BLine library", "[linkage]") {
  // Placeholder coverage: its real job is to prove that the test suite compiles,
  // links against the BLine component and runs on every published platform.
  REQUIRE(bline::IsLinked());
}
