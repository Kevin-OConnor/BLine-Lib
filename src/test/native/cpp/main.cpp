// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// Catch2 entry point, taken from wpilibsuite/vendor-template branch 2027. WPILib
// 2027 drives native tests through the Gradle `google-test` plugin's test-suite
// model but links Catch2 as the framework.

#include <string_view>

#include <catch2/catch_session.hpp>
#include <wpi/hal/HAL.h>

namespace {

bool IsCatchListCommand(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) {
    std::string_view arg{argv[i]};
    if (arg == "--list-tests" || arg == "--list-tags" ||
        arg == "--list-reporters" || arg == "--list-listeners") {
      return true;
    }
  }
  return false;
}

}  // namespace

int main(int argc, char** argv) {
  if (!IsCatchListCommand(argc, argv)) {
    HAL_Initialize();
  }

  auto session = Catch::Session();

  session.configData().allowZeroTests = true;

  return session.run(argc, argv);
}
