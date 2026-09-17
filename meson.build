# The C++ line needs C++23: std::expected in JsonUtils.cpp, std::format in
# Alerts.hpp. meson picks the first cpp_std value the compiler accepts, which
# matters because MSVC has no `/std:c++23` -- its C++23 support is behind
# `/std:c++latest`, which is what meson's 'c++latest' selects.
project('robotpy-bline', ['cpp'],
        default_options: ['warning_level=1', 'cpp_std=c++23,c++latest',
                          'b_colorout=auto', 'optimization=2', 'b_pie=true'])

# Stage one: semiwrap declares `bline_sources` and `bline_deps` from the
# [tool.semiwrap.extension_modules."bline._bline"] config, having already
# generated the pybind11 wrappers for each header.
subdir('semiwrap')

# BLine's C++ line is part of this repository rather than a downloaded binary,
# so it compiles straight into the extension module. These are every translation
# unit except FollowPath.cpp and BLineCommands.cpp, which need Commands v2; see
# scan_headers_ignore in pyproject.toml.
bline_sources += files(
  # The module entry point, which also hand-binds the couple of things in
  # bline/Alerts.hpp that the autowrapper cannot reach.
  'bline/bline.cpp',

  'src/main/native/cpp/Alerts.cpp',
  'src/main/native/cpp/BLineField.cpp',
  'src/main/native/cpp/ChassisRateLimiter.cpp',
  'src/main/native/cpp/FlippingUtil.cpp',
  'src/main/native/cpp/JsonUtils.cpp',
  'src/main/native/cpp/Path.cpp',
)

# Stage two: build and install the extension module itself.
subdir('semiwrap/modules')
