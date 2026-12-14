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
# unit except the two commands/ adapters, which need Commands v2; see
# scan_headers_ignore in pyproject.toml. The engine they adapt is included,
# so the Python line gets the real tracking loop rather than a reimplementation.
bline_sources += files(
  # The module entry point, which also hand-binds the couple of things in
  # bline/Alerts.hpp that the autowrapper cannot reach.
  'bline/bline.cpp',

  'src/main/native/cpp/Alerts.cpp',
  'src/main/native/cpp/field/BLineField.cpp',
  'src/main/native/cpp/field/FlippingUtil.cpp',
  'src/main/native/cpp/following/Follower.cpp',
  'src/main/native/cpp/following/FollowerSession.cpp',
  'src/main/native/cpp/following/HolonomicController.cpp',
  'src/main/native/cpp/following/HolonomicRateLimiter.cpp',
  'src/main/native/cpp/following/RotationProgress.cpp',
  'src/main/native/cpp/following/TankController.cpp',
  'src/main/native/cpp/following/TankRateLimiter.cpp',
  'src/main/native/cpp/following/TranslationGuidance.cpp',
  'src/main/native/cpp/following/TranslationProgress.cpp',
  'src/main/native/cpp/path/JsonPathCodec.cpp',
  'src/main/native/cpp/path/Path.cpp',
  'src/main/native/cpp/path/PreparedPath.cpp',
)

# The follower's internal headers are not in the installed include tree -- that
# is how the C++ line keeps them package-private -- so the sources that include
# them need their directory on the search path.
bline_deps += declare_dependency(
  include_directories: include_directories('src/main/native/cpp/following'),
)

# Stage two: build and install the extension module itself.
subdir('semiwrap/modules')
