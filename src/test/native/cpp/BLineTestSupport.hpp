// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <wpi/util/Alert.h>
#include <wpi/util/string.hpp>

#include "bline/Alerts.hpp"
#include "bline/field/FlippingUtil.hpp"
#include "bline/path/Path.hpp"

namespace bline::testsupport {

// The library moved into per-domain namespaces upstream; the helpers below read
// better with the two they touch brought in rather than qualified at every use.
namespace FlippingUtil = bline::field::FlippingUtil;
using bline::path::DefaultGlobalConstraints;
using bline::path::Path;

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

/**
 * Saves and restores Path's process-global default constraints.
 *
 * Every Path constructor writes these, so a test that builds a Path leaves them
 * changed for every test after it -- including tests that expect none to be set
 * at all. That is the CPP_PORT_PLAN.md D3 hazard showing up in practice, and it
 * is the reason this guard exists rather than being optional hygiene.
 */
class GlobalConstraintsGuard {
 public:
  GlobalConstraintsGuard()
      : m_previous{Path::GetDefaultGlobalConstraintsOrEmpty()} {}

  ~GlobalConstraintsGuard() {
    if (m_previous) {
      Path::SetDefaultGlobalConstraints(*m_previous);
    }
    // There is deliberately no way to put the globals back to "never set": the
    // library has no API for it, because no robot program would want one. Tests
    // that need the unset state have to run before anything sets it, which is
    // why RequiresUnsetGlobals below is spelled as a check rather than a reset.
  }

  GlobalConstraintsGuard(const GlobalConstraintsGuard&) = delete;
  GlobalConstraintsGuard& operator=(const GlobalConstraintsGuard&) = delete;
  GlobalConstraintsGuard(GlobalConstraintsGuard&&) = delete;
  GlobalConstraintsGuard& operator=(GlobalConstraintsGuard&&) = delete;

 private:
  std::optional<DefaultGlobalConstraints> m_previous;
};

/** One active alert, as a dashboard would see it. */
struct CapturedAlert {
  std::string text;
  wpi::util::Alert::Level level;
};

/**
 * Every alert the library currently has raised.
 *
 * Reads the wpiutil alert backend directly rather than going through anything
 * BLine owns, so a test is checking what a dashboard would actually show. Alerts
 * from other groups are filtered out, as are inactive ones.
 */
inline std::vector<CapturedAlert> ActiveAlerts() {
  std::vector<CapturedAlert> alerts;

  std::int32_t capacity = WPI_GetNumAlerts();
  if (capacity <= 0) {
    return alerts;
  }

  std::vector<WPI_AlertInfo> infos(static_cast<std::size_t>(capacity));
  // The count and the fill are not guaranteed to agree, so the number actually
  // written is the lesser of the two -- and that is also what must be handed
  // back to WPI_FreeAlerts.
  std::int32_t filled = std::min(WPI_GetAlerts(infos.data(), capacity), capacity);
  if (filled < 0) {
    filled = 0;
  }

  for (std::int32_t i = 0; i < filled; ++i) {
    const WPI_AlertInfo& info = infos[static_cast<std::size_t>(i)];
    if (wpi::util::to_string_view(&info.group) == kAlertGroup &&
        info.activeStartTime != 0) {
      alerts.push_back(
          CapturedAlert{std::string{wpi::util::to_string_view(&info.text)},
                        static_cast<wpi::util::Alert::Level>(info.level)});
    }
  }

  WPI_FreeAlerts(infos.data(), filled);
  return alerts;
}

/** Just the texts of ActiveAlerts(). */
inline std::vector<std::string> ActiveAlertTexts() {
  std::vector<std::string> texts;
  for (const CapturedAlert& alert : ActiveAlerts()) {
    texts.push_back(alert.text);
  }
  return texts;
}

/**
 * Clears BLine's alerts on the way in and on the way out.
 *
 * Alerts persist by design, so without this a test asserting that a diagnostic
 * did *not* fire would be reading one left behind by an earlier test. Clearing
 * on the way out keeps the failure output of later tests honest too.
 *
 * This is the Alert-era replacement for the handler the Java suite attaches to
 * java.util.logging.
 */
class AlertCapture {
 public:
  AlertCapture() { ClearAlerts(); }
  ~AlertCapture() { ClearAlerts(); }

  AlertCapture(const AlertCapture&) = delete;
  AlertCapture& operator=(const AlertCapture&) = delete;
  AlertCapture(AlertCapture&&) = delete;
  AlertCapture& operator=(AlertCapture&&) = delete;

  /** Every alert active right now, by text. */
  std::vector<std::string> Texts() const { return ActiveAlertTexts(); }

  /** Every alert active right now, with its level. */
  std::vector<CapturedAlert> All() const { return ActiveAlerts(); }

  /** The level of the first active alert whose text contains `fragment`. */
  std::optional<wpi::util::Alert::Level> LevelOf(
      std::string_view fragment) const {
    for (const CapturedAlert& alert : ActiveAlerts()) {
      if (alert.text.find(fragment) != std::string::npos) {
        return alert.level;
      }
    }
    return std::nullopt;
  }

  /** Whether any active alert's text contains `fragment`. */
  bool Contains(std::string_view fragment) const {
    for (const std::string& text : ActiveAlertTexts()) {
      if (text.find(fragment) != std::string::npos) {
        return true;
      }
    }
    return false;
  }
};

/** The global constraints the Java PathTest and PathConstraintsTest share. */
inline const DefaultGlobalConstraints kTestGlobals{5.0,  6.0, 700.0, 1400.0,
                                                  0.05, 2.0, 0.2};

}  // namespace bline::testsupport
