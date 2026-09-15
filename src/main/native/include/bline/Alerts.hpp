// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <format>
#include <string>
#include <string_view>
#include <utility>

#include <wpi/util/Alert.hpp>

/**
 * Where the library's diagnostics go: `wpi::util::Alert`.
 *
 * The Java line writes these through `java.util.logging`, which reaches a
 * console nobody is watching during a match. The C++ line publishes them as
 * alerts instead, so they show up on the driver's dashboard, ranked by urgency,
 * with no work from the robot program. The alert backend lives in wpiutil and
 * needs nothing started first.
 *
 * Alerts are a different shape from log lines, and the mapping is deliberate.
 * An alert is a *condition*, identified by a stable id and displayed as text
 * that can change; a log line is an event. Each of the library's diagnostics is
 * genuinely a condition -- a path failed validation, a constraint pair is
 * contradictory -- so each gets one alert, created on first occurrence and kept.
 * Repeating the same diagnostic updates the text rather than piling up
 * duplicates.
 *
 * Nothing here throws, which is what lets the same mechanism serve the tracking
 * loop in phase 5 (CPP_PORT_PLAN.md D6: never throw from `Execute()`).
 */
namespace bline {

/**
 * The Alert group every BLine diagnostic is published under.
 *
 * Dashboards group alerts by this, so BLine's diagnostics stay separate from the
 * robot program's own.
 */
inline constexpr std::string_view kAlertGroup = "BLine";

/**
 * Clears every alert this library has raised.
 *
 * Alerts persist once raised, which is what you want for a path that failed
 * validation at startup. A program that rebuilds its paths between routines --
 * or a test that wants to see only what the code under test reported -- can call
 * this to drop the previous set. Alerts raised afterwards reappear normally.
 */
void ClearAlerts();

namespace detail {

/**
 * Raises one of the library's alerts.
 *
 * @param id Stable identifier for the condition, unique within the group. This
 *     is what decides whether a diagnostic updates an existing alert or creates
 *     a new one, so it must not vary with the details of a particular
 *     occurrence -- those belong in `text`.
 * @param level Urgency. HIGH for something that stops the path being followed
 *     at all; MEDIUM for something the library worked around.
 * @param text The message shown on the dashboard.
 */
void RaiseAlert(std::string_view id, wpi::util::Alert::Level level,
                std::string_view text);

/**
 * Raises an alert with formatted text.
 *
 * The constraint is not decoration. Without it, a call with a literal message
 * and no arguments would be ambiguous: a string literal converts to both
 * `std::string_view` and `std::format_string<>` by a user-defined conversion,
 * and neither is better. Requiring at least one argument leaves exactly one
 * viable overload per call shape, and means a message containing a stray brace
 * can only reach the non-formatting overload, where it is not a format string.
 */
template <typename... Args>
  requires(sizeof...(Args) > 0)
void RaiseAlert(std::string_view id, wpi::util::Alert::Level level,
                std::format_string<Args...> fmt, Args&&... args) {
  // A throwing formatter would turn a diagnostic into a fault, which is the one
  // thing this must not do.
  try {
    const std::string text = std::format(fmt, std::forward<Args>(args)...);
    RaiseAlert(id, level, std::string_view{text});
  } catch (...) {  // NOLINT(bugprone-empty-catch)
  }
}

}  // namespace detail
}  // namespace bline
