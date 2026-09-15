// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/Alerts.hpp"

#include <functional>
#include <map>
#include <mutex>
#include <string>

#include <wpi/util/mutex.hpp>

namespace bline {

namespace {

/**
 * The alerts this library has raised, keyed by id.
 *
 * Keyed rather than created per occurrence because `WPI_CreateAlert` rejects a
 * second alert with the same group and id, and because repeating a diagnostic
 * should refresh one dashboard entry rather than accumulate identical ones.
 *
 * `std::less<>` so the map can be looked up by `std::string_view` without
 * building a `std::string` on the hot path.
 */
struct AlertRegistry {
  wpi::util::mutex mutex;
  std::map<std::string, wpi::util::Alert, std::less<>> alerts;

  ~AlertRegistry() { CloseAll(); }

  /**
   * Destroys every alert this library owns, in the backend and here.
   *
   * `CloseAlertHandle` frees the backend alert and leaves the `Alert` object
   * holding an invalid handle, so the destructor that follows does nothing. That
   * second half is the reason to call it rather than just clearing the map:
   * every alert is released at one explicit point, and nothing is left that
   * could reach the backend later.
   */
  void CloseAll() {
    for (auto& [id, alert] : alerts) {
      wpi::util::detail::CloseAlertHandle(alert);
    }
    alerts.clear();
  }
};

AlertRegistry& Registry() {
  // A plain function-local static, destroyed at exit like anything else.
  //
  // The question this raises is whether ~AlertRegistry can still reach the
  // wpiutil alert backend during static destruction. It can: BLine is a static
  // library, so this object lives in the robot program's own image, while
  // wpiutil is linked as a shared library (config.gradle's `wpilib_shared`) and
  // is unloaded only after the executable's static destructors have run. If
  // BLine is ever built against a fully static WPILib, that ordering stops being
  // guaranteed and this is the first place to look.
  static AlertRegistry registry;
  return registry;
}

}  // namespace

void ClearAlerts() {
  AlertRegistry& registry = Registry();
  std::scoped_lock lock{registry.mutex};
  registry.CloseAll();
}

namespace detail {

void RaiseAlert(std::string_view id, wpi::util::Alert::Level level,
                std::string_view text) {
  AlertRegistry& registry = Registry();
  std::scoped_lock lock{registry.mutex};

  auto it = registry.alerts.find(id);
  if (it == registry.alerts.end()) {
    // try_emplace constructs the Alert in place, which matters: Alert owns a
    // backend handle and there is no reason to require it be movable.
    it = registry.alerts
             .try_emplace(std::string{id}, kAlertGroup, id, text, level)
             .first;
  } else {
    // Same condition, new details.
    it->second.SetText(text);
  }
  it->second.Set(true);
}

}  // namespace detail
}  // namespace bline
