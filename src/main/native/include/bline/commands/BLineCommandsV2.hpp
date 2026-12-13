// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <concepts>
#include <functional>
#include <utility>
#include <vector>

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/Requirements.hpp>
#include <wpi/util/FunctionExtras.hpp>

/**
 * Command composition helpers that proxy their children before delegating to
 * WPILib.
 *
 * The C++ line of `bline.commands.BLineCommandsV2`. Each of these mirrors a
 * `wpi::cmd` factory, wrapping every child in `AsProxy()` first. That keeps the
 * returned composition from holding its children's requirements for its whole
 * lifetime, while still letting the scheduler claim each child's requirements
 * normally when that child actually runs.
 *
 * It matters when a path carries event triggers:
 *
 * ```
 * namespace bc = bline::commands::BLineCommandsV2;
 *
 * wpi::cmd::CommandPtr autoCommand = bc::Sequence(
 *     shooter.Shoot().WithTimeout(2_s),
 *     pathing.FollowPath("intakethroughdepot"),
 *     shooter.Shoot());
 * ```
 *
 * **Call these qualified.** A namespace alias as above, or the full
 * `bline::BLineCommandsV2::Sequence(...)`. What does *not* work is Java's
 * `import static` idiom spelled as `using namespace bline::commands::BLineCommandsV2;` and
 * then a bare `Sequence(...)`: the arguments are `wpi::cmd::CommandPtr`, so
 * argument-dependent lookup also finds `wpi::cmd::Sequence`, and the call is
 * ambiguous with no better match. Qualifying suppresses ADL and resolves it.
 *
 * A path's event command can require a subsystem that the surrounding sequence
 * also uses, without the sequence being cancelled out from under it. Real
 * conflicts still exist: two *scheduled* commands requiring the same subsystem
 * at the same time are resolved by the scheduler as usual.
 *
 * ### How this differs from the Java line
 *
 * Almost all of it is thinner. `wpi::cmd`'s group factories already consume
 * `CommandPtr&&`, so where Java has to build a proxied array and hand it over,
 * this collapses to a variadic template that moves each argument through
 * `AsProxy()`. `CommandPtr` being move-only is what makes that safe: a child
 * cannot be silently used twice.
 *
 * Two signatures genuinely differ, because the WPILib ones do:
 *
 *   - `Select` takes the selector *first*, followed by `std::pair` arguments,
 *     where Java takes a `Map` and then a supplier. There is no map type here to
 *     take.
 *   - `Defer` and `DeferredProxy` take `wpi::util::unique_function`, not
 *     `std::function`, because the supplier has to be able to own move-only
 *     state.
 */
namespace bline::commands::BLineCommandsV2 {

/**
 * Proxies every command in `commands`, in place.
 *
 * Exposed because a caller assembling a group dynamically needs the same
 * treatment the variadic overloads apply, and there is no way to spell it with
 * a move-only element type without a loop.
 */
std::vector<wpi::cmd::CommandPtr> ProxyAll(
    std::vector<wpi::cmd::CommandPtr>&& commands);

/**
 * Runs one of two commands, proxied, based on a boolean selector.
 *
 * @see wpi::cmd::Either
 */
wpi::cmd::CommandPtr Either(wpi::cmd::CommandPtr&& onTrue,
                            wpi::cmd::CommandPtr&& onFalse,
                            std::function<bool()> selector);

/**
 * Runs one of several commands, proxied, based on a selector.
 *
 * ```
 * Select<std::string>([this] { return ChooseAuto(); },
 *                     std::pair{"left", LeftAuto()},
 *                     std::pair{"right", RightAuto()});
 * ```
 *
 * @see wpi::cmd::Select
 */
template <typename Key, std::convertible_to<wpi::cmd::CommandPtr>... CommandPtrs>
wpi::cmd::CommandPtr Select(std::function<Key()> selector,
                            std::pair<Key, CommandPtrs>&&... commands) {
  return wpi::cmd::Select<Key>(
      std::move(selector),
      std::pair<Key, wpi::cmd::CommandPtr>{
          commands.first,
          wpi::cmd::CommandPtr{std::move(commands.second)}.AsProxy()}...);
}

/**
 * Runs the command the supplier returns, proxied, when initialized.
 *
 * `requirements` belongs to the returned deferred command, matching WPILib's
 * contract; the supplied command's own requirements are claimed only when the
 * scheduler runs the proxy.
 *
 * @see wpi::cmd::Defer
 */
wpi::cmd::CommandPtr Defer(
    wpi::util::unique_function<wpi::cmd::CommandPtr()> supplier,
    wpi::cmd::Requirements requirements);

/**
 * Schedules the command the supplier returns when initialized, and ends when it
 * is no longer scheduled.
 *
 * Passed straight through: a deferred proxy already proxies, so wrapping it
 * again would only add a layer. This exists so the whole surface reads from one
 * place, matching the Java line.
 *
 * @see wpi::cmd::DeferredProxy
 */
wpi::cmd::CommandPtr DeferredProxy(
    wpi::util::unique_function<wpi::cmd::CommandPtr()> supplier);

/** Runs proxied commands in series. @see wpi::cmd::Sequence */
wpi::cmd::CommandPtr Sequence(std::vector<wpi::cmd::CommandPtr>&& commands);

/** Runs proxied commands in series. @see wpi::cmd::Sequence */
template <std::convertible_to<wpi::cmd::CommandPtr>... CommandPtrs>
wpi::cmd::CommandPtr Sequence(CommandPtrs&&... commands) {
  std::vector<wpi::cmd::CommandPtr> vec;
  vec.reserve(sizeof...(commands));
  (vec.emplace_back(std::forward<CommandPtrs>(commands)), ...);
  // Qualified for the same reason callers must qualify: an unqualified call
  // with a std::vector<wpi::cmd::CommandPtr> argument reaches wpi::cmd by ADL.
  return BLineCommandsV2::Sequence(std::move(vec));
}

/** Runs proxied commands in series, restarting. @see wpi::cmd::RepeatingSequence */
wpi::cmd::CommandPtr RepeatingSequence(
    std::vector<wpi::cmd::CommandPtr>&& commands);

/** Runs proxied commands in series, restarting. @see wpi::cmd::RepeatingSequence */
template <std::convertible_to<wpi::cmd::CommandPtr>... CommandPtrs>
wpi::cmd::CommandPtr RepeatingSequence(CommandPtrs&&... commands) {
  std::vector<wpi::cmd::CommandPtr> vec;
  vec.reserve(sizeof...(commands));
  (vec.emplace_back(std::forward<CommandPtrs>(commands)), ...);
  // Qualified for the same reason callers must qualify: an unqualified call
  // with a std::vector<wpi::cmd::CommandPtr> argument reaches wpi::cmd by ADL.
  return BLineCommandsV2::RepeatingSequence(std::move(vec));
}

/** Runs proxied commands together until all finish. @see wpi::cmd::Parallel */
wpi::cmd::CommandPtr Parallel(std::vector<wpi::cmd::CommandPtr>&& commands);

/** Runs proxied commands together until all finish. @see wpi::cmd::Parallel */
template <std::convertible_to<wpi::cmd::CommandPtr>... CommandPtrs>
wpi::cmd::CommandPtr Parallel(CommandPtrs&&... commands) {
  std::vector<wpi::cmd::CommandPtr> vec;
  vec.reserve(sizeof...(commands));
  (vec.emplace_back(std::forward<CommandPtrs>(commands)), ...);
  // Qualified for the same reason callers must qualify: an unqualified call
  // with a std::vector<wpi::cmd::CommandPtr> argument reaches wpi::cmd by ADL.
  return BLineCommandsV2::Parallel(std::move(vec));
}

/** Runs proxied commands until the first finishes. @see wpi::cmd::Race */
wpi::cmd::CommandPtr Race(std::vector<wpi::cmd::CommandPtr>&& commands);

/** Runs proxied commands until the first finishes. @see wpi::cmd::Race */
template <std::convertible_to<wpi::cmd::CommandPtr>... CommandPtrs>
wpi::cmd::CommandPtr Race(CommandPtrs&&... commands) {
  std::vector<wpi::cmd::CommandPtr> vec;
  vec.reserve(sizeof...(commands));
  (vec.emplace_back(std::forward<CommandPtrs>(commands)), ...);
  // Qualified for the same reason callers must qualify: an unqualified call
  // with a std::vector<wpi::cmd::CommandPtr> argument reaches wpi::cmd by ADL.
  return BLineCommandsV2::Race(std::move(vec));
}

/**
 * Runs proxied commands until the proxied deadline finishes.
 *
 * @see wpi::cmd::Deadline
 */
wpi::cmd::CommandPtr Deadline(wpi::cmd::CommandPtr&& deadline,
                              std::vector<wpi::cmd::CommandPtr>&& others);

/**
 * Runs proxied commands until the proxied deadline finishes.
 *
 * @see wpi::cmd::Deadline
 */
template <std::convertible_to<wpi::cmd::CommandPtr>... CommandPtrs>
wpi::cmd::CommandPtr Deadline(wpi::cmd::CommandPtr&& deadline,
                              CommandPtrs&&... commands) {
  std::vector<wpi::cmd::CommandPtr> vec;
  vec.reserve(sizeof...(commands));
  (vec.emplace_back(std::forward<CommandPtrs>(commands)), ...);
  return BLineCommandsV2::Deadline(std::move(deadline), std::move(vec));
}

}  // namespace bline::commands::BLineCommandsV2
