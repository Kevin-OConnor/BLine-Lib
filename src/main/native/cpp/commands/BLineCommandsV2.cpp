// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/commands/BLineCommandsV2.hpp"

#include <utility>

namespace bline::commands::BLineCommandsV2 {

std::vector<wpi::cmd::CommandPtr> ProxyAll(
    std::vector<wpi::cmd::CommandPtr>&& commands) {
  std::vector<wpi::cmd::CommandPtr> proxied;
  proxied.reserve(commands.size());
  for (wpi::cmd::CommandPtr& command : commands) {
    // AsProxy() is rvalue-qualified and consumes the CommandPtr, which is
    // exactly the guarantee wanted here: a child cannot be left behind in the
    // caller's vector and accidentally scheduled twice.
    proxied.push_back(std::move(command).AsProxy());
  }
  return proxied;
}

wpi::cmd::CommandPtr Either(wpi::cmd::CommandPtr&& onTrue,
                            wpi::cmd::CommandPtr&& onFalse,
                            std::function<bool()> selector) {
  return wpi::cmd::Either(std::move(onTrue).AsProxy(),
                          std::move(onFalse).AsProxy(), std::move(selector));
}

wpi::cmd::CommandPtr Defer(
    wpi::util::unique_function<wpi::cmd::CommandPtr()> supplier,
    wpi::cmd::Requirements requirements) {
  return wpi::cmd::Defer(
      [supplier = std::move(supplier)]() mutable -> wpi::cmd::CommandPtr {
        wpi::cmd::CommandPtr command = supplier();
        // Java guards against a null supplied command here. WPILib deletes
        // CommandPtr's nullptr constructor, so that case is mostly
        // unrepresentable -- but a moved-from CommandPtr is still empty, and
        // AsProxy() on one would dereference null.
        if (!command) {
          return command;
        }
        return std::move(command).AsProxy();
      },
      requirements);
}

wpi::cmd::CommandPtr DeferredProxy(
    wpi::util::unique_function<wpi::cmd::CommandPtr()> supplier) {
  return wpi::cmd::DeferredProxy(std::move(supplier));
}

wpi::cmd::CommandPtr Sequence(std::vector<wpi::cmd::CommandPtr>&& commands) {
  return wpi::cmd::Sequence(ProxyAll(std::move(commands)));
}

wpi::cmd::CommandPtr RepeatingSequence(
    std::vector<wpi::cmd::CommandPtr>&& commands) {
  return wpi::cmd::RepeatingSequence(ProxyAll(std::move(commands)));
}

wpi::cmd::CommandPtr Parallel(std::vector<wpi::cmd::CommandPtr>&& commands) {
  return wpi::cmd::Parallel(ProxyAll(std::move(commands)));
}

wpi::cmd::CommandPtr Race(std::vector<wpi::cmd::CommandPtr>&& commands) {
  return wpi::cmd::Race(ProxyAll(std::move(commands)));
}

wpi::cmd::CommandPtr Deadline(wpi::cmd::CommandPtr&& deadline,
                              std::vector<wpi::cmd::CommandPtr>&& others) {
  return wpi::cmd::Deadline(std::move(deadline).AsProxy(),
                            ProxyAll(std::move(others)));
}

}  // namespace bline::commands::BLineCommandsV2
