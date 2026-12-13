// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.
//
// The C++ line of src/test/java/frc/robot/lib/BLine/BLineCommandsTest.java.

#include <functional>
#include <string>
#include <utility>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include <wpi/commands2/Command.hpp>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/Subsystem.hpp>

#include "bline/commands/BLineCommandsV2.hpp"

// A namespace alias, not `using` declarations. Pulling these names into scope
// unqualified makes every call ambiguous: the arguments are wpi::cmd::CommandPtr,
// so argument-dependent lookup finds wpi::cmd::Sequence and friends too, and
// neither overload is better. A qualified call suppresses ADL, which is what
// makes this work -- and is why the header tells users to do the same.
namespace bc = bline::commands::BLineCommandsV2;

using wpi::cmd::CommandPtr;
using wpi::cmd::CommandScheduler;
using wpi::cmd::Subsystem;

namespace {

/** A subsystem that does nothing, for requirement bookkeeping. */
class TestSubsystem : public Subsystem {};

/** A command that requires `subsystem` and never finishes. */
CommandPtr RequiringCommand(Subsystem* subsystem) {
  return wpi::cmd::Run([] {}, {subsystem}).IgnoringDisable(true);
}

/** A one-shot command that runs `action` and requires `subsystem`. */
CommandPtr RunOnceDisabled(std::function<void()> action,
                           Subsystem* subsystem = nullptr) {
  if (subsystem == nullptr) {
    return wpi::cmd::RunOnce(std::move(action)).IgnoringDisable(true);
  }
  return wpi::cmd::RunOnce(std::move(action), {subsystem}).IgnoringDisable(true);
}

/**
 * Wraps a composition so it runs with the robot disabled.
 *
 * A test process has no driver station, so the robot is disabled and only
 * commands that opt in run at all. Every leaf here already opts in, but a
 * composition derives its own answer from its children -- and a proxy does not
 * inherit it -- so the composition has to say so as well. Without this the
 * scheduler tests pass or fail for the wrong reason: nothing runs, and an
 * assertion that something did *not* happen is trivially satisfied.
 */
CommandPtr RunnableWhileDisabled(CommandPtr&& command) {
  return std::move(command).IgnoringDisable(true);
}

/**
 * Resets the scheduler around a test.
 *
 * The scheduler is a process-wide singleton and these tests schedule real
 * commands through it, so anything left running would leak into the next test.
 */
class SchedulerGuard {
 public:
  SchedulerGuard() { Reset(); }
  ~SchedulerGuard() { Reset(); }

  SchedulerGuard(const SchedulerGuard&) = delete;
  SchedulerGuard& operator=(const SchedulerGuard&) = delete;
  SchedulerGuard(SchedulerGuard&&) = delete;
  SchedulerGuard& operator=(SchedulerGuard&&) = delete;

  CommandScheduler& Get() { return CommandScheduler::GetInstance(); }

  /** Runs the scheduler until `done` or `maxCycles` elapse. */
  void RunUntil(const std::function<bool()>& done, int maxCycles) {
    for (int i = 0; i < maxCycles && !done(); ++i) {
      Get().Run();
    }
  }

  void RunCycles(int cycles) {
    for (int i = 0; i < cycles; ++i) {
      Get().Run();
    }
  }

 private:
  static void Reset() {
    CommandScheduler& scheduler = CommandScheduler::GetInstance();
    scheduler.CancelAll();
    scheduler.Enable();
    // No ClearComposedCommands here: C++ has none, because CommandPtr is
    // move-only. Composing a command consumes it, so the double-composition
    // Java's registry exists to detect cannot be expressed in the first place.
  }
};

}  // namespace

// --- Requirement propagation -----------------------------------------------

TEST_CASE("A sequence does not inherit child requirements", "[blinecommands]") {
  TestSubsystem subsystem;
  CommandPtr command = bc::Sequence(RequiringCommand(&subsystem));
  REQUIRE(command.get()->GetRequirements().empty());
}

TEST_CASE("A repeating sequence does not inherit child requirements",
          "[blinecommands]") {
  TestSubsystem subsystem;
  CommandPtr command = bc::RepeatingSequence(RequiringCommand(&subsystem));
  REQUIRE(command.get()->GetRequirements().empty());
}

TEST_CASE("A parallel group does not inherit child requirements",
          "[blinecommands]") {
  TestSubsystem subsystem;
  CommandPtr command = bc::Parallel(RequiringCommand(&subsystem));
  REQUIRE(command.get()->GetRequirements().empty());
}

TEST_CASE("A parallel group accepts children sharing a requirement",
          "[blinecommands]") {
  TestSubsystem subsystem;
  // Without proxying this would throw: a parallel group refuses two children
  // that require the same subsystem.
  REQUIRE_NOTHROW(
      bc::Parallel(RequiringCommand(&subsystem), RequiringCommand(&subsystem)));
}

TEST_CASE("A race group does not inherit child requirements",
          "[blinecommands]") {
  TestSubsystem subsystem;
  CommandPtr command = bc::Race(RequiringCommand(&subsystem));
  REQUIRE(command.get()->GetRequirements().empty());
}

TEST_CASE("A deadline group does not inherit child requirements",
          "[blinecommands]") {
  TestSubsystem deadlineSubsystem;
  TestSubsystem parallelSubsystem;
  CommandPtr command = bc::Deadline(RequiringCommand(&deadlineSubsystem),
                                RequiringCommand(&parallelSubsystem));
  REQUIRE(command.get()->GetRequirements().empty());
}

TEST_CASE("Either does not inherit branch requirements", "[blinecommands]") {
  TestSubsystem trueSubsystem;
  TestSubsystem falseSubsystem;
  CommandPtr command = bc::Either(RequiringCommand(&trueSubsystem),
                              RequiringCommand(&falseSubsystem),
                              [] { return true; });
  REQUIRE(command.get()->GetRequirements().empty());
}

TEST_CASE("Select does not inherit branch requirements", "[blinecommands]") {
  TestSubsystem aSubsystem;
  TestSubsystem bSubsystem;

  // Java takes a Map then a supplier; wpi::cmd::Select takes the selector first
  // and then pairs, so this signature follows WPILib's rather than Java's.
  CommandPtr command = bc::Select<std::string>(
      [] { return std::string{"a"}; },
      std::pair{std::string{"a"}, RequiringCommand(&aSubsystem)},
      std::pair{std::string{"b"}, RequiringCommand(&bSubsystem)});

  REQUIRE(command.get()->GetRequirements().empty());
}

TEST_CASE("Defer keeps explicit requirements without inheriting supplied ones",
          "[blinecommands]") {
  TestSubsystem explicitSubsystem;
  TestSubsystem suppliedSubsystem;

  CommandPtr command = bc::Defer(
      [&suppliedSubsystem] { return RequiringCommand(&suppliedSubsystem); },
      {&explicitSubsystem});

  auto requirements = command.get()->GetRequirements();
  REQUIRE(requirements.size() == 1);
  REQUIRE(requirements.contains(&explicitSubsystem));
  REQUIRE_FALSE(requirements.contains(&suppliedSubsystem));
}

TEST_CASE("A deferred proxy declares no requirements", "[blinecommands]") {
  TestSubsystem subsystem;
  CommandPtr command =
      bc::DeferredProxy([&subsystem] { return RequiringCommand(&subsystem); });
  REQUIRE(command.get()->GetRequirements().empty());
}

// Java has a test for a supplier returning null. There is no C++ counterpart:
// wpi::cmd::CommandPtr explicitly deletes its nullptr constructor, so a supplier
// cannot return an empty one in the first place. The guard in Defer remains for
// the one empty state that is still reachable -- a moved-from CommandPtr.

// --- Scheduler behavior -----------------------------------------------------

TEST_CASE("A raw sequence is interrupted by an event requirement conflict",
          "[blinecommands][scheduler]") {
  SchedulerGuard scheduler;
  TestSubsystem sharedSubsystem;
  TestSubsystem driveSubsystem;
  bool eventRan = false;
  bool postRan = false;

  // The unproxied WPILib sequence holds every child's requirements for its whole
  // lifetime, so scheduling anything needing sharedSubsystem cancels it. This is
  // the behavior BLineCommands exists to avoid; asserting it first is what makes
  // the next test mean something.
  CommandPtr auto_ = RunnableWhileDisabled(wpi::cmd::Sequence(
      RunOnceDisabled([] {}, &sharedSubsystem),
      wpi::cmd::Run([] {}, {&driveSubsystem}).IgnoringDisable(true),
      RunOnceDisabled([&postRan] { postRan = true; }, &sharedSubsystem)));

  CommandPtr eventCommand =
      RunOnceDisabled([&eventRan] { eventRan = true; }, &sharedSubsystem);

  scheduler.Get().Schedule(auto_);
  scheduler.RunCycles(2);
  scheduler.Get().Schedule(eventCommand);
  scheduler.RunUntil([&eventRan] { return eventRan; }, 10);
  scheduler.RunCycles(5);

  REQUIRE(eventRan);
  REQUIRE_FALSE(postRan);
  REQUIRE_FALSE(auto_.IsScheduled());
}

TEST_CASE("A BLine sequence survives an event requirement conflict",
          "[blinecommands][scheduler]") {
  SchedulerGuard scheduler;
  TestSubsystem sharedSubsystem;
  TestSubsystem driveSubsystem;
  bool eventRan = false;
  bool postRan = false;

  CommandPtr auto_ = RunnableWhileDisabled(bc::Sequence(
      RunOnceDisabled([] {}, &sharedSubsystem),
      wpi::cmd::RunOnce([] {}, {&driveSubsystem}).IgnoringDisable(true),
      RunOnceDisabled([&postRan] { postRan = true; }, &sharedSubsystem)));

  CommandPtr eventCommand =
      RunOnceDisabled([&eventRan] { eventRan = true; }, &sharedSubsystem);

  scheduler.Get().Schedule(auto_);
  scheduler.RunCycles(1);
  scheduler.Get().Schedule(eventCommand);
  scheduler.RunUntil([&postRan] { return postRan; }, 20);
  scheduler.RunCycles(3);

  REQUIRE(eventRan);
  REQUIRE(postRan);
  REQUIRE_FALSE(auto_.IsScheduled());
}

TEST_CASE("Either runs the selected proxied branch",
          "[blinecommands][scheduler]") {
  SchedulerGuard scheduler;
  TestSubsystem subsystem;
  bool ran = false;

  CommandPtr command = RunnableWhileDisabled(
      bc::Either(RunOnceDisabled([&ran] { ran = true; }, &subsystem),
                 wpi::cmd::None().IgnoringDisable(true), [] { return true; }));

  scheduler.Get().Schedule(command);
  scheduler.RunUntil([&ran] { return ran; }, 10);

  REQUIRE(ran);
}

TEST_CASE("Select runs the selected proxied branch",
          "[blinecommands][scheduler]") {
  SchedulerGuard scheduler;
  TestSubsystem subsystem;
  bool ran = false;

  CommandPtr command = RunnableWhileDisabled(bc::Select<std::string>(
      [] { return std::string{"selected"}; },
      std::pair{std::string{"selected"},
                RunOnceDisabled([&ran] { ran = true; }, &subsystem)},
      std::pair{std::string{"other"}, wpi::cmd::None().IgnoringDisable(true)}));

  scheduler.Get().Schedule(command);
  scheduler.RunUntil([&ran] { return ran; }, 10);

  REQUIRE(ran);
}

TEST_CASE("Defer runs the supplied proxied command",
          "[blinecommands][scheduler]") {
  SchedulerGuard scheduler;
  TestSubsystem subsystem;
  bool ran = false;

  CommandPtr command =
      bc::Defer([&ran, &subsystem] {
              return RunOnceDisabled([&ran] { ran = true; }, &subsystem);
            },
            {})
          .IgnoringDisable(true);

  scheduler.Get().Schedule(command);
  scheduler.RunUntil([&ran] { return ran; }, 10);

  REQUIRE(ran);
}

TEST_CASE("A deferred proxy runs the supplied command",
          "[blinecommands][scheduler]") {
  SchedulerGuard scheduler;
  TestSubsystem subsystem;
  bool ran = false;

  CommandPtr command =
      bc::DeferredProxy([&ran, &subsystem] {
        return RunOnceDisabled([&ran] { ran = true; }, &subsystem);
      }).IgnoringDisable(true);

  scheduler.Get().Schedule(command);
  scheduler.RunUntil([&ran] { return ran; }, 10);

  REQUIRE(ran);
}
