// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/commands/FollowPathV2.hpp"

#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/util/mutex.hpp>

#include "bline/Alerts.hpp"

namespace bline::commands {

using following::FollowerSession;

namespace {

/**
 * The scheduler-thread queue that dispatches reached events.
 *
 * The C++ line of `bline.commands.PendingEvents`. Dispatch happens outside the
 * follower, so an action is free to schedule or cancel commands -- including
 * the path command itself -- without re-entering the tracking loop.
 *
 * Ownership of registered commands is the one thing this has to arrange that
 * Java does not: Java holds a bare `Command` reference and relies on the
 * collector, so the owned list below is the C++ equivalent.
 */
class PendingEvents {
 public:
  /** One execution's handle. Cancelling drops only that execution's events. */
  struct Execution {
    bool cancelled{false};
  };

  FollowerSession::EventRun Begin() {
    auto execution = std::make_shared<Execution>();
    {
      std::scoped_lock lock{m_mutex};
      m_executions.push_back(execution);
    }
    return FollowerSession::EventRun{
        [this, execution](std::string_view key) { Enqueue(execution, key); },
        [this, execution] { Cancel(execution); }};
  }

  void Register(std::string_view key, std::function<void()> action) {
    if (key.empty() || !action) {
      detail::RaiseAlert("followpath-invalid-event-registration",
                         wpi::util::Alert::Level::MEDIUM,
                         "FollowPath: Ignoring invalid event trigger "
                         "registration");
      return;
    }
    std::scoped_lock lock{m_mutex};
    m_registry[std::string{key}] = std::move(action);
  }

  void Own(wpi::cmd::CommandPtr&& command) {
    std::scoped_lock lock{m_mutex};
    m_owned.push_back(std::move(command));
  }

  void Clear() {
    std::scoped_lock lock{m_mutex};
    m_pending.clear();
    m_clearGeneration++;
  }

  void ClearRegistry() {
    std::scoped_lock lock{m_mutex};
    m_registry.clear();
    m_pending.clear();
    m_owned.clear();
    m_clearGeneration++;
  }

  void Dispatch() {
    // Snapshot the batch: callbacks may enqueue more events, which belong to
    // the next poll rather than this one.
    std::deque<Entry> batch;
    std::uint64_t generation = 0;
    {
      std::scoped_lock lock{m_mutex};
      generation = m_clearGeneration;
      batch.swap(m_pending);
    }
    for (const Entry& entry : batch) {
      {
        std::scoped_lock lock{m_mutex};
        // A cleanup action may clear events during this poll, including this
        // detached batch.
        if (generation != m_clearGeneration) {
          break;
        }
      }
      if (entry.owner->cancelled) {
        continue;
      }
      try {
        entry.action();
      } catch (...) {
        detail::RaiseAlert("followpath-event-failed",
                           wpi::util::Alert::Level::MEDIUM,
                           "FollowPath: Event trigger failed");
      }
    }
  }

 private:
  struct Entry {
    std::shared_ptr<Execution> owner;
    std::function<void()> action;
  };

  void Enqueue(const std::shared_ptr<Execution>& owner, std::string_view key) {
    std::function<void()> action;
    {
      std::scoped_lock lock{m_mutex};
      auto it = m_registry.find(std::string{key});
      if (it != m_registry.end()) {
        action = it->second;
      }
    }
    if (!action) {
      detail::RaiseAlert("followpath-unregistered-event-trigger",
                         wpi::util::Alert::Level::MEDIUM,
                         "FollowPath: Unregistered event trigger key: {}", key);
      return;
    }
    std::scoped_lock lock{m_mutex};
    if (!owner->cancelled) {
      m_pending.push_back(Entry{owner, std::move(action)});
    }
  }

  void Cancel(const std::shared_ptr<Execution>& owner) {
    std::scoped_lock lock{m_mutex};
    owner->cancelled = true;
    std::erase_if(m_pending, [&owner](const Entry& entry) {
      return entry.owner == owner;
    });
  }

  wpi::util::mutex m_mutex;
  std::map<std::string, std::function<void()>, std::less<>> m_registry;
  std::deque<Entry> m_pending;
  std::vector<std::shared_ptr<Execution>> m_executions;
  std::vector<wpi::cmd::CommandPtr> m_owned;
  std::uint64_t m_clearGeneration{0};
};

/** Drives PendingEvents::Dispatch from the scheduler, every cycle. */
class EventPump : public wpi::cmd::SubsystemBase {
 public:
  explicit EventPump(PendingEvents& events) : m_events{&events} {}
  void Periodic() override { m_events->Dispatch(); }

 private:
  PendingEvents* m_events;
};

PendingEvents& Events() {
  // Registered once, on first use. Button loops can be replaced by robot code,
  // so dispatch belongs to the scheduler itself and must continue regardless
  // of what the robot program does with its controls.
  static PendingEvents events;
  static EventPump pump{events};
  return events;
}

}  // namespace

// ---------------------------------------------------------------------------
// Builder
// ---------------------------------------------------------------------------

FollowPathV2::Builder::Builder(
    wpi::cmd::Subsystem* driveSubsystem, following::DriveType driveType,
    std::function<wpi::math::Pose2d()> poseSupplier,
    std::function<void(const wpi::math::Pose2d&)> poseResetConsumer,
    std::function<wpi::math::ChassisVelocities()> robotRelativeSpeedsSupplier,
    std::function<void(const wpi::math::ChassisVelocities&)>
        robotRelativeSpeedsConsumer,
    wpi::math::PIDController translationController,
    wpi::math::PIDController rotationController,
    wpi::math::PIDController crossTrackController)
    : m_driveSubsystem{driveSubsystem},
      m_config{driveType,
               std::move(poseSupplier),
               std::move(poseResetConsumer),
               std::move(robotRelativeSpeedsSupplier),
               std::move(robotRelativeSpeedsConsumer),
               translationController,
               rotationController,
               crossTrackController},
      m_shouldFlip{[] { return false; }} {}

FollowPathV2::Builder& FollowPathV2::Builder::WithShouldFlip(
    std::function<bool()> shouldFlip) {
  if (!shouldFlip) {
    throw std::invalid_argument{"shouldFlip must not be null"};
  }
  m_shouldFlip = std::move(shouldFlip);
  return *this;
}

FollowPathV2::Builder& FollowPathV2::Builder::WithDefaultShouldFlip() {
  return WithShouldFlip(&FollowerSession::RedAlliance);
}

wpi::cmd::CommandPtr FollowPathV2::Builder::Build(const path::Path& path) {
  PendingEvents& events = Events();
  return wpi::cmd::CommandPtr{std::make_unique<FollowPathV2>(
      m_driveSubsystem,
      FollowerSession{path, m_config, m_shouldFlip,
                      [&events] { return events.Begin(); }})};
}

// ---------------------------------------------------------------------------
// Process-wide registry
// ---------------------------------------------------------------------------

void FollowPathV2::RegisterEventTrigger(std::string_view key,
                                        std::function<void()> action) {
  Events().Register(key, std::move(action));
}

void FollowPathV2::RegisterEventTrigger(std::string_view key,
                                        wpi::cmd::CommandPtr&& command) {
  if (!command) {
    detail::RaiseAlert("followpath-null-event-command",
                       wpi::util::Alert::Level::MEDIUM,
                       "FollowPath: Ignoring null command registration for key "
                       "'{}'",
                       key);
    return;
  }
  wpi::cmd::Command* raw = command.get();
  Events().Own(std::move(command));
  // Scheduled by raw pointer, with ownership parked above for the life of the
  // process. Java holds the Command directly and lets its collector keep it.
  Events().Register(key, [raw] {
    wpi::cmd::CommandScheduler::GetInstance().Schedule(raw);
  });
}

void FollowPathV2::ClearPendingEventTriggers() { Events().Clear(); }

void FollowPathV2::ClearEventTriggers() { Events().ClearRegistry(); }

void FollowPathV2::OverrideRotation(std::function<double()> supplier,
                                    RotationOverrideBehavior behavior) {
  FollowerSession::OverrideRotation(std::move(supplier), behavior);
}

void FollowPathV2::ClearRotationOverride() {
  FollowerSession::ClearRotationOverride();
}

// ---------------------------------------------------------------------------
// Command
// ---------------------------------------------------------------------------

FollowPathV2::FollowPathV2(wpi::cmd::Subsystem* driveSubsystem,
                           FollowerSession follower)
    : m_follower{std::move(follower)} {
  if (driveSubsystem != nullptr) {
    AddRequirements(driveSubsystem);
  }
}

FollowPathV2& FollowPathV2::WithPoseReset() {
  m_follower.WithPoseReset();
  return *this;
}

FollowPathV2& FollowPathV2::WithShouldFlip(std::function<bool()> shouldFlip) {
  m_follower.WithShouldFlip(std::move(shouldFlip));
  return *this;
}

FollowPathV2& FollowPathV2::WithShouldMirror(
    std::function<bool()> shouldMirror) {
  m_follower.WithShouldMirror(std::move(shouldMirror));
  return *this;
}

FollowPathV2& FollowPathV2::WithTankDriveDirection(
    path::DriveDirection direction) {
  m_follower.WithTankDriveDirection(direction);
  return *this;
}

int FollowPathV2::GetCurrentRotationElementIndex() const {
  return m_follower.GetCurrentRotationElementIndex();
}

int FollowPathV2::GetCurrentTranslationElementIndex() const {
  return m_follower.GetCurrentTranslationElementIndex();
}

double FollowPathV2::GetRemainingPathDistanceMeters() const {
  return m_follower.GetRemainingPathDistanceMeters();
}

void FollowPathV2::Initialize() {
  // End(true) on a fault, so a half-initialized run releases its events and
  // stops the drivetrain rather than leaving both latched.
  try {
    m_follower.Initialize();
  } catch (...) {
    m_follower.End(true);
    throw;
  }
}

void FollowPathV2::Execute() {
  try {
    m_follower.Execute();
  } catch (...) {
    m_follower.End(true);
    throw;
  }
}

bool FollowPathV2::IsFinished() { return m_follower.IsFinished(); }

void FollowPathV2::End(bool interrupted) { m_follower.End(interrupted); }

}  // namespace bline::commands
