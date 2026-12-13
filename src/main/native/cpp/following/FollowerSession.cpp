// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/following/FollowerSession.hpp"

#include <stdexcept>
#include <utility>

#include <wpi/driverstation/Alliance.hpp>
#include <wpi/driverstation/MatchState.hpp>

#include "Follower.hpp"

namespace bline::following {

namespace {

void RequireCallback(bool present, const char* name) {
  if (!present) {
    throw std::invalid_argument{std::string{name} + " must not be null"};
  }
}

}  // namespace

FollowerSession::FollowerSession(const path::Path& path, Config config,
                                 std::function<bool()> shouldFlip,
                                 std::function<EventRun()> events) {
  RequireCallback(static_cast<bool>(config.pose), "poseSupplier");
  RequireCallback(static_cast<bool>(config.resetPose), "resetPose");
  RequireCallback(static_cast<bool>(config.measuredVelocity),
                  "measuredRobotRelativeVelocity");
  RequireCallback(static_cast<bool>(config.output), "robotRelativeOutput");
  // The Java line also rejects sharing one PIDController between two roles.
  // That cannot happen here: Config holds them by value, so each role gets its
  // own copy and its own accumulated state.
  m_follower = std::make_unique<Follower>(path, std::move(config),
                                          std::move(shouldFlip),
                                          std::move(events));
}

FollowerSession::FollowerSession(FollowerSession&&) noexcept = default;
FollowerSession& FollowerSession::operator=(FollowerSession&&) noexcept =
    default;
FollowerSession::~FollowerSession() = default;

void FollowerSession::WithPoseReset() { m_follower->WithPoseReset(); }

void FollowerSession::WithTankDriveDirection(path::DriveDirection direction) {
  m_follower->WithTankDriveDirection(direction);
}

void FollowerSession::WithShouldFlip(std::function<bool()> shouldFlip) {
  m_follower->WithShouldFlip(std::move(shouldFlip));
}

void FollowerSession::WithShouldMirror(std::function<bool()> shouldMirror) {
  m_follower->WithShouldMirror(std::move(shouldMirror));
}

void FollowerSession::Initialize() { m_follower->Initialize(); }
void FollowerSession::Execute() { m_follower->Execute(); }
bool FollowerSession::IsFinished() { return m_follower->IsFinished(); }
void FollowerSession::End(bool interrupted) { m_follower->End(interrupted); }

int FollowerSession::GetCurrentTranslationElementIndex() const {
  return m_follower->GetCurrentTranslationElementIndex();
}

int FollowerSession::GetCurrentRotationElementIndex() const {
  return m_follower->GetCurrentRotationElementIndex();
}

double FollowerSession::GetRemainingPathDistanceMeters() const {
  return m_follower->GetRemainingPathDistanceMeters();
}

bool FollowerSession::RedAlliance() {
  const std::optional<wpi::Alliance> alliance = wpi::MatchState::GetAlliance();
  return alliance.has_value() && *alliance == wpi::Alliance::RED;
}

void FollowerSession::OverrideRotation(std::function<double()> supplier,
                                       RotationOverrideBehavior behavior) {
  Follower::OverrideRotation(std::move(supplier), behavior);
}

void FollowerSession::ClearRotationOverride() {
  Follower::ClearRotationOverride();
}

void FollowerSession::SetTimestampSupplier(std::function<double()> supplier) {
  Follower::SetTimestampSupplier(std::move(supplier));
}

void FollowerSession::SetPoseLoggingConsumer(
    std::function<void(std::string_view, const wpi::math::Pose2d&)> consumer) {
  Follower::SetPoseLoggingConsumer(std::move(consumer));
}

void FollowerSession::SetTranslationListLoggingConsumer(
    std::function<void(std::string_view,
                       const std::vector<wpi::math::Translation2d>&)>
        consumer) {
  Follower::SetTranslationListLoggingConsumer(std::move(consumer));
}

void FollowerSession::SetDoubleLoggingConsumer(
    std::function<void(std::string_view, double)> consumer) {
  Follower::SetDoubleLoggingConsumer(std::move(consumer));
}

void FollowerSession::SetBooleanLoggingConsumer(
    std::function<void(std::string_view, bool)> consumer) {
  Follower::SetBooleanLoggingConsumer(std::move(consumer));
}

}  // namespace bline::following
