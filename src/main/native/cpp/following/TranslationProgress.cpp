// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "TranslationProgress.hpp"

#include <algorithm>
#include <variant>

#include "bline/detail/JavaMath.hpp"
#include "bline/path/HandoffMode.hpp"

namespace bline::following {

using path::EventTrigger;
using path::HandoffMode;
using path::TranslationTarget;

namespace {

wpi::math::Translation2d Meters(double x, double y) {
  return wpi::math::Translation2d{wpi::units::meter_t{x},
                                  wpi::units::meter_t{y}};
}

}  // namespace

TranslationProgress::TranslationProgress(
    const std::vector<path::PreparedPath::Element>& elements,
    const wpi::math::Pose2d& start)
    : m_elements{&elements}, m_origin{start.Translation()} {
  m_index = Next(0);
}

void TranslationProgress::Advance(const wpi::math::Pose2d& pose) {
  while (!IsLast()) {
    const auto& target = std::get<TranslationTarget>(
        (*m_elements)[static_cast<std::size_t>(m_index)].first);
    const Segment segment = CurrentSegment(pose);
    const double distance =
        pose.Translation().Distance(target.translation).value();
    // PreparedPath resolved both of these, so an empty optional here means the
    // follower was handed an unprepared element.
    const double handoff = target.intermediateHandoffRadiusMeters.value();
    const double threshold =
        segment.IsDegenerate()
            ? 0
            : detail::Clamp(1 - handoff / segment.segmentLength, 0.0, 1.0);
    const bool reached =
        segment.IsDegenerate() || distance <= handoff ||
        (target.handoffMode.value() == HandoffMode::kProgress &&
         segment.segmentProgress >= threshold);
    if (!reached) {
      return;
    }
    m_index = Next(m_index + 1);
  }
}

TranslationProgress::Segment TranslationProgress::CurrentSegment(
    const wpi::math::Pose2d& pose) const {
  const wpi::math::Translation2d start = TranslationAt(Previous(m_index - 1));
  const wpi::math::Translation2d end = Target();
  const double length = start.Distance(end).value();
  return Segment{start, end, length,
                 length < kSegmentLengthEpsilonMeters
                     ? 1.0
                     : Project(start, end, pose.Translation())};
}

double TranslationProgress::RemainingDistance(
    const wpi::math::Pose2d& pose) const {
  wpi::math::Translation2d previous = pose.Translation();
  double remaining = 0;
  for (int i = m_index; i >= 0; i = Next(i + 1)) {
    const wpi::math::Translation2d target = TranslationAt(i);
    remaining += previous.Distance(target).value();
    previous = target;
  }
  return remaining;
}

TranslationProgress::CrossTrack TranslationProgress::GetCrossTrack(
    const wpi::math::Pose2d& pose) const {
  const wpi::math::Translation2d start = TranslationAt(Previous(m_index - 1));
  const wpi::math::Translation2d delta = Target() - start;
  const double length = delta.Norm().value();
  if (length < kSegmentLengthEpsilonMeters) {
    return CrossTrack{start, 0, wpi::math::Translation2d{}};
  }
  const wpi::math::Translation2d normal =
      Meters(-delta.Y().value() / length, delta.X().value() / length);
  const wpi::math::Translation2d offset = pose.Translation() - start;
  const double error = offset.X().value() * normal.X().value() +
                       offset.Y().value() * normal.Y().value();
  // Deliberately not clamped to the segment: distance behind an endpoint is
  // longitudinal, not lateral, and clamping is what let it leak into the
  // cross-track term in the previous line.
  const wpi::math::Translation2d closest =
      pose.Translation() - Meters(normal.X().value() * error,
                                  normal.Y().value() * error);
  return CrossTrack{closest, error, normal};
}

bool TranslationProgress::EventReached(int eventIndex,
                                       const wpi::math::Pose2d& pose) const {
  if (eventIndex > m_index) {
    return false;
  }
  const int endIndex = Next(eventIndex + 1);
  if (endIndex < m_index) {
    return true;
  }
  if (endIndex < 0) {
    return false;
  }
  const wpi::math::Translation2d start = TranslationAt(Previous(eventIndex - 1));
  const wpi::math::Translation2d end = TranslationAt(endIndex);
  if (start.Distance(end).value() < kSegmentLengthEpsilonMeters) {
    return true;
  }
  const auto& event = std::get<EventTrigger>(
      (*m_elements)[static_cast<std::size_t>(eventIndex)].first);
  return Project(start, end, pose.Translation()) >= event.tRatio;
}

int TranslationProgress::Next(int start) const {
  for (int i = std::max(0, start);
       i < static_cast<int>(m_elements->size()); ++i) {
    if (std::holds_alternative<TranslationTarget>(
            (*m_elements)[static_cast<std::size_t>(i)].first)) {
      return i;
    }
  }
  return -1;
}

int TranslationProgress::Previous(int start) const {
  for (int i = std::min(start, static_cast<int>(m_elements->size()) - 1);
       i >= 0; --i) {
    if (std::holds_alternative<TranslationTarget>(
            (*m_elements)[static_cast<std::size_t>(i)].first)) {
      return i;
    }
  }
  return -1;
}

wpi::math::Translation2d TranslationProgress::TranslationAt(int index) const {
  if (index < 0) {
    return m_origin;
  }
  return std::get<TranslationTarget>(
             (*m_elements)[static_cast<std::size_t>(index)].first)
      .translation;
}

double TranslationProgress::Project(const wpi::math::Translation2d& start,
                                    const wpi::math::Translation2d& end,
                                    const wpi::math::Translation2d& point) {
  const double dx = end.X().value() - start.X().value();
  const double dy = end.Y().value() - start.Y().value();
  const double lengthSquared = dx * dx + dy * dy;
  // Note this epsilon is compared against a *squared* length while every other
  // degeneracy check compares a length. That asymmetry is the Java line's and
  // is preserved deliberately.
  if (lengthSquared < kProjectionLengthSquaredEpsilon) {
    return 0;
  }
  return detail::Clamp(((point.X().value() - start.X().value()) * dx +
                        (point.Y().value() - start.Y().value()) * dy) /
                           lengthSquared,
                       0.0, 1.0);
}

}  // namespace bline::following
