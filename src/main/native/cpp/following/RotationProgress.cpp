// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "RotationProgress.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>
#include <variant>

#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/util/MathUtil.hpp>

#include "bline/detail/JavaMath.hpp"

namespace bline::following {

using path::PathElement;
using path::RotationTarget;
using path::TranslationTarget;

namespace {

double AngleModulus(double radians) {
  return wpi::math::AngleModulus(wpi::units::radian_t{radians}).value();
}

wpi::math::Translation2d Meters(double x, double y) {
  return wpi::math::Translation2d{wpi::units::meter_t{x},
                                  wpi::units::meter_t{y}};
}

/**
 * Java's `Translation2d.interpolate`, which the C++ geometry type does not
 * have. Spelled as `MathUtil.interpolate` is, including the clamp, so the two
 * lines agree at and outside the endpoints.
 */
wpi::math::Translation2d Interpolate(const wpi::math::Translation2d& start,
                                     const wpi::math::Translation2d& end,
                                     double t) {
  const double clamped = detail::Clamp(t, 0.0, 1.0);
  return Meters(
      start.X().value() + (end.X().value() - start.X().value()) * clamped,
      start.Y().value() + (end.Y().value() - start.Y().value()) * clamped);
}

}  // namespace

double RotationProgress::Segment::Ratio(
    const wpi::math::Translation2d& point) const {
  if (length < kEpsilon) {
    return 1;
  }
  const wpi::math::Translation2d delta = point - start;
  const wpi::math::Translation2d direction = end - start;
  return detail::Clamp((delta.X().value() * direction.X().value() +
                        delta.Y().value() * direction.Y().value()) /
                           (length * length),
                       0.0, 1.0);
}

double RotationProgress::Segment::Project(
    const wpi::math::Translation2d& point) const {
  return startS + length * Ratio(point);
}

double RotationProgress::Segment::Distance(
    const wpi::math::Translation2d& point) const {
  return Interpolate(start, end, Ratio(point)).Distance(point).value();
}

double RotationProgress::Segment::Along(
    const wpi::math::Translation2d& movement) const {
  const wpi::math::Translation2d direction = end - start;
  return movement.X().value() * direction.X().value() +
         movement.Y().value() * direction.Y().value();
}

RotationProgress::RotationProgress(const std::vector<PathElement>& elements,
                                   const wpi::math::Pose2d& startPose)
    : m_initialHeading{startPose.Rotation().Radians().value()},
      m_previousPosition{startPose.Translation()} {
  wpi::math::Translation2d previous = m_previousPosition;
  double s = 0;
  for (int i = 0; i < static_cast<int>(elements.size()); ++i) {
    if (const auto* target =
            std::get_if<TranslationTarget>(&elements[static_cast<std::size_t>(i)])) {
      const double length = previous.Distance(target->translation).value();
      m_segments.push_back(
          Segment{i, previous, target->translation, s, length});
      s += length;
      previous = target->translation;
    }
  }

  for (int i = 0; i < static_cast<int>(elements.size()); ++i) {
    const auto* rotation =
        std::get_if<RotationTarget>(&elements[static_cast<std::size_t>(i)]);
    if (rotation == nullptr) {
      continue;
    }
    const Segment* owning = nullptr;
    for (const Segment& segment : m_segments) {
      if (segment.targetIndex > i) {
        owning = &segment;
        break;
      }
    }
    if (owning != nullptr) {
      m_frames.push_back(
          Frame{i,
                owning->startS +
                    detail::Clamp(rotation->tRatio, 0.0, 1.0) * owning->length,
                rotation->rotation.Radians().value(),
                rotation->profiledRotation});
    }
  }

  // Stable, so equal-distance authored targets keep path order and deliberately
  // resolve to the last of them. std::sort would not guarantee that.
  std::stable_sort(m_frames.begin(), m_frames.end(),
                   [](const Frame& a, const Frame& b) { return a.s < b.s; });

  // Unwrap, so interpolating between consecutive targets always takes the
  // shortest way round rather than crossing the +/-pi seam.
  double unwrapped = m_initialHeading;
  for (Frame& frame : m_frames) {
    unwrapped += AngleModulus(frame.theta - unwrapped);
    frame.theta = unwrapped;
  }
}

RotationProgress::Sample RotationProgress::Update(
    const wpi::math::Translation2d& position, int authorizedTranslationIndex) {
  if (m_segments.empty()) {
    return Sample{m_initialHeading, -1, -1, 0};
  }

  while (m_segmentIndex + 1 < m_segments.size() &&
         m_segments[m_segmentIndex].length < kEpsilon &&
         m_segments[m_segmentIndex + 1].targetIndex <=
             authorizedTranslationIndex) {
    ++m_segmentIndex;
  }

  const Segment& oldSegment = m_segments[m_segmentIndex];
  const double oldS = detail::Max(m_acceptedS, oldSegment.Project(position));
  const double oldHeading = Heading(oldS);
  const wpi::math::Translation2d movement = position - m_previousPosition;
  bool switched = false;

  while (m_segmentIndex + 1 < m_segments.size()) {
    const Segment& current = m_segments[m_segmentIndex];
    const Segment& next = m_segments[m_segmentIndex + 1];
    if (next.targetIndex > authorizedTranslationIndex) {
      break;
    }
    // Coincident or retraced legs need traversal and motion direction to break
    // the distance tie; distance alone cannot tell them apart.
    const bool retracing =
        std::abs(current.Distance(position) - next.Distance(position)) <=
            kEpsilon &&
        current.Along(movement) < -kEpsilon && next.Along(movement) > kEpsilon;
    if (current.length < kEpsilon || current.Ratio(position) >= 1 - kEpsilon ||
        next.Distance(position) + kEpsilon < current.Distance(position) ||
        retracing) {
      ++m_segmentIndex;
      switched = true;
    } else {
      break;
    }
  }

  m_acceptedS = detail::Max(oldS, m_segments[m_segmentIndex].Project(position));
  if (switched && m_acceptedS > oldS + kEpsilon) {
    const Frame* future = NextFrame(m_acceptedS);
    // Direct-heading targets stay immediate, as they did before.
    if (future != nullptr && future->interpolate &&
        std::abs(Heading(m_acceptedS) - oldHeading) > kEpsilon) {
      m_join = Join{m_acceptedS, oldHeading, future->s, future->theta};
      m_tailHeading.reset();
    } else if (future == nullptr &&
               std::abs(Heading(m_acceptedS) - oldHeading) > kEpsilon) {
      const Segment& segment = m_segments[m_segmentIndex];
      const double endS = segment.startS + segment.length;
      if (endS > m_acceptedS + kEpsilon) {
        m_join = Join{m_acceptedS, oldHeading, endS, FinalHeadingRadians()};
        m_tailHeading.reset();
      } else {
        m_tailHeading = oldHeading;
      }
    }
  }

  m_previousPosition = position;
  const Frame* next = NextFrame(m_acceptedS);
  const Frame* previous = PreviousFrame(m_acceptedS);
  const double startS = previous == nullptr ? 0 : previous->s;
  const double ratio =
      next == nullptr
          ? 1
          : detail::Clamp((m_acceptedS - startS) /
                              detail::Max(kEpsilon, next->s - startS),
                          0.0, 1.0);
  return Sample{Heading(m_acceptedS),
                next == nullptr ? -1 : next->elementIndex,
                previous == nullptr ? -1 : previous->elementIndex, ratio};
}

double RotationProgress::FinalHeadingRadians() const {
  return m_frames.empty() ? m_initialHeading : m_frames.back().theta;
}

int RotationProgress::FinalElementIndex() const {
  return m_frames.empty() ? -1 : m_frames.back().elementIndex;
}

wpi::math::Pose2d RotationProgress::TargetPose(int elementIndex) const {
  for (const Frame& frame : m_frames) {
    if (frame.elementIndex != elementIndex) {
      continue;
    }
    for (const Segment& segment : m_segments) {
      if (segment.startS + segment.length + kEpsilon < frame.s) {
        continue;
      }
      const double ratio =
          segment.length < kEpsilon
              ? 1.0
              : detail::Clamp((frame.s - segment.startS) / segment.length, 0.0,
                              1.0);
      return wpi::math::Pose2d{
          Interpolate(segment.start, segment.end, ratio),
          wpi::math::Rotation2d{wpi::units::radian_t{frame.theta}}};
    }
  }
  throw std::invalid_argument{
      std::format("Unknown rotation element {}", elementIndex)};
}

const RotationProgress::Frame* RotationProgress::NextFrame(double s) const {
  for (const Frame& frame : m_frames) {
    if (frame.s > s + kEpsilon) {
      return &frame;
    }
  }
  return nullptr;
}

const RotationProgress::Frame* RotationProgress::PreviousFrame(double s) const {
  const Frame* previous = nullptr;
  for (const Frame& frame : m_frames) {
    if (frame.s > s + kEpsilon) {
      break;
    }
    previous = &frame;
  }
  return previous;
}

double RotationProgress::Heading(double s) const {
  const Frame* next = NextFrame(s);
  if (next != nullptr && !next->interpolate) {
    return next->theta;
  }
  if (m_join && s >= m_join->s && s < m_join->endS) {
    return m_join->theta + (s - m_join->s) / (m_join->endS - m_join->s) *
                               (m_join->endTheta - m_join->theta);
  }
  if (next == nullptr) {
    return m_tailHeading.value_or(FinalHeadingRadians());
  }
  const Frame* previous = PreviousFrame(s);
  const double startS = previous == nullptr ? 0 : previous->s;
  const double startHeading =
      previous == nullptr ? m_initialHeading : previous->theta;
  return startHeading +
         detail::Clamp((s - startS) / (next->s - startS), 0.0, 1.0) *
             (next->theta - startHeading);
}

}  // namespace bline::following
