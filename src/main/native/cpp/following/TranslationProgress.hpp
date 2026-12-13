// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <cstddef>
#include <vector>

#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>

#include "bline/path/PreparedPath.hpp"

/**
 * Tracks ordered translation targets and projects the robot onto their incoming
 * segments.
 *
 * The C++ line of `bline.following.TranslationProgress`. Internal: it lives in
 * the implementation directory rather than the installed include tree, which is
 * the closest C++ has to the Java class being package-private.
 */
namespace bline::following {

class TranslationProgress {
 public:
  static constexpr double kSegmentLengthEpsilonMeters = 1e-6;
  /** Retains the existing projection fallback for segments shorter than 1 mm. */
  static constexpr double kProjectionLengthSquaredEpsilon = 1e-6;

  /** The active segment and the robot's projected progress along it. */
  struct Segment {
    wpi::math::Translation2d startTranslation;
    wpi::math::Translation2d endTranslation;
    double segmentLength{};
    double segmentProgress{};

    bool IsDegenerate() const {
      return segmentLength < kSegmentLengthEpsilonMeters;
    }
  };

  /** Sideways offset from the active segment's line. Positive is to its left. */
  struct CrossTrack {
    wpi::math::Translation2d closestPoint;
    double errorMeters{};
    wpi::math::Translation2d leftNormal;
  };

  TranslationProgress(const std::vector<path::PreparedPath::Element>& elements,
                      const wpi::math::Pose2d& start);

  /** The index of the translation target currently being driven to. */
  int Index() const { return m_index; }

  /** Whether no translation target follows the active one. */
  bool IsLast() const { return Next(m_index + 1) < 0; }

  /** The active target's position. */
  wpi::math::Translation2d Target() const { return TranslationAt(m_index); }

  /**
   * Advances the cursor past every target the robot has reached.
   *
   * Deliberately drains through several in one call, which avoids a one-cycle
   * stall on a chain of tiny or degenerate segments.
   */
  void Advance(const wpi::math::Pose2d& pose);

  /** The active segment, measured from the previous target or the start pose. */
  Segment CurrentSegment(const wpi::math::Pose2d& pose) const;

  /** Distance from the robot through every remaining target, in order. */
  double RemainingDistance(const wpi::math::Pose2d& pose) const;

  /** Sideways distance to the active segment's line. */
  CrossTrack GetCrossTrack(const wpi::math::Pose2d& pose) const;

  /** Whether the event at `eventIndex` has been passed. */
  bool EventReached(int eventIndex, const wpi::math::Pose2d& pose) const;

 private:
  int Next(int start) const;
  int Previous(int start) const;
  wpi::math::Translation2d TranslationAt(int index) const;
  static double Project(const wpi::math::Translation2d& start,
                        const wpi::math::Translation2d& end,
                        const wpi::math::Translation2d& point);

  const std::vector<path::PreparedPath::Element>* m_elements;
  wpi::math::Translation2d m_origin;
  int m_index{};
};

}  // namespace bline::following
