// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <optional>
#include <vector>

#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>

#include "bline/path/Path.hpp"

/**
 * Keeps the requested heading continuous when translation hands off early.
 *
 * The C++ line of `bline.following.RotationProgress`, and the piece of the
 * rearchitecture that is genuinely a new algorithm rather than a move. The
 * previous line selected a rotation target per cycle and interpolated by the
 * active segment's t-ratio; this one lays every target out along the path's
 * arc length in metres and samples a single continuous heading function.
 *
 * At a cut corner, the remaining interpolation starts from the heading that was
 * requested at the same robot position on the old segment, so the setpoint does
 * not jump when the translation cursor advances. PID and slew limits control
 * actual motion; this only decides what to ask for. Headings are unwrapped
 * radians, so interpolation never takes the long way round.
 *
 * Internal: implementation directory rather than the installed include tree.
 */
namespace bline::following {

class RotationProgress {
 public:
  /** What the model asks for this cycle. */
  struct Sample {
    double headingRadians{};
    int activeIndex{-1};
    int previousIndex{-1};
    double intervalProgress{};
  };

  RotationProgress(const std::vector<path::PathElement>& elements,
                   const wpi::math::Pose2d& startPose);

  /**
   * Samples the heading for `position`.
   *
   * `authorizedTranslationIndex` is the translation cursor: the model may
   * project onto a later segment only once translation has reached it, which
   * is what keeps an early handoff from pulling the heading forward.
   */
  Sample Update(const wpi::math::Translation2d& position,
                int authorizedTranslationIndex);

  /** The last authored heading, or the start heading when none was authored. */
  double FinalHeadingRadians() const;

  /** The element index of the last authored rotation target, or -1. */
  int FinalElementIndex() const;

  /**
   * Where on the path a rotation target sits, with its heading.
   *
   * @throws std::invalid_argument if `elementIndex` is not a rotation target.
   */
  wpi::math::Pose2d TargetPose(int elementIndex) const;

 private:
  static constexpr double kEpsilon = 1e-9;

  /** One translation leg, with its start arc length and length. */
  struct Segment {
    int targetIndex{};
    wpi::math::Translation2d start;
    wpi::math::Translation2d end;
    double startS{};
    double length{};

    double Ratio(const wpi::math::Translation2d& point) const;
    double Project(const wpi::math::Translation2d& point) const;
    double Distance(const wpi::math::Translation2d& point) const;
    double Along(const wpi::math::Translation2d& movement) const;
  };

  /** One authored rotation target, placed at an arc length. */
  struct Frame {
    int elementIndex{};
    double s{};
    double theta{};
    bool interpolate{};
  };

  /** A bridge that keeps the heading continuous across an early handoff. */
  struct Join {
    double s{};
    double theta{};
    double endS{};
    double endTheta{};
  };

  const Frame* NextFrame(double s) const;
  const Frame* PreviousFrame(double s) const;
  double Heading(double s) const;

  std::vector<Segment> m_segments;
  std::vector<Frame> m_frames;
  double m_initialHeading{};
  wpi::math::Translation2d m_previousPosition;
  std::size_t m_segmentIndex{};
  double m_acceptedS{};
  std::optional<Join> m_join;
  std::optional<double> m_tailHeading;
};

}  // namespace bline::following
