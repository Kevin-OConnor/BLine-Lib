// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

namespace bline::path {

/**
 * How an intermediate translation target hands control to the next target.
 *
 * The C++ line of `bline.path.HandoffMode`. This replaces the follower-level
 * `WithTRatioBasedTranslationHandoffs` switch the previous line carried: the
 * choice now belongs to the path, and to each element within it, so one
 * document can mix both.
 */
enum class HandoffMode {
  /** Switch when the robot is within the handoff distance of the target. */
  kRadius,
  /** Switch at projected segment progress, retaining the within-radius fallback. */
  kProgress
};

}  // namespace bline::path
