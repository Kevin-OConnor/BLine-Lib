// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

namespace bline::path {

/**
 * Which end of a tank robot leads along the authored path; element order is
 * unchanged.
 *
 * The C++ line of `bline.path.DriveDirection`. Backward travel does not reverse
 * the path: the robot drives the same elements in the same order with its back
 * leading.
 */
enum class DriveDirection {
  /** Drive toward targets with the front of the robot leading. */
  kForward,
  /** Drive toward targets with the back of the robot leading. */
  kBackward
};

}  // namespace bline::path
