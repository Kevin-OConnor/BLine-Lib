// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

namespace bline::following {

/**
 * Drivetrain model selected by robot code, independent of editor preview
 * settings.
 *
 * The C++ line of `bline.following.DriveType`.
 */
enum class DriveType {
  /** Independent field translation and body rotation. */
  kSwerve,
  /** Forward velocity and body rotation, with no sideways velocity. */
  kTank,
  /** Holonomic translation with one shared linear acceleration budget. */
  kMecanum
};

}  // namespace bline::following
