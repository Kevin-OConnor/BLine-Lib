// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include "bline/path/HandoffMode.hpp"
#include "bline/path/Path.hpp"

namespace bline::path {

/**
 * Immutable project defaults: numerical constraints and the fallback handoff
 * mode.
 *
 * The C++ line of `bline.path.ProjectDefaults`. Loading this value does not
 * change any path. Install it with Path::SetProjectDefaults to affect subsequent
 * executions; a follower that is already running keeps the snapshot it prepared.
 *
 * ```
 * auto defaults = bline::path::Path::LoadProjectDefaults(autosDir);
 * bline::path::Path::SetProjectDefaults(defaults);
 * ```
 */
struct ProjectDefaults {
  /** Numerical defaults shared by paths without explicit overrides. */
  DefaultGlobalConstraints constraints{};
  /** Fallback when neither the element nor the path specifies a mode. */
  HandoffMode handoffMode{HandoffMode::kRadius};

  /** Memberwise equality. */
  bool operator==(const ProjectDefaults&) const = default;
};

}  // namespace bline::path
