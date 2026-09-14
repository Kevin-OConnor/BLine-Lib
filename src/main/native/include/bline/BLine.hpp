// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

/**
 * BLine-Lib, the C++ line.
 *
 * This is the Phase 1 placeholder library. It exists so that the vendordep, the
 * five-platform native build, the Catch2 suite and the dual-language publication
 * can all be proven end to end before any tracking code is ported. The real API
 * arrives in Phases 2-6; see CPP_PORT_PLAN.md.
 *
 * The namespace is `bline`, not the Java line's `frc.robot.lib.BLine`: vendordep
 * headers are installed into a shared include directory in the consuming robot
 * project and need a prefix that will not collide with the team's own code.
 */
namespace bline {

/**
 * Returns true. Scaffolding: the only job of this symbol is to give the library a
 * translation unit and to let the test suite prove it linked against it on every
 * published platform. Phase 2 replaces it with the first ported utility.
 */
bool IsLinked();

}  // namespace bline
