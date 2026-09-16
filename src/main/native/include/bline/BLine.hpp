// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

/**
 * BLine-Lib, the C++ line: umbrella header.
 *
 * Including this pulls in every part of the library that has been ported so far.
 * Robot code that only needs one piece should include that header directly;
 * this exists so that a consumer verifying an install has one obvious thing to
 * include.
 *
 * The namespace is `bline`, not the Java line's `frc.robot.lib.BLine`: vendordep
 * headers are installed into a shared include directory in the consuming robot
 * project and need a prefix that will not collide with the team's own code.
 *
 * Ported so far (CPP_PORT_PLAN.md phases 2-5): the leaf utilities, the path
 * model, JSON loading and the `FollowPath` tracking command. `BLineField` and
 * `BLineCommands` arrive in phase 6.
 */

#include "bline/ChassisRateLimiter.hpp"
#include "bline/Alerts.hpp"
#include "bline/FlippingUtil.hpp"
#include "bline/FollowPath.hpp"
#include "bline/JsonUtils.hpp"
#include "bline/Path.hpp"
