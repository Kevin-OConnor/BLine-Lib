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
 * The whole library is ported (CPP_PORT_PLAN.md phases 2-6): the leaf
 * utilities, the path model, JSON loading, the `FollowPath` tracking command and
 * the `BLineField` / `BLineCommands` integration helpers.
 */

#include "bline/ChassisRateLimiter.hpp"
#include "bline/Alerts.hpp"
#include "bline/BLineCommands.hpp"
#include "bline/BLineField.hpp"
#include "bline/FlippingUtil.hpp"
#include "bline/FollowPath.hpp"
#include "bline/JsonUtils.hpp"
#include "bline/Path.hpp"
