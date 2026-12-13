// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

/**
 * BLine-Lib, the C++ line: umbrella header.
 *
 * Including this pulls in every part of the library. Robot code that only needs
 * one piece should include that header directly; this exists so that a consumer
 * verifying an install has one obvious thing to include.
 *
 * The namespaces mirror the Java line's packages, one level down from `bline`
 * so that a vendordep header tree installed beside the team's own code cannot
 * collide with it:
 *
 *   - `bline::path`      the path model, its JSON codec and the prepared
 *                        execution snapshot
 *   - `bline::field`     field flipping and Field2d drawing
 *   - `bline::following` the drivetrain-agnostic follower and its rate limiters
 *   - `bline::commands`  the Commands v2 adapters
 *
 * `bline::following::FollowerSession` is the whole tracking engine with no
 * dependency on a command framework. That separation is upstream's, and it is
 * what lets the Python line wrap this code rather than re-implement it.
 */

#include "bline/Alerts.hpp"
#include "bline/commands/BLineCommandsV2.hpp"
#include "bline/commands/FollowPathV2.hpp"
#include "bline/field/BLineField.hpp"
#include "bline/field/FlippingUtil.hpp"
#include "bline/following/DriveType.hpp"
#include "bline/following/FollowerSession.hpp"
#include "bline/following/HolonomicRateLimiter.hpp"
#include "bline/following/TankRateLimiter.hpp"
#include "bline/path/DriveDirection.hpp"
#include "bline/path/HandoffMode.hpp"
#include "bline/path/JsonPathCodec.hpp"
#include "bline/path/Path.hpp"
#include "bline/path/PreparedPath.hpp"
#include "bline/path/ProjectDefaults.hpp"
