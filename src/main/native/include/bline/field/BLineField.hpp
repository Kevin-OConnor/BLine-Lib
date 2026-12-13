// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <string>
#include <string_view>
#include <vector>

#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/smartdashboard/Field2d.hpp>

#include "bline/path/Path.hpp"

/**
 * Draws BLine paths on a WPILib `Field2d` widget.
 *
 * The C++ line of `frc.robot.lib.BLine.BLineField`. A BLine path is a polyline,
 * so it can be drawn straight from Path::GetTranslations().
 *
 * ```
 * wpi::Field2d field;
 *
 * bline::field::BLineField::DrawPath(&field, scoreTwoPath);
 * bline::field::BLineField::DrawPath(&field, "Leave", leavePath);
 * ```
 *
 * ### Why object names end in "Trajectory"
 *
 * Each `FieldObject2d` is published as a list of poses, and Elastic decides
 * whether to draw one as a connected polyline or as individual arrow markers
 * from the object's name and size: it connects the poses when the name ends in
 * `"trajectory"` (case-insensitively) or when there are more than eight of them.
 * These helpers append the suffix so a short path still renders as a clean line.
 * `Field2d` deals in poses rather than points, so display-only rotations are
 * synthesized from the polyline direction.
 *
 * ### The auto-naming registry, and where it differs from Java
 *
 * DrawPath(field, path) generates a stable name per (field, path) pair so the
 * same path keeps its display slot across redraws. Java holds that association
 * in a `WeakHashMap` keyed on the live objects, so entries disappear when the
 * field or path is collected. C++ has no weak-key map, so the registry keys on
 * addresses and holds them until ClearAutoNames() is called
 * (CPP_PORT_PLAN.md D5).
 *
 * Two consequences, both bounded and neither silent data corruption:
 *
 *   - **Entries are retained.** A few dozen bytes per (field, path) pair, for
 *     the life of the process unless cleared. For a robot program, where fields
 *     and paths are built once, this is nothing.
 *   - **An address can be reused.** If a Path is destroyed and a new one is
 *     allocated at the same address -- most plausibly with temporaries -- the
 *     new path inherits the old one's display slot and overwrites its drawing.
 *     The effect is a lost drawing, not a wrong one, and it is the same thing
 *     that happens when two paths are given the same explicit name. Pass a name
 *     explicitly, or keep paths in named variables, to avoid it entirely.
 */
namespace bline::field::BLineField {

// Aliased rather than written out at each use. The drawing functions take a
// parameter named `path`, which would otherwise shadow the `bline::path`
// namespace and make every qualified mention of the type ill-formed.
using Path = bline::path::Path;

/**
 * Draws a path's polyline under a generated, stable object name.
 *
 * The name is unique per field and path, and redrawing the same path on the
 * same field reuses it -- including after the path has been mutated, flipped or
 * mirrored, which is the behavior the Java suite pins.
 *
 * @param field The field widget to draw on. Must not be null.
 * @param path The path to draw.
 * @return The object name used.
 * @throws std::invalid_argument if `field` is null.
 */
std::string DrawPath(wpi::Field2d* field, const Path& path);

/**
 * Draws a path's polyline under the given object name.
 *
 * The name is trimmed, and `"Trajectory"` is appended unless it already ends
 * with that suffix case-insensitively. Reusing a name updates that same display
 * slot, by design.
 *
 * @param field The field widget to draw on. Must not be null.
 * @param objectName The object name, or the base to append the suffix to.
 * @param path The path to draw.
 * @return The object name used.
 * @throws std::invalid_argument if `field` is null or `objectName` is blank.
 */
std::string DrawPath(wpi::Field2d* field, std::string_view objectName,
                     const Path& path);

/**
 * Forgets every generated object name.
 *
 * This is what a `WeakHashMap` does for the Java line automatically, and it has
 * to be manual here. Call it after tearing down a `Field2d`, or from a test that
 * wants generated names to start from zero again. Names generated afterwards
 * restart at `BLinePath0Trajectory`. Drawings already published to the field are
 * not removed; only the association is.
 */
void ClearAutoNames();

/**
 * Converts polyline points into the poses `Field2d` displays, synthesizing each
 * rotation from the direction to the next distinct point.
 *
 * Exposed because it is the whole of the display geometry and is worth being
 * able to test and reuse without a `Field2d` in hand. The final point, and any
 * run of coincident points at the end, inherit the last direction computed.
 */
std::vector<wpi::math::Pose2d> ToPoses(
    const std::vector<wpi::math::Translation2d>& points);

}  // namespace bline::field::BLineField
