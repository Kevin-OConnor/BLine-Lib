// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <wpi/util/json.hpp>

#include "bline/path/HandoffMode.hpp"
#include "bline/path/Path.hpp"
#include "bline/path/ProjectDefaults.hpp"

/**
 * Loads paths and global constraints from JSON.
 *
 * The C++ line of `frc.robot.lib.BLine.JsonUtils`, rewritten onto
 * `wpi::util::json`. The Java line's `com.googlecode.json-simple` dependency has
 * no counterpart here and is not needed: wpiutil ships a JSON parser.
 *
 * ### Expected layout
 *
 * ```
 * deploy/
 *   autos/
 *     config.json          global constraints
 *     paths/
 *       myPath.json        individual paths
 * ```
 *
 * ### The loader is deliberately forgiving
 *
 * Neither line insists that a document match one schema. For each value it wants
 * it looks, in order, in a preferred container, then at the document root, then
 * recursively through the whole document for the first object carrying that key
 * -- trying each of several accepted spellings at every stage. When it cannot
 * find a global constraint at all it substitutes a documented fallback rather
 * than failing. That is what lets a path file written by an older or newer
 * editor keep loading, and it is preserved exactly.
 *
 * It has one consequence worth knowing about, and it is the one place the two
 * lines can genuinely disagree. When a document contains *several* objects that
 * could answer a lookup, "first" is decided by the order a JSON object's members
 * are visited -- and the two lines do not agree on that order. Java's
 * `JSONObject` is a `HashMap`, so it iterates in hash order; `wpi::util::json`
 * stores members in a `wpi::util::StringMap`, which is a `std::map`, so this line
 * iterates in sorted key order. Both are deterministic, neither matches the
 * document, and they are not the same. An unambiguous document -- one where
 * exactly one object carries the keys, which is every document either editor
 * writes -- loads identically. See `JsonUtilsTest.cpp`.
 */
namespace bline::path::JsonPathCodec {

/**
 * Path components parsed out of a document, before a Path is built from them.
 *
 * Useful for inspecting what a document actually said, and for separating parse
 * cost from construction cost when measuring.
 */
struct ParsedPathComponents {
  /** The parsed elements, in document order. */
  std::vector<PathElement> elements;
  /** The parsed path-specific constraints. */
  PathConstraints constraints;
  /** The global constraints the path should resolve against. */
  DefaultGlobalConstraints defaultGlobalConstraints;

  /** Builds a Path from these components. */
  Path ToPath() const;
};

/**
 * The default directory auto routines are loaded from: the `autos` subdirectory
 * of the deploy directory.
 *
 * A function rather than Java's `public static final File`, because it has to
 * ask `wpi::filesystem` where the deploy directory is and that is not something
 * to do during static initialization. The answer is computed once.
 */
const std::filesystem::path& ProjectRoot();

/**
 * Loads a path from `<autosDir>/paths/<pathFileName>`.
 *
 * Global constraints come from `<autosDir>/config.json`, unless the path
 * document carries its own `default_global_constraints`.
 *
 * @throws std::runtime_error if the file cannot be read or parsed.
 */
Path LoadPath(const std::filesystem::path& autosDir,
              std::string_view pathFileName);

/**
 * Loads a path from `<ProjectRoot()>/paths/<pathFileName>`.
 *
 * @throws std::runtime_error if the file cannot be read or parsed.
 */
Path LoadPath(std::string_view pathFileName);

/** Builds a path from an already-parsed document. */
Path LoadPath(const wpi::util::json& json,
              const DefaultGlobalConstraints& defaultGlobalConstraints);

/**
 * Builds a path from a JSON string, for documents that did not come from a file.
 *
 * @throws std::runtime_error if the string cannot be parsed.
 */
Path LoadPathFromJsonString(
    std::string_view pathJson,
    const DefaultGlobalConstraints& defaultGlobalConstraints);

/**
 * Parses a document into components without building a Path.
 *
 * @param pathJson The document.
 * @param defaultGlobalConstraints Globals to use. `std::nullopt` means take them
 *     from the document's own `default_global_constraints` if it has one, and
 *     otherwise from `<ProjectRoot()>/config.json`.
 * @throws std::runtime_error if globals are needed from disk and cannot be read.
 */
ParsedPathComponents ParsePathComponents(
    const wpi::util::json& pathJson,
    std::optional<DefaultGlobalConstraints> defaultGlobalConstraints);

/**
 * Loads global constraints from `<autosDir>/config.json`.
 *
 * Individual values that the document does not supply fall back to
 * FallbackGlobalConstraints() rather than failing.
 *
 * @throws std::runtime_error if the file cannot be read or parsed.
 */
/**
 * Loads the whole project configuration from `<autosDir>/config.json`: the
 * numerical defaults and the fallback handoff mode together.
 *
 * Reading does not install anything. Pass the result to Path::SetProjectDefaults
 * to make it take effect.
 *
 * @throws std::runtime_error if the file cannot be read or parsed.
 */
ProjectDefaults LoadProjectDefaults(const std::filesystem::path& autosDir);

/** The fallback handoff mode a parsed document declares, or kRadius. */
HandoffMode ParseDefaultHandoffMode(const wpi::util::json& json);

DefaultGlobalConstraints LoadGlobalConstraints(
    const std::filesystem::path& autosDir);

/** Parses global constraints out of an already-parsed document. */
DefaultGlobalConstraints ParseDefaultGlobalConstraints(
    const wpi::util::json& json);

/**
 * The values substituted for global constraints a document does not supply.
 *
 * Exposed because a team debugging a config that is not taking effect wants to
 * be able to compare against these, and because the Java line's equivalent
 * constant is what its tests assert on.
 */
const DefaultGlobalConstraints& FallbackGlobalConstraints();

}  // namespace bline::path::JsonPathCodec
