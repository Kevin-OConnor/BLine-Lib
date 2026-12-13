// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/path/JsonPathCodec.hpp"

#include "bline/path/ProjectDefaults.hpp"

#include <array>
#include <cerrno>
#include <cstdlib>
#include <expected>
#include <fstream>
#include <span>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <wpi/system/Filesystem.hpp>

#include "bline/Alerts.hpp"

namespace bline::path::JsonPathCodec {

namespace {

using wpi::util::json;

/**
 * Accepted spellings for each path constraint, in preference order.
 *
 * One spelling each today; the shape is the Java line's, and it is what makes
 * adding an alias for a renamed editor key a one-line change.
 */
constexpr std::string_view kPathMaxVelMps[] = {"max_velocity_meters_per_sec"};
constexpr std::string_view kPathMaxAccMps2[] = {
    "max_acceleration_meters_per_sec2"};
constexpr std::string_view kPathMaxVelDeg[] = {"max_velocity_deg_per_sec"};
constexpr std::string_view kPathMaxAccDeg2[] = {"max_acceleration_deg_per_sec2"};
constexpr std::string_view kPathMinVelMps[] = {"min_velocity_meters_per_sec"};
constexpr std::string_view kPathMinVelDeg[] = {"min_velocity_deg_per_sec"};
constexpr std::string_view kPathEndTransTol[] = {
    "end_translation_tolerance_meters"};
constexpr std::string_view kPathEndRotTol[] = {"end_rotation_tolerance_deg"};

constexpr std::span<const std::string_view> kPathConstraintKeyAliases[] = {
    kPathMaxVelMps,   kPathMaxAccMps2,  kPathMaxVelDeg,  kPathMaxAccDeg2,
    kPathMinVelMps,   kPathMinVelDeg,   kPathEndTransTol, kPathEndRotTol};

/** Accepted spellings for each global constraint: the `default_` form or not. */
constexpr std::string_view kGlobalMaxVelMps[] = {
    "default_max_velocity_meters_per_sec", "max_velocity_meters_per_sec"};
constexpr std::string_view kGlobalMaxAccMps2[] = {
    "default_max_acceleration_meters_per_sec2",
    "max_acceleration_meters_per_sec2"};
constexpr std::string_view kGlobalMaxVelDeg[] = {
    "default_max_velocity_deg_per_sec", "max_velocity_deg_per_sec"};
constexpr std::string_view kGlobalMaxAccDeg2[] = {
    "default_max_acceleration_deg_per_sec2", "max_acceleration_deg_per_sec2"};
constexpr std::string_view kGlobalEndTransTol[] = {
    "default_end_translation_tolerance_meters",
    "end_translation_tolerance_meters"};
constexpr std::string_view kGlobalEndRotTol[] = {
    "default_end_rotation_tolerance_deg", "end_rotation_tolerance_deg"};
constexpr std::string_view kGlobalHandoff[] = {
    "default_intermediate_handoff_radius_meters",
    "intermediate_handoff_radius_meters"};

constexpr std::span<const std::string_view> kGlobalConstraintKeyAliases[] = {
    kGlobalMaxVelMps,   kGlobalMaxAccMps2,  kGlobalMaxVelDeg,
    kGlobalMaxAccDeg2,  kGlobalEndTransTol, kGlobalEndRotTol,
    kGlobalHandoff};

// ---------------------------------------------------------------------------
// Value coercion
// ---------------------------------------------------------------------------

std::string_view Trim(std::string_view text) {
  constexpr std::string_view kSpace = " \t\n\r\f\v";
  std::size_t begin = text.find_first_not_of(kSpace);
  if (begin == std::string_view::npos) {
    return {};
  }
  return text.substr(begin, text.find_last_not_of(kSpace) - begin + 1);
}

/**
 * Java's `toDouble`: a number as itself, a string parsed, anything else absent.
 *
 * The numeric-string coercion is not incidental. Editors have written constraint
 * values as strings, and both lines accept them.
 */
std::optional<double> ToDouble(const json* value) {
  if (value == nullptr) {
    return std::nullopt;
  }
  if (value->is_number()) {
    return value->get_number();
  }
  if (value->is_string()) {
    const std::string text{Trim(value->get_string())};
    if (text.empty()) {
      return std::nullopt;
    }
    errno = 0;
    char* end = nullptr;
    double parsed = std::strtod(text.c_str(), &end);
    // Java's Double.parseDouble rejects trailing garbage, so this does too.
    if (end != text.c_str() + text.size()) {
      return std::nullopt;
    }
    return parsed;
  }
  return std::nullopt;
}

/** Java's `toInt`. A fractional number truncates toward zero, as intValue does. */
std::optional<int> ToInt(const json* value) {
  if (value == nullptr) {
    return std::nullopt;
  }
  if (value->is_number()) {
    return static_cast<int>(value->get_number());
  }
  if (value->is_string()) {
    const std::string text{Trim(value->get_string())};
    if (text.empty()) {
      return std::nullopt;
    }
    errno = 0;
    char* end = nullptr;
    long parsed = std::strtol(text.c_str(), &end, 10);
    if (end != text.c_str() + text.size() || errno == ERANGE) {
      return std::nullopt;
    }
    return static_cast<int>(parsed);
  }
  return std::nullopt;
}

// ---------------------------------------------------------------------------
// Fuzzy lookup
// ---------------------------------------------------------------------------

/** The nested object at `key`, or null if absent or not an object. */
const json* GetNestedObject(const json* node, std::string_view key) {
  if (node == nullptr || !node->is_object()) {
    return nullptr;
  }
  const json* value = node->lookup(key);
  return (value != nullptr && value->is_object()) ? value : nullptr;
}

/**
 * A present, non-null member. JSON null counts as absent, matching Java, where
 * `lookupDirect` returns empty for a null value.
 */
const json* LookupDirect(const json* node, std::string_view key) {
  if (node == nullptr || !node->is_object()) {
    return nullptr;
  }
  const json* value = node->lookup(key);
  return (value != nullptr && !value->is_null()) ? value : nullptr;
}

/**
 * Depth-first search for the first non-null value under `key`, anywhere.
 *
 * A null value at a matching key does not stop the search: Java checks
 * `containsKey` and then the value, and falls through into the children when the
 * value is null. Preserved.
 */
const json* FindFirstValueByKey(const json* node, std::string_view key) {
  if (node == nullptr) {
    return nullptr;
  }
  if (node->is_object()) {
    const json* value = node->lookup(key);
    if (value != nullptr && !value->is_null()) {
      return value;
    }
    // Sorted key order here; Java uses HashMap order. See the header.
    for (const auto& [childKey, child] : node->get_object()) {
      if (const json* found = FindFirstValueByKey(&child, key)) {
        return found;
      }
    }
  } else if (node->is_array()) {
    for (const json& child : node->get_array()) {
      if (const json* found = FindFirstValueByKey(&child, key)) {
        return found;
      }
    }
  }
  return nullptr;
}

/**
 * Java's `lookupValueByKeys`: the preferred container first, trying every
 * spelling, then the root, then the whole document recursively.
 *
 * The three stages run to completion in turn rather than interleaving, so a
 * second-choice spelling in the preferred container beats a first-choice
 * spelling at the root.
 */
const json* LookupValueByKeys(const json* preferredContainer, const json* rootJson,
                              std::span<const std::string_view> keys) {
  for (std::string_view key : keys) {
    if (const json* found = LookupDirect(preferredContainer, key)) {
      return found;
    }
  }
  for (std::string_view key : keys) {
    if (const json* found = LookupDirect(rootJson, key)) {
      return found;
    }
  }
  for (std::string_view key : keys) {
    if (const json* found = FindFirstValueByKey(rootJson, key)) {
      return found;
    }
  }
  return nullptr;
}

const json* LookupValueByKeys(const json* preferredContainer, const json* rootJson,
                              std::string_view key) {
  std::array<std::string_view, 1> keys{key};
  return LookupValueByKeys(preferredContainer, rootJson, keys);
}

void CollectJsonObjects(const json* node, std::vector<const json*>& out) {
  if (node == nullptr) {
    return;
  }
  if (node->is_object()) {
    out.push_back(node);
    for (const auto& [key, child] : node->get_object()) {
      CollectJsonObjects(&child, out);
    }
  } else if (node->is_array()) {
    for (const json& child : node->get_array()) {
      CollectJsonObjects(&child, out);
    }
  }
}

int CountMatchingKeys(const json* node,
                      std::span<const std::span<const std::string_view>> keyAliases) {
  int score = 0;
  for (std::span<const std::string_view> aliases : keyAliases) {
    for (std::string_view alias : aliases) {
      if (LookupDirect(node, alias) != nullptr) {
        score++;
        break;
      }
    }
  }
  return score;
}

/**
 * The object carrying the most of the wanted keys, or null if none carries any.
 *
 * Ties go to whichever was collected first, because the comparison is a strict
 * `>`. Collection order is document order for arrays and sorted key order for
 * objects, which is the divergence from Java described in the header.
 */
const json* FindBestObjectContainingKeys(
    const json* rootJson,
    std::span<const std::span<const std::string_view>> keyAliases) {
  std::vector<const json*> objects;
  CollectJsonObjects(rootJson, objects);

  const json* best = nullptr;
  int bestScore = 0;
  for (const json* candidate : objects) {
    int score = CountMatchingKeys(candidate, keyAliases);
    if (score > bestScore) {
      bestScore = score;
      best = candidate;
    }
  }
  return best;
}

double ReadDoubleConstraintValue(const json* preferredContainer,
                                 const json* rootJson,
                                 std::string_view primaryKey,
                                 double fallbackValue,
                                 std::span<const std::string_view> aliases) {
  std::vector<std::string_view> keys;
  keys.reserve(aliases.size() + 1);
  keys.push_back(primaryKey);
  for (std::string_view alias : aliases) {
    keys.push_back(alias);
  }

  const json* raw = LookupValueByKeys(preferredContainer, rootJson, keys);
  if (raw == nullptr) {
    // Java writes this to System.err. On this line it is an alert, so a config
    // that silently fell back to library defaults is visible on the dashboard
    // rather than in a console nobody is reading.
    bline::detail::RaiseAlert("json-missing-constraint", wpi::util::Alert::Level::MEDIUM,
                       "BLine JsonUtils: Missing constraint key '{}', using "
                       "fallback value {}",
                       primaryKey, fallbackValue);
    return fallbackValue;
  }

  std::optional<double> parsed = ToDouble(raw);
  if (!parsed) {
    bline::detail::RaiseAlert("json-non-numeric-constraint",
                       wpi::util::Alert::Level::MEDIUM,
                       "BLine JsonUtils: Constraint key '{}' must be numeric, "
                       "using fallback value {}",
                       primaryKey, fallbackValue);
    return fallbackValue;
  }
  return *parsed;
}

// ---------------------------------------------------------------------------
// Element and constraint parsing
// ---------------------------------------------------------------------------

/** The `t_ratio` of an element, defaulting to 0.5 as the Java line does. */
double ReadTRatio(const json& elementJson) {
  const json* value = elementJson.lookup("t_ratio");
  if (value != nullptr && value->is_number()) {
    return value->get_number();
  }
  return 0.5;
}

/**
 * Java's `profiledObj != null && (Boolean) profiledObj`: absent means false, and
 * so does any non-boolean value.
 */
bool ReadProfiledRotation(const json& elementJson) {
  const json* value = elementJson.lookup("profiled_rotation");
  return value != nullptr && value->is_bool() && value->get_bool();
}

std::optional<double> ReadHandoffRadius(const json& translationJson) {
  const json* value =
      translationJson.lookup("intermediate_handoff_radius_meters");
  if (value != nullptr && value->is_number()) {
    return value->get_number();
  }
  return std::nullopt;
}

/**
 * Reads an element's or a document's handoff mode.
 *
 * Case-insensitive, matching Java's `HandoffMode.valueOf(name.toUpperCase())`.
 * An unrecognised spelling is an error rather than a silent fallback: the
 * difference between radius and progress handoffs is visible on the field, so
 * a typo must not quietly pick one.
 */
std::optional<HandoffMode> ReadHandoffMode(const json* value,
                                           std::string_view context) {
  if (value == nullptr || value->is_null()) {
    return std::nullopt;
  }
  if (!value->is_string()) {
    throw std::runtime_error{
        std::format("{}: expected a string handoff mode", context)};
  }
  std::string name{value->get_string()};
  for (char& c : name) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  if (name == "RADIUS") {
    return HandoffMode::kRadius;
  }
  if (name == "PROGRESS") {
    return HandoffMode::kProgress;
  }
  throw std::runtime_error{std::format(
      "{}: expected \"radius\" or \"progress\", received {}", context, name)};
}

std::optional<TranslationTarget> ParseTranslationTarget(const json& node) {
  const json* x = node.lookup("x_meters");
  const json* y = node.lookup("y_meters");
  if (x == nullptr || !x->is_number() || y == nullptr || !y->is_number()) {
    // Java casts to Number unchecked here and would throw. Skipping the element
    // is the one place this line is more forgiving than its counterpart, because
    // a NullPointerException out of a path load is not a useful robot behavior.
    return std::nullopt;
  }
  return TranslationTarget{
      wpi::math::Translation2d{wpi::units::meter_t{x->get_number()},
                               wpi::units::meter_t{y->get_number()}},
      ReadHandoffRadius(node),
      ReadHandoffMode(node.lookup("handoff_mode"), "handoff_mode")};
}

std::optional<RotationTarget> ParseRotationTarget(const json& node) {
  const json* radians = node.lookup("rotation_radians");
  if (radians == nullptr || !radians->is_number()) {
    return std::nullopt;
  }
  return RotationTarget{
      wpi::math::Rotation2d{wpi::units::radian_t{radians->get_number()}},
      ReadTRatio(node), ReadProfiledRotation(node)};
}

std::vector<PathElement> ParsePathElements(const json& rootJson) {
  std::vector<PathElement> elements;

  const json* pathElementsJson = rootJson.lookup("path_elements");
  if (pathElementsJson == nullptr || !pathElementsJson->is_array()) {
    return elements;
  }

  for (const json& elementJson : pathElementsJson->get_array()) {
    if (!elementJson.is_object()) {
      continue;
    }
    const json* typeJson = elementJson.lookup("type");
    if (typeJson == nullptr || !typeJson->is_string()) {
      continue;
    }
    const std::string& type = typeJson->get_string();

    if (type == "translation") {
      if (std::optional<TranslationTarget> target =
              ParseTranslationTarget(elementJson)) {
        elements.emplace_back(*target);
      }
    } else if (type == "rotation") {
      if (std::optional<RotationTarget> target =
              ParseRotationTarget(elementJson)) {
        elements.emplace_back(*target);
      }
    } else if (type == "event_trigger") {
      const json* libKey = elementJson.lookup("lib_key");
      if (libKey == nullptr || !libKey->is_string()) {
        continue;
      }
      elements.emplace_back(
          EventTrigger{ReadTRatio(elementJson), libKey->get_string()});
    } else if (type == "waypoint") {
      const json* translationJson = GetNestedObject(&elementJson,
                                                    "translation_target");
      if (translationJson == nullptr) {
        continue;
      }
      const json* rotationJson = GetNestedObject(&elementJson, "rotation_target");
      if (rotationJson == nullptr) {
        continue;
      }
      std::optional<TranslationTarget> translation =
          ParseTranslationTarget(*translationJson);
      std::optional<RotationTarget> rotation = ParseRotationTarget(*rotationJson);
      if (!translation || !rotation) {
        continue;
      }
      elements.emplace_back(Waypoint{*translation, *rotation});
    }
  }
  return elements;
}

/** Java's `parseConstraint`: a non-empty array of well-formed ranges, or nothing. */
std::optional<std::vector<RangedConstraint>> ParseRangedConstraints(
    const json* constraintsJson, const json* rootJson, std::string_view key) {
  const json* arrayJson = LookupValueByKeys(constraintsJson, rootJson, key);
  if (arrayJson == nullptr || !arrayJson->is_array() ||
      arrayJson->get_array().empty()) {
    return std::nullopt;
  }

  std::vector<RangedConstraint> ranges;
  for (const json& entry : arrayJson->get_array()) {
    if (!entry.is_object()) {
      continue;
    }
    std::optional<double> value = ToDouble(entry.lookup("value"));
    std::optional<int> startOrdinal = ToInt(entry.lookup("start_ordinal"));
    std::optional<int> endOrdinal = ToInt(entry.lookup("end_ordinal"));
    if (!value || !startOrdinal || !endOrdinal) {
      continue;
    }
    ranges.push_back(RangedConstraint{*value, *startOrdinal, *endOrdinal});
  }
  if (ranges.empty()) {
    return std::nullopt;
  }
  return ranges;
}

PathConstraints ParsePathConstraints(const json& rootJson) {
  PathConstraints constraints;

  const json* constraintsJson = GetNestedObject(&rootJson, "constraints");
  if (constraintsJson == nullptr) {
    constraintsJson =
        FindBestObjectContainingKeys(&rootJson, kPathConstraintKeyAliases);
  }

  if (auto ranges = ParseRangedConstraints(constraintsJson, &rootJson,
                                           "max_velocity_meters_per_sec")) {
    constraints.SetMaxVelocityMetersPerSec(std::move(*ranges));
  }
  if (auto ranges = ParseRangedConstraints(constraintsJson, &rootJson,
                                           "max_acceleration_meters_per_sec2")) {
    constraints.SetMaxAccelerationMetersPerSec2(std::move(*ranges));
  }
  if (auto ranges = ParseRangedConstraints(constraintsJson, &rootJson,
                                           "max_velocity_deg_per_sec")) {
    constraints.SetMaxVelocityDegPerSec(std::move(*ranges));
  }
  if (auto ranges = ParseRangedConstraints(constraintsJson, &rootJson,
                                           "max_acceleration_deg_per_sec2")) {
    constraints.SetMaxAccelerationDegPerSec2(std::move(*ranges));
  }
  if (auto ranges = ParseRangedConstraints(constraintsJson, &rootJson,
                                           "min_velocity_meters_per_sec")) {
    constraints.SetMinVelocityMetersPerSec(std::move(*ranges));
  }
  if (auto ranges = ParseRangedConstraints(constraintsJson, &rootJson,
                                           "min_velocity_deg_per_sec")) {
    constraints.SetMinVelocityDegPerSec(std::move(*ranges));
  }

  if (std::optional<double> value = ToDouble(LookupValueByKeys(
          constraintsJson, &rootJson, "end_translation_tolerance_meters"))) {
    constraints.SetEndTranslationToleranceMeters(*value);
  }
  if (std::optional<double> value = ToDouble(LookupValueByKeys(
          constraintsJson, &rootJson, "end_rotation_tolerance_deg"))) {
    constraints.SetEndRotationToleranceDeg(*value);
  }

  return constraints;
}

// ---------------------------------------------------------------------------
// File reading
// ---------------------------------------------------------------------------

std::string ReadWholeFile(const std::filesystem::path& file) {
  std::ifstream in{file, std::ios::binary};
  if (!in) {
    throw std::runtime_error{"Failed to open " + file.string()};
  }
  std::ostringstream contents;
  contents << in.rdbuf();
  if (in.bad()) {
    throw std::runtime_error{"Failed to read " + file.string()};
  }
  return contents.str();
}

json ParseOrThrow(std::string_view text, const std::string& what) {
  std::expected<json, const char*> parsed = json::parse(text);
  if (!parsed) {
    throw std::runtime_error{what + ": " + parsed.error()};
  }
  return std::move(*parsed);
}

/** The document's tank drive direction, defaulting to forward. */
DriveDirection ReadDriveDirection(const json& rootJson) {
  const json* raw = rootJson.lookup("tank_drive_direction");
  if (raw == nullptr || raw->is_null()) {
    return DriveDirection::kForward;
  }
  if (raw->is_string()) {
    const std::string_view name = raw->get_string();
    if (name == "forward") {
      return DriveDirection::kForward;
    }
    if (name == "backward") {
      return DriveDirection::kBackward;
    }
  }
  throw std::runtime_error{
      "tank_drive_direction: expected \"forward\" or \"backward\""};
}

Path BuildPathFromJson(const json& rootJson,
                       std::optional<DefaultGlobalConstraints> globals) {
  ParsedPathComponents components =
      ParsePathComponents(rootJson, std::move(globals));
  Path path = components.ToPath();
  if (std::optional<HandoffMode> mode =
          ReadHandoffMode(rootJson.lookup("handoff_mode"), "handoff_mode")) {
    path.SetHandoffMode(*mode);
  }
  path.SetTankDriveDirection(ReadDriveDirection(rootJson));
  return path;
}

}  // namespace

// ---------------------------------------------------------------------------
// Public interface
// ---------------------------------------------------------------------------

const DefaultGlobalConstraints& FallbackGlobalConstraints() {
  static const DefaultGlobalConstraints fallback{4.5, 7.0, 720.0, 1500.0,
                                                 0.03, 2.0, 0.2};
  return fallback;
}

const std::filesystem::path& ProjectRoot() {
  static const std::filesystem::path root =
      std::filesystem::path{wpi::filesystem::GetDeployDirectory()} / "autos";
  return root;
}

Path ParsedPathComponents::ToPath() const {
  return Path{elements, constraints, defaultGlobalConstraints};
}

DefaultGlobalConstraints ParseDefaultGlobalConstraints(const json& rootJson) {
  const json* constraintsJson = GetNestedObject(&rootJson,
                                                "kinematic_constraints");
  if (constraintsJson == nullptr) {
    constraintsJson =
        FindBestObjectContainingKeys(&rootJson, kGlobalConstraintKeyAliases);
  }

  const DefaultGlobalConstraints& fallback = FallbackGlobalConstraints();

  // Each value is looked up under its `default_` spelling first and its bare
  // spelling second, and falls back independently of the others: a config that
  // supplies one key gets library defaults for the rest rather than failing.
  auto read = [&](std::string_view primaryKey, std::string_view alias,
                  double fallbackValue) {
    std::array<std::string_view, 1> aliases{alias};
    return ReadDoubleConstraintValue(constraintsJson, &rootJson, primaryKey,
                                     fallbackValue, aliases);
  };

  return DefaultGlobalConstraints{
      read("default_max_velocity_meters_per_sec", "max_velocity_meters_per_sec",
           fallback.maxVelocityMetersPerSec),
      read("default_max_acceleration_meters_per_sec2",
           "max_acceleration_meters_per_sec2",
           fallback.maxAccelerationMetersPerSec2),
      read("default_max_velocity_deg_per_sec", "max_velocity_deg_per_sec",
           fallback.maxVelocityDegPerSec),
      read("default_max_acceleration_deg_per_sec2",
           "max_acceleration_deg_per_sec2", fallback.maxAccelerationDegPerSec2),
      read("default_end_translation_tolerance_meters",
           "end_translation_tolerance_meters",
           fallback.endTranslationToleranceMeters),
      read("default_end_rotation_tolerance_deg", "end_rotation_tolerance_deg",
           fallback.endRotationToleranceDeg),
      read("default_intermediate_handoff_radius_meters",
           "intermediate_handoff_radius_meters",
           fallback.intermediateHandoffRadiusMeters)};
}

DefaultGlobalConstraints LoadGlobalConstraints(
    const std::filesystem::path& autosDir) {
  return LoadProjectDefaults(autosDir).constraints;
}

ProjectDefaults LoadProjectDefaults(const std::filesystem::path& autosDir) {
  const std::filesystem::path config = autosDir / "config.json";
  const std::string contents = ReadWholeFile(config);
  const json document = ParseOrThrow(
      contents, "Failed to load global constraints from " + config.string());
  return ProjectDefaults{
      ParseDefaultGlobalConstraints(document),
      ParseDefaultHandoffMode(document)};
}

HandoffMode ParseDefaultHandoffMode(const json& rootJson) {
  // The same forgiving lookup every other global uses: the preferred container
  // first, then the document root, then anywhere. A document that does not say
  // keeps the radius behaviour every path had before handoff modes existed.
  const json* value = LookupValueByKeys(
      GetNestedObject(&rootJson, "kinematic_constraints"), &rootJson,
      "default_handoff_mode");
  return ReadHandoffMode(value, "default_handoff_mode")
      .value_or(HandoffMode::kRadius);
}

ParsedPathComponents ParsePathComponents(
    const json& pathJson,
    std::optional<DefaultGlobalConstraints> defaultGlobalConstraints) {
  std::vector<PathElement> elements = ParsePathElements(pathJson);
  PathConstraints constraints = ParsePathConstraints(pathJson);

  // A document that carries its own globals wins over whatever was passed in.
  // That is the Java ordering and it is what lets a single path file be
  // self-contained.
  std::optional<DefaultGlobalConstraints> globals =
      std::move(defaultGlobalConstraints);
  if (const json* globalsJson = GetNestedObject(&pathJson,
                                                "default_global_constraints")) {
    globals = ParseDefaultGlobalConstraints(*globalsJson);
  } else if (!globals) {
    globals = LoadGlobalConstraints(ProjectRoot());
  }

  return ParsedPathComponents{std::move(elements), std::move(constraints),
                              *globals};
}

Path LoadPath(const wpi::util::json& pathJson,
              const DefaultGlobalConstraints& defaultGlobalConstraints) {
  return BuildPathFromJson(pathJson, defaultGlobalConstraints);
}

Path LoadPath(const std::filesystem::path& autosDir,
              std::string_view pathFileName) {
  const std::filesystem::path pathFile =
      autosDir / "paths" / std::filesystem::path{pathFileName};
  const std::string contents = ReadWholeFile(pathFile);
  const json document = ParseOrThrow(
      contents, "Failed to load path from " + pathFile.string());
  return BuildPathFromJson(document, LoadGlobalConstraints(autosDir));
}

Path LoadPath(std::string_view pathFileName) {
  return LoadPath(ProjectRoot(), pathFileName);
}

Path LoadPathFromJsonString(
    std::string_view pathJson,
    const DefaultGlobalConstraints& defaultGlobalConstraints) {
  const json document =
      ParseOrThrow(pathJson, "Failed to parse path JSON string");
  return BuildPathFromJson(document, defaultGlobalConstraints);
}

}  // namespace bline::path::JsonPathCodec
