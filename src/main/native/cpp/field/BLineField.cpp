// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/field/BLineField.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <map>
#include <mutex>
#include <stdexcept>

#include <wpi/smartdashboard/FieldObject2d.hpp>
#include <wpi/util/mutex.hpp>

namespace bline::field::BLineField {

using Path = bline::path::Path;

namespace {

using wpi::math::Pose2d;
using wpi::math::Rotation2d;
using wpi::math::Translation2d;

/** Two points closer than this count as the same point for direction purposes. */
constexpr double kPointEpsilon = 1e-6;
constexpr std::string_view kAutoPathObjectPrefix = "BLinePath";
constexpr std::string_view kTrajectorySuffix = "Trajectory";

/**
 * The generated-name registry.
 *
 * Keyed on addresses because C++ has no weak-key map; see the header for what
 * that costs and CPP_PORT_PLAN.md D5 for why it is the chosen trade. The counter
 * is per field so each field's names start at zero.
 */
struct AutoNameRegistry {
  wpi::util::mutex mutex;
  std::map<const wpi::Field2d*, std::map<const Path*, std::string>> names;
  std::map<const wpi::Field2d*, int> nextIndex;
};

AutoNameRegistry& Registry() {
  static AutoNameRegistry registry;
  return registry;
}

std::string_view Trim(std::string_view text) {
  constexpr std::string_view kSpace = " \t\n\r\f\v";
  std::size_t begin = text.find_first_not_of(kSpace);
  if (begin == std::string_view::npos) {
    return {};
  }
  return text.substr(begin, text.find_last_not_of(kSpace) - begin + 1);
}

bool EndsWithTrajectoryIgnoringCase(std::string_view text) {
  if (text.size() < kTrajectorySuffix.size()) {
    return false;
  }
  std::string_view tail = text.substr(text.size() - kTrajectorySuffix.size());
  return std::equal(tail.begin(), tail.end(), kTrajectorySuffix.begin(),
                    [](unsigned char a, unsigned char b) {
                      return std::tolower(a) == std::tolower(b);
                    });
}

std::string ToTrajectoryObjectName(std::string_view objectName) {
  std::string_view trimmed = Trim(objectName);
  if (trimmed.empty()) {
    throw std::invalid_argument{"objectName cannot be blank"};
  }
  if (EndsWithTrajectoryIgnoringCase(trimmed)) {
    return std::string{trimmed};
  }
  return std::string{trimmed} + std::string{kTrajectorySuffix};
}

std::string GetOrCreateAutoObjectName(const wpi::Field2d* field,
                                      const Path* path) {
  AutoNameRegistry& registry = Registry();
  std::scoped_lock lock{registry.mutex};

  std::map<const Path*, std::string>& fieldNames = registry.names[field];
  auto it = fieldNames.find(path);
  if (it != fieldNames.end()) {
    return it->second;
  }

  int index = registry.nextIndex[field];
  std::string objectName = std::string{kAutoPathObjectPrefix} +
                           std::to_string(index) +
                           std::string{kTrajectorySuffix};
  registry.nextIndex[field] = index + 1;
  fieldNames.emplace(path, objectName);
  return objectName;
}

/** The next point more than kPointEpsilon away, or null if there is none. */
const Translation2d* FindNextDistinctPoint(
    const std::vector<Translation2d>& points, std::size_t currentIndex) {
  const Translation2d& current = points[currentIndex];
  for (std::size_t i = currentIndex + 1; i < points.size(); ++i) {
    if (current.Distance(points[i]).value() > kPointEpsilon) {
      return &points[i];
    }
  }
  return nullptr;
}

}  // namespace

std::vector<Pose2d> ToPoses(const std::vector<Translation2d>& points) {
  std::vector<Pose2d> poses;
  if (points.empty()) {
    return poses;
  }
  poses.reserve(points.size());

  Rotation2d previousRotation;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Translation2d& current = points[i];
    const Translation2d* next = FindNextDistinctPoint(points, i);

    // Never constructed from a zero vector: FindNextDistinctPoint only returns a
    // point further than the epsilon away, and returns null otherwise.
    Rotation2d rotation =
        next == nullptr
            ? previousRotation
            : Rotation2d{next->X().value() - current.X().value(),
                         next->Y().value() - current.Y().value()};

    poses.emplace_back(current, rotation);
    previousRotation = rotation;
  }

  return poses;
}

std::string DrawPath(wpi::Field2d* field, const Path& path) {
  if (field == nullptr) {
    throw std::invalid_argument{"field cannot be null"};
  }
  return DrawPath(field, GetOrCreateAutoObjectName(field, &path), path);
}

std::string DrawPath(wpi::Field2d* field, std::string_view objectName,
                     const Path& path) {
  if (field == nullptr) {
    throw std::invalid_argument{"field cannot be null"};
  }

  std::string trajectoryObjectName = ToTrajectoryObjectName(objectName);
  std::vector<Pose2d> poses = ToPoses(path.GetTranslations());
  field->GetObject(trajectoryObjectName)->SetPoses(poses);
  return trajectoryObjectName;
}

void ClearAutoNames() {
  AutoNameRegistry& registry = Registry();
  std::scoped_lock lock{registry.mutex};
  registry.names.clear();
  registry.nextIndex.clear();
}

}  // namespace bline::field::BLineField
