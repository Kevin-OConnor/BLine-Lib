// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#include "bline/path/PreparedPath.hpp"

#include <cmath>
#include <format>
#include <stdexcept>
#include <utility>

#include "bline/path/ProjectDefaults.hpp"

namespace bline::path {

namespace {

void Positive(double value, std::string_view label) {
  if (!std::isfinite(value) || value <= 0) {
    throw std::invalid_argument{
        std::format("{} must be finite and positive", label)};
  }
}

void Nonnegative(double value, std::string_view label) {
  if (!std::isfinite(value) || value < 0) {
    throw std::invalid_argument{
        std::format("{} must be finite and nonnegative", label)};
  }
}

}  // namespace

PreparedPath PreparedPath::Create(const Path& source,
                                  std::optional<bool> flipped,
                                  std::optional<bool> mirrored) {
  return Create(source, flipped, mirrored, true);
}

std::optional<std::string> PreparedPath::ValidationError(const Path& source) {
  try {
    Create(source, std::nullopt, std::nullopt, false);
    return std::nullopt;
  } catch (const std::invalid_argument& error) {
    return std::string{error.what()};
  }
}

PreparedPath PreparedPath::Create(const Path& source,
                                  std::optional<bool> flipped,
                                  std::optional<bool> mirrored,
                                  bool reportWarnings) {
  if (std::optional<std::string> error = source.ElementValidationError()) {
    throw std::invalid_argument{*error};
  }

  // Copied before anything is applied, so preparing never mutates the caller's
  // path. That is what lets one Path be built at startup and followed every
  // match, flipped or not, without accumulating transforms.
  Path path = source.Copy();
  if (flipped) {
    path.SetFlipped(*flipped);
  }
  if (mirrored) {
    path.SetMirrored(*mirrored);
  }

  const ProjectDefaults settings = Path::CurrentProjectDefaults();
  const DefaultGlobalConstraints& defaults = settings.constraints;
  Positive(defaults.maxVelocityMetersPerSec,
           "Default maximum translation velocity");
  Positive(defaults.maxAccelerationMetersPerSec2,
           "Default translation acceleration");
  Positive(defaults.maxVelocityDegPerSec, "Default maximum angular velocity");
  Positive(defaults.maxAccelerationDegPerSec2, "Default angular acceleration");
  Nonnegative(defaults.intermediateHandoffRadiusMeters,
              "Default handoff distance");

  // Held by value: GetPathConstraints returns a copy, so binding references
  // into it would dangle. GCC catches this; MSVC does not.
  const PathConstraints ownConstraints = path.GetPathConstraints();
  const double translationTolerance =
      ownConstraints.GetEndTranslationToleranceMeters().value_or(
          defaults.endTranslationToleranceMeters);
  const double rotationTolerance =
      ownConstraints.GetEndRotationToleranceDeg().value_or(
          defaults.endRotationToleranceDeg);
  Positive(translationTolerance, "End translation tolerance");
  Positive(rotationTolerance, "End rotation tolerance");

  const HandoffMode mode =
      path.GetHandoffMode().value_or(settings.handoffMode);

  // Resolve every optional on the translation targets now, so the follower
  // never has to consult a default again. An element that reaches the follower
  // with an empty handoff radius or mode is a bug, and the follower treats it
  // as one rather than silently substituting.
  std::vector<ConstrainedPathElement> resolvedElements =
      path.GetPathElementsWithConstraintsNoWaypoints(defaults, reportWarnings);
  for (ConstrainedPathElement& entry : resolvedElements) {
    if (auto* target = std::get_if<TranslationTarget>(&entry.first)) {
      TranslationTarget filled{
          target->translation,
          target->intermediateHandoffRadiusMeters.value_or(
              defaults.intermediateHandoffRadiusMeters),
          target->handoffMode.value_or(mode)};
      entry.first = filled;
    }
  }

  if (resolvedElements.empty()) {
    throw std::invalid_argument{"Path has no destination"};
  }

  int translationOrdinal = 0;
  int rotationOrdinal = 0;
  for (const ConstrainedPathElement& entry : resolvedElements) {
    if (!entry.second) {
      continue;
    }
    if (const auto* constraint =
            std::get_if<TranslationTargetConstraint>(&*entry.second)) {
      const std::string context =
          std::format("Translation {}: ", ++translationOrdinal);
      Positive(constraint->maxVelocityMetersPerSec, context + "maximum velocity");
      Positive(constraint->maxAccelerationMetersPerSec2,
               context + "acceleration");
      Nonnegative(constraint->minVelocityMetersPerSec,
                  context + "minimum velocity");
    } else if (const auto* constraint =
                   std::get_if<RotationTargetConstraint>(&*entry.second)) {
      const std::string context =
          std::format("Rotation {}: ", ++rotationOrdinal);
      Positive(constraint->maxVelocityDegPerSec, context + "maximum velocity");
      Positive(constraint->maxAccelerationDegPerSec2, context + "acceleration");
      Nonnegative(constraint->minVelocityDegPerSec,
                  context + "minimum velocity");
    }
  }

  // The expansion always ends on a translation target, because element
  // validation already rejected anything else as the last element.
  const std::optional<PathElementConstraint>& lastConstraint =
      resolvedElements.back().second;
  if (!lastConstraint ||
      !std::holds_alternative<TranslationTargetConstraint>(*lastConstraint)) {
    throw std::invalid_argument{
        "The last element must be a waypoint or translation target"};
  }
  const bool rolling =
      std::get<TranslationTargetConstraint>(*lastConstraint)
          .minVelocityMetersPerSec > 0;

  // The authored final heading, which tank uses to settle once it arrives.
  std::optional<double> finalHeading;
  const PathElement& lastAuthored = path.GetPathElements().back();
  if (const auto* waypoint = std::get_if<Waypoint>(&lastAuthored)) {
    finalHeading = waypoint->rotationTarget.rotation.Radians().value();
  }

  PreparedPath prepared;
  prepared.m_elements.reserve(resolvedElements.size());
  for (ConstrainedPathElement& entry : resolvedElements) {
    MotionConstraint constraint{};
    if (entry.second) {
      if (const auto* limits =
              std::get_if<TranslationTargetConstraint>(&*entry.second)) {
        constraint = TranslationLimits{limits->maxVelocityMetersPerSec,
                                       limits->maxAccelerationMetersPerSec2,
                                       limits->minVelocityMetersPerSec};
      } else if (const auto* limits =
                     std::get_if<RotationTargetConstraint>(&*entry.second)) {
        constraint = RotationLimits{limits->maxVelocityDegPerSec,
                                    limits->maxAccelerationDegPerSec2,
                                    limits->minVelocityDegPerSec};
      } else {
        throw std::invalid_argument{"Prepared waypoints must be expanded"};
      }
    }
    // Events keep std::monostate, which is Java's null constraint.
    prepared.m_elements.emplace_back(std::move(entry.first),
                                     std::move(constraint));
  }

  if (path.HasAuthoredStart()) {
    const PathElement& first = path.GetPathElements().front();
    if (const auto* waypoint = std::get_if<Waypoint>(&first)) {
      prepared.m_authoredStart = AuthoredStart{
          waypoint->translationTarget.translation,
          waypoint->rotationTarget.rotation};
    } else {
      prepared.m_authoredStart = AuthoredStart{
          std::get<TranslationTarget>(first).translation, std::nullopt};
    }
  }

  prepared.m_direction = path.GetTankDriveDirection();
  prepared.m_defaults = Defaults{defaults.maxVelocityMetersPerSec,
                                 defaults.maxAccelerationMetersPerSec2,
                                 defaults.maxVelocityDegPerSec,
                                 defaults.maxAccelerationDegPerSec2};
  prepared.m_handoffMode = mode;
  prepared.m_translationTolerance = translationTolerance;
  prepared.m_rotationToleranceDegrees = rotationTolerance;
  prepared.m_rollingEnd = rolling;
  prepared.m_tankFinalHeading = finalHeading;
  return prepared;
}

}  // namespace bline::path
