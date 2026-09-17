#!/usr/bin/env bash
# Rewrites every maven-metadata.xml in a Maven tree from the version directories
# present under each artifact, so that a tree assembled by merging per-release
# pushes lists all of its releases rather than only the newest one.
#
# Used by the publish-maven job in .github/workflows/ci.yml (CPP_PORT_PLAN.md phase 7).
set -euo pipefail

root="${1:?usage: regenerate-maven-metadata.sh <maven-tree-root>}"
stamp="$(date -u +%Y%m%d%H%M%S)"

# An artifact directory is one that has at least one version directory holding a pom.
find "$root" -type f -name '*.pom' -print0 \
  | xargs -0 -r -n1 dirname \
  | xargs -r -n1 dirname \
  | sort -u \
  | while read -r artifact_dir; do
      artifact_id="$(basename "$artifact_dir")"
      group_id="$(dirname "$artifact_dir")"
      group_id="${group_id#"$root"}"
      group_id="${group_id#/}"
      group_id="${group_id//\//.}"

      # Sorted so the file is byte-stable across runs; -V keeps 0.9.10 after 0.9.9.
      versions="$(find "$artifact_dir" -mindepth 2 -maxdepth 2 -name '*.pom' -print0 \
        | xargs -0 -r -n1 dirname | xargs -r -n1 basename | sort -u -V)"
      [ -n "$versions" ] || continue
      latest="$(printf '%s\n' "$versions" | tail -n1)"

      metadata="$artifact_dir/maven-metadata.xml"
      {
        echo '<?xml version="1.0" encoding="UTF-8"?>'
        echo '<metadata>'
        echo "  <groupId>${group_id}</groupId>"
        echo "  <artifactId>${artifact_id}</artifactId>"
        echo '  <versioning>'
        echo "    <latest>${latest}</latest>"
        echo "    <release>${latest}</release>"
        echo '    <versions>'
        printf '%s\n' "$versions" | while read -r version; do
          echo "      <version>${version}</version>"
        done
        echo '    </versions>'
        echo "    <lastUpdated>${stamp}</lastUpdated>"
        echo '  </versioning>'
        echo '</metadata>'
      } > "$metadata"

      # Gradle and Maven both check these next to the file they fetched.
      md5sum "$metadata" | cut -d' ' -f1 | tr -d '\n' > "$metadata.md5"
      sha1sum "$metadata" | cut -d' ' -f1 | tr -d '\n' > "$metadata.sha1"
      sha256sum "$metadata" | cut -d' ' -f1 | tr -d '\n' > "$metadata.sha256"
      sha512sum "$metadata" | cut -d' ' -f1 | tr -d '\n' > "$metadata.sha512"

      echo "maven-metadata.xml for ${group_id}:${artifact_id} lists: $(printf '%s ' $versions)"
    done
