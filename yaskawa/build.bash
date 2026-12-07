#!/usr/bin/env bash
set -eo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/env.bash"
mfja_state="$mfja_yaskawa_root/.yaskawa"
mkdir -p "$mfja_state/sources" "$mfja_state/checkouts" "$mfja_state/log"
touch "$mfja_state/COLCON_IGNORE"

mfja_sources=()
while read -r mfja_name mfja_url mfja_revision mfja_subdir; do
  mfja_patch="$mfja_yaskawa_root/yaskawa/patches/$mfja_name.patch"
  mfja_source_id="$mfja_name-$mfja_revision"
  if [[ -f "$mfja_patch" ]]; then
    mfja_patch_hash="$(sha256sum "$mfja_patch" | cut -d ' ' -f 1)"
    mfja_source_id="$mfja_source_id-${mfja_patch_hash:0:12}"
  fi
  mfja_source="$mfja_state/sources/$mfja_source_id"
  if [[ ! -d "$mfja_source" ]]; then
    mfja_stage="$(mktemp -d "$mfja_state/sources/$mfja_name.XXXXXX")"
    if [[ "$mfja_name" == PGE ]]; then
      # Use the complete upstream snapshot. Only the build copy receives the simulation patch.
      mfja_vendor="$(cd -- "$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")/../vendor/PGE" && pwd)"
      cp -a "$mfja_vendor/." "$mfja_stage/"
    else
      mfja_repo="${MFJA_SOURCE_CACHE:-}/$mfja_name"
      if [[ -z "${MFJA_SOURCE_CACHE:-}" ]] ||
          ! git -C "$mfja_repo" cat-file -e "$mfja_revision^{commit}" 2>/dev/null; then
        mfja_repo="$mfja_state/checkouts/$mfja_name"
        git init -q "$mfja_repo"
        if ! git -C "$mfja_repo" cat-file -e "$mfja_revision^{commit}" 2>/dev/null; then
          GIT_TERMINAL_PROMPT=0 git -C "$mfja_repo" fetch --depth=1 "$mfja_url" "$mfja_revision"
        fi
      fi
      if [[ "$mfja_subdir" == . ]]; then
        git -C "$mfja_repo" archive "$mfja_revision" | tar -x -C "$mfja_stage"
      else
        git -C "$mfja_repo" archive "$mfja_revision" "$mfja_subdir" | tar -x -C "$mfja_stage"
      fi
    fi
    if [[ -f "$mfja_patch" ]]; then
      git -C "$mfja_stage" apply "$mfja_patch"
    fi
    mv -T "$mfja_stage" "$mfja_source"
  fi
  mfja_sources+=("$mfja_source/$mfja_subdir")
done < "$mfja_yaskawa_root/yaskawa/sources.tsv"

# CMake caches the source path, so keep a build directory per source set.
mfja_build_id="$(printf '%s\n' "${mfja_sources[@]}" | sha256sum | cut -c1-12)"
PYTHON_EXECUTABLE=/usr/bin/python3 colcon --log-base "$mfja_state/log/colcon" build \
  --base-paths "${mfja_sources[@]}" \
  --build-base "$mfja_state/build/$mfja_build_id" --install-base "$mfja_state/install" \
  --event-handlers console_cohesion+ "$@"
