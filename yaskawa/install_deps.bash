#!/usr/bin/env bash
set -eo pipefail
mfja_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mfja_deps="$mfja_root/.yaskawa/deps"
mkdir -p "$mfja_deps/debs" "$mfja_deps/root"

# Use the machine's APT metadata and extract packages into this workspace.
apt-get -s --no-install-recommends install \
  ros-jazzy-gz-ros2-control ros-jazzy-joint-trajectory-controller \
  ros-jazzy-forward-command-controller ros-jazzy-ament-cmake-gtest \
  ros-jazzy-joint-state-broadcaster ros-jazzy-ros2controlcli \
  ros-jazzy-moveit-ros-move-group ros-jazzy-moveit-planners-ompl \
  ros-jazzy-moveit-kinematics ros-jazzy-moveit-simple-controller-manager \
  ros-jazzy-moveit-configs-utils > "$mfja_deps/apt-plan.log"
awk '/^Inst / {print $2}' "$mfja_deps/apt-plan.log" > "$mfja_deps/packages.txt"
(
  cd "$mfja_deps/debs"
  xargs -r apt-get -o Acquire::Retries=2 download < "$mfja_deps/packages.txt"
  shopt -s nullglob
  for mfja_deb in ./*.deb; do
    dpkg-deb -x "$mfja_deb" "$mfja_deps/root"
  done
)

# Some ROS packages export absolute include and library paths. Point those
# paths at the extracted files when the dependency is in this workspace.
python3 - "$mfja_deps/root" <<'PY'
from pathlib import Path
import os
import re
import sys

root = Path(sys.argv[1]).resolve()
prefix = root / 'opt/ros/jazzy'

# APT can leave the runtime package on the host when it is already installed.
# Resolve the corresponding development symlink inside the local prefix.
for library in (root / 'usr/lib').glob('*-linux-gnu/*.so'):
    if library.is_symlink() and not library.exists():
        target = os.readlink(library)
        if Path(target).name != target:
            continue
        local = library.with_name(target)
        system = Path('/') / local.relative_to(root)
        if not local.is_symlink() and system.is_file():
            local.symlink_to(system)

absolute_export = re.compile(r'/opt/ros/jazzy/(?:include|lib)/[^"\s;\)]+')
for export in (prefix / 'share').glob('*/cmake/*Export.cmake'):
    original = export.read_text()

    def relocate(match):
        local = root / match.group().lstrip('/')
        return str(local) if local.exists() else match.group()

    relocated = absolute_export.sub(relocate, original)
    if relocated != original:
        export.write_text(relocated)
PY
