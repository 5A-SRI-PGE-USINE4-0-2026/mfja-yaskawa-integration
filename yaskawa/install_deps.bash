#!/usr/bin/env bash
set -eo pipefail
mfja_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mfja_deps="$mfja_root/.yaskawa/deps"
mkdir -p "$mfja_deps/debs" "$mfja_deps/root"

# Use the machine's APT metadata and extract packages into this workspace.
apt-get -s --no-install-recommends install \
  ros-jazzy-gz-ros2-control ros-jazzy-joint-trajectory-controller \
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
