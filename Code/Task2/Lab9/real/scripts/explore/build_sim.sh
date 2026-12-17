#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
assets=$(cd "$(dirname "$0")" && pwd)
repo=$(realpath "$1")
revision=$2
work=$(realpath -m ros2_ws/build/lab7_sim_explore)
mkdir -p "$work/src"
exec 9>"$work/build.lock"
flock 9

# Build a private copy of the course's pinned dependency in the colcon volume.
stamp="$revision $(sha256sum "$assets/known-viewpoints.patch")"
if [[ ! -f "$work/source.stamp" || $(cat "$work/source.stamp") != "$stamp" ]]; then
    git -C "$repo" archive "$revision" explore explore_lite_msgs | tar -x -C "$work/src"
    patch --batch -d "$work/src" -p1 < "$assets/known-viewpoints.patch"
    printf '%s\n' "$stamp" > "$work/source.stamp"
fi
install -C -m 644 "$assets/sim_viewpoint.hpp" "$work/src/explore/src/"
cd "$work"
colcon --log-base log build --base-paths src --packages-up-to explore_lite --symlink-install
