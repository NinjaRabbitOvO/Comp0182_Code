#!/usr/bin/env bash
# Called by make build inside ros2_ws. Preserve any other local plugin edits.
set -euo pipefail
vcs import src --skip-existing --input ../video.repos
repo=src/encoded_ros_video
expected=$(python3 -c 'import yaml; print(yaml.safe_load(open("../video.repos"))["repositories"]["encoded_ros_video"]["version"])')
if [[ $(git -C "$repo" rev-parse HEAD) != "$expected" ]]; then
    echo "Expected encoded_ros_video at $expected; check the existing checkout in $repo." >&2
    exit 1
fi
patch=$(realpath ../scripts/survey_video_corners.patch)
if ! git -C "$repo" apply --reverse --check "$patch" 2>/dev/null; then
    git -C "$repo" apply "$patch"
fi
