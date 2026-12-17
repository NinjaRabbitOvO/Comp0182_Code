#!/usr/bin/env bash
# Run from WSL Ubuntu-26.04 with the local Lab7 Humble image.
set -eo pipefail
lab=$(cd "$(dirname "$0")/.." && pwd)
case ${1:-r7-r2} in
    r7-r2) poses=field_swap_robots.yaml; rooms=(R7 R2);;
    r3-r6) poses=field_swap_r3_r6.yaml; rooms=(R3 R6);;
    *) echo "Usage: $0 [r7-r2|r3-r6]" >&2; exit 2;;
esac
mkdir -p "$lab/results"
out=$(mktemp -d "$lab/results/field-swap-${1:-r7-r2}-$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX")
echo "Output: $out"
podman run --rm --pull=never --network=none --shm-size=512m \
    --userns=keep-id:uid=1000,gid=1000 -v "$lab:/lab8:ro" -v "$out:/out:rw" -w /lab8 \
    -e ROS_DOMAIN_ID=116 -e ROS_LOCALHOST_ONLY=1 -e GAZEBO_MODEL_DATABASE_URI= \
    -e PYTHONDONTWRITEBYTECODE=1 localhost/comp0182-lab7:humble bash -ec '
    source /opt/ros/humble/setup.bash
    launch=./launch/navigation.launch.py
    robots=robots_file:=/lab8/config/$1
    field=/lab8/maps/field-320x300
    ros2 launch "$launch" component:=sim "$robots" "world_file:=$field/field.world" \
        gui:=false camera:=false > /out/sim.log 2>&1 &
    sim=$!
    ros2 launch "$launch" component:=localise "$robots" "map_file:=$field/field.yaml" \
        > /out/localise.log 2>&1 &
    loc=$!
    trap '\''kill -INT "$sim" "$loc" 2>/dev/null || true'\'' EXIT
    python3 -m scripts.field_snapshot /out/snapshot.json --rooms "$2" "$3"
    python3 -m scripts.field_swap_plan /out/snapshot.json
' field-preflight "$poses" "${rooms[@]}"
