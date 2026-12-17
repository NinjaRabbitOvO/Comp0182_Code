#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
cd /view/retry-1324/resume/stack
case "$1" in check|execute) ;; *) exit 2;; esac
out="/view/swap-$1-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir "$out"
echo "$out"
topics=(/tf /tf_static /map /rosout)
for n in tb_111 tb_116; do
    for topic in scan odom amcl_pose cmd_vel cmd_vel_nav cmd_vel_smoothed collision_checked follow_path/_action/status; do
        topics+=("/$n/$topic")
    done
done
ros2 bag record -o "$out/bag" "${topics[@]}" > "$out/recorder.log" 2>&1 &
recorder=$!
echo "$recorder" > "$out/bag.pid"
trap 'kill -INT "$recorder" 2>/dev/null || true; wait "$recorder" || true' EXIT
for i in {1..80}; do
    if grep -q 'Recording...' "$out/recorder.log" && grep -q "Subscribed to topic '/tb_111/scan'" "$out/recorder.log" && grep -q "Subscribed to topic '/tb_116/scan'" "$out/recorder.log"; then break; fi
    sleep .15
done
grep -q "Subscribed to topic '/tb_116/scan'" "$out/recorder.log"
grep -q "Subscribed to topic '/tb_111/scan'" "$out/recorder.log"
args=()
if [[ "$1" == check ]]; then args+=(--check); fi
python3 -u run_once.py "$out" "${args[@]}" 2>&1 | tee "$out/executor.log"
sleep .5
