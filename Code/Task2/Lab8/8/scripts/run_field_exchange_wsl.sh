#!/usr/bin/env bash
# In WSL, run from the Lab 8 checkout. A separate container isolates each trial.
set -eo pipefail

if [[ ${1:-} != --inside ]]; then
    lab=$(cd "$(dirname "$0")/.." && pwd)
    stamp=$(date -u +%Y%m%dT%H%M%SZ)
    scenario=${1:-r3-r6}
    case "$scenario" in r3-r6|m3-normal|m2-delayed) ;; *) echo "Unknown scenario: $scenario" >&2; exit 2;; esac
    out=$(mktemp -d "$lab/results/field-course-$scenario-$stamp-XXXXXX")
    name=lab8-field-${out##*-}
    echo "$out"
    echo "$name" > "$out/container.txt"
    podman run --detach --pull=never --name "$name" --network=none --shm-size=512m \
        --userns=keep-id:uid=1000,gid=1000 --device=/dev/dxg \
        -v /usr/lib/wsl:/usr/lib/wsl:ro -v /mnt/wslg/.X11-unix:/tmp/.X11-unix:ro \
        -v "$lab:/lab8:ro" -v "$out:/out:rw" -w /lab8 \
        -e DISPLAY=:0 -e QT_X11_NO_MITSHM=1 -e GALLIUM_DRIVER=d3d12 \
        -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e GAZEBO_MODEL_DATABASE_URI= \
        -e PYTHONDONTWRITEBYTECODE=1 -e LAB8_FIELD_SERIAL=1 \
        localhost/comp0182-lab7:humble bash -ec 'cp scripts/run_field_exchange_wsl.sh /tmp/field-run.sh; exec bash /tmp/field-run.sh --inside "$1"' field "$scenario"
    exit
fi

exec >> /out/run.log 2>&1
trap 'echo "Run failed at line $LINENO (exit $?)" >&2' ERR
source /opt/ros/humble/setup.bash
source /lab8/.env
mkdir -p /tmp/course/ros2_ws
cd /tmp/course
for entry in Makefile .env launch config scripts exercises packages maps worlds models rviz tests; do
    [[ ! -e /lab8/$entry ]] || ln -s "/lab8/$entry" "$entry"
done
cd ros2_ws
colcon build --base-paths /lab8/packages --cmake-args -DCMAKE_BUILD_TYPE=Release > /out/build.log 2>&1
sed -i 's/\r$//' install/planner/lib/planner/planner_service.py
source install/setup.bash
cd ..
cp /lab8/config/field_serial.yaml /out/
cmake -S /lab8/scripts/field_observations -B /tmp/audit > /out/audit-build.log 2>&1
cmake --build /tmp/audit >> /out/audit-build.log 2>&1
robots=config/field_swap_r3_r6.yaml
rooms=(R3 R6)
plan_args=(--tracking-margin 0.06)
if [[ $2 != r3-r6 ]]; then
    robots=config/field_swap_r8_r1.yaml
    rooms=(R8 R1)
    plan_args+=(--passage)
fi
args=(ROBOTS="$robots" MAP=maps/field-320x300/field.yaml WORLD=maps/field-320x300/field.world)
wait_for() {
    local process=$1 logfile=$2 pattern=$3
    for ((i=0; i<150; i++)); do
        if [[ -f $logfile ]] && sed -E 's/\x1B\[[0-9;]*m//g' "$logfile" | grep -F "$pattern" > /dev/null; then
            return 0
        fi
        if ! kill -0 "$process" 2>/dev/null; then break; fi
        sleep 1
    done
    tail -20 "$logfile" >&2
    echo "Missing readiness signal: $pattern" >&2
    return 1
}

make sim "${args[@]}" GUI=false CAMERA=false > /out/sim.log 2>&1 &
sim=$!
for robot in a b; do wait_for "$sim" /out/sim.log "Successfully spawned entity [tb_lab8_$robot]"; done
make localise "${args[@]}" > /out/localise.log 2>&1 &
loc=$!
for manager in lifecycle_manager_map tb_lab8_a.lifecycle_manager_localisation tb_lab8_b.lifecycle_manager_localisation; do
    wait_for "$loc" /out/localise.log "$manager]: Managed nodes are active"
done
make nav "${args[@]}" > /out/nav.log 2>&1 &
nav=$!
for robot in a b; do wait_for "$nav" /out/nav.log "tb_lab8_$robot.lifecycle_manager_navigation]: Managed nodes are active"; done
make rviz "${args[@]}" CAMERA=false > /out/rviz.log 2>&1 &
rviz=$!
wait_for "$rviz" /out/rviz.log "OpenGl version"
cd /lab8
/tmp/audit/field_tf_audit > /out/tf-recorder.log 2>&1 &
audit=$!
mkfifo /tmp/field-poses
stdbuf -oL gz topic -e /gazebo/lab7_field_320x300/pose/info > /tmp/field-poses 2>/out/gz-recorder.log &
truth=$!
python3 -m scripts.record_field_truth /out/gazebo-truth.csv < /tmp/field-poses &
writer=$!
python3 -m scripts.field_snapshot /out/start.json --amcl-only --navigation-idle --rooms "${rooms[@]}"
python3 -m scripts.field_swap_plan /out/start.json "${plan_args[@]}"
if [[ $2 != r3-r6 ]]; then python3 scripts/field_observations/replay.py /out; fi
cmd=(python3 -u scripts/execute_schedule.py --field-snapshot /out/start.json --field-plan /out/plan.json "${plan_args[@]}")
if [[ $2 == m2-delayed ]]; then
    step=$(python3 -c 'import json; print(json.load(open("/out/plan.json"))["gate"]["delay_release"])')
    cmd+=(--delay B "$step" 5)
fi
"${cmd[@]}" --preview > /out/preview.log
date -u --iso-8601=seconds > /out/execution-began.utc
rc=0
"${cmd[@]}" --trace /out/hold.csv --trajectory /out/amcl-trajectory.csv > /out/execution.log 2>&1 || rc=$?
echo "$rc" > /out/executor-exit.txt
date -u --iso-8601=seconds > /out/execution-ended.utc
sleep 2
python3 -m scripts.field_snapshot /out/end.json --amcl-only --navigation-idle
sleep 1
kill -TERM "$truth" || true
wait "$writer"
kill -INT "$audit" || true
wait "$audit" || true
python3 scripts/field_observations/compare.py /out > /out/analysis.log
if [[ $2 != r3-r6 ]]; then python3 scripts/field_observations/replay.py /out; fi
echo "Run recorded, executor exit $rc. RViz remains open."
wait "$sim"
