#!/usr/bin/env bash
set -eo pipefail
if [[ ${1:-} != --inside ]]; then
    lab=$(cd "$(dirname "$0")/.." && pwd)
    out=$(mktemp -d "$lab/results/field-course-m3-single-$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX")
    echo "$out"
    name=lab8-b1-${out##*-}
    echo "$name" > "$out/container.txt"
    # Raw ROS images are sufficient for the one-camera optical check on localhost.
    sed 's@\[image_transport/ffmpeg\]@[image_transport/raw]@' "$lab/config/static/sim_camera.yaml" > "$out/sim_camera.yaml"
    podman run -d --name "$name" --pull=never --network=none --shm-size=512m \
        --userns=keep-id:uid=1000,gid=1000 --device=/dev/dxg \
        -v /usr/lib/wsl:/usr/lib/wsl:ro -v /mnt/wslg/.X11-unix:/tmp/.X11-unix:ro \
        -v "$lab:/lab8:ro" -v "$out:/out:rw" -v "$lab/../../Lab7/7:/lab7:ro" \
        -v "$out/sim_camera.yaml:/lab8/config/static/sim_camera.yaml:ro" \
        -w /lab8 -e DISPLAY=:0 -e GALLIUM_DRIVER=d3d12 -e LD_LIBRARY_PATH=/usr/lib/wsl/lib \
        -e GAZEBO_MODEL_DATABASE_URI= -e GAZEBO_MODEL_PATH=/lab7/models -e LAB8_FIELD_SERIAL=1 \
        -e PYTHONDONTWRITEBYTECODE=1 localhost/comp0182-lab7:humble bash -ec 'cp scripts/run_m3_single_wsl.sh /tmp/single-run.sh; exec bash /tmp/single-run.sh --inside'
    exit
fi
exec >>/out/run.log 2>&1
source /opt/ros/humble/setup.bash
source /lab8/.env
mkdir -p /tmp/course/ros2_ws
cd /tmp/course/ros2_ws
colcon build --base-paths /lab8/packages > /out/build.log 2>&1
sed -i 's/\r$//' install/planner/lib/planner/planner_service.py
source install/setup.bash
cd ..
for f in Makefile launch config scripts maps .env; do ln -s "/lab8/$f" "$f"; done
head -2 /lab8/config/field_swap_r8_r1.yaml >/out/robot.yaml
sed '/<\/world>/i\    <include><uri>model://lab7_textured_aruco_7</uri><name>B1</name><pose>0.90 2.79 0.16 0 0 -1.5707963268</pose></include>' /lab8/maps/field-320x300/field.world > /out/field-b1.world
args=(ROBOTS=/out/robot.yaml MAP=maps/field-320x300/field.yaml WORLD=/out/field-b1.world)
ready() {
    local pid=$1 file=$2 string=$3
    for ((i=0; i<120; i++)); do
        if [[ -f $file ]] && grep -F "$string" "$file" >/dev/null; then return; fi
        kill -0 "$pid" || break
        sleep 1
    done
    tail "$file"; exit 1
}
make sim "${args[@]}" GUI=false CAMERA=true >/out/sim.log 2>&1 &
ready "$!" /out/sim.log 'Successfully spawned entity [tb_lab8_a]'
make localise "${args[@]}" >/out/localise.log 2>&1 &
loc=$!
ready "$loc" /out/localise.log 'Managed nodes are active'
# If the manager lost the configure reply, the server may remain inactive.
# Query the actual lifecycle state before attempting the missing transition.
for attempt in {1..12}; do
    state=$(timeout 5 ros2 service call /map_server/get_state lifecycle_msgs/srv/GetState '{}' 2>&1 || true)
    if [[ $state == *"label='active'"* ]]; then break; fi
    if [[ $state == *"label='inactive'"* && $attempt -ge 3 ]]; then
        timeout 5 ros2 service call /map_server/change_state lifecycle_msgs/srv/ChangeState '{transition: {id: 3}}' || true
    fi
    sleep 1
done
[[ $state == *"label='active'"* ]] || { echo 'Map server did not activate'; exit 1; }
make nav "${args[@]}" >/out/nav.log 2>&1 &
ready "$!" /out/nav.log 'Managed nodes are active'
cd /lab8
export PYTHONPATH="/lab8:/lab8/scripts:/lab7/exercises:${PYTHONPATH:-}"
python3 -u scripts/m3_single_check.py
