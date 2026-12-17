#!/usr/bin/env bash
# Entrypoint inside a dedicated Podman --network=none container.
set -eo pipefail
source /opt/ros/humble/setup.bash
[[ "$(ls /sys/class/net)" == lo && "$ROS_LOCALHOST_ONLY" == 1 && "$ROS_DOMAIN_ID" == 203 ]]
mkdir -p /tmp/test/stack /tmp/test/localisation
mkdir -p /out/policy
cp /lab9/scripts/offline_r1/{sim_executor.py,door_policy.py} /out/policy/
cp /lab9/scripts/offline_r1/align_entry.py /out/policy/
cp /lab9/scripts/offline_r1/approach_plan.py /out/policy/
cp /lab9/scripts/offline_r1/full_alignment.py /out/policy/
cp "$0" /out/policy/sim_setup.sh
cd /tmp/test/stack
arc=/lab9/results/readonly-rviz-20261211T123927Z
cp "$arc/retry-1324/stack/"{run_once.py,course-nav.yaml,course-tuning.yaml,doorway.json} .
cp "$arc/retry-1324/localisation/initialization.json" ../localisation/
python3 - <<'PY'
import csv,json,math,os,sys
from pathlib import Path
sys.path[:0]=["/lab8","/out/policy"]
from scripts.field_swap_plan import SerialReplay
from door_policy import adjust_releases
a=Path("/lab9/results/readonly-rviz-20261211T123927Z/retry-1324/stack")
case=os.environ.get("R1_CASE","full")
if case in ("full","entry-sweep","entry-align","full-align"):
    p=adjust_releases(json.loads((a/"plan.json").read_text()),SerialReplay)
    if case=="full-align":
        from approach_plan import widen_approach
        p=widen_approach(p,SerialReplay)
    spawn=p["starts"]
    yaw={"A":1.5505,"B":-1.6232}
    if case in ("entry-sweep","entry-align"):
        # Same remaining permissions and targets for every trial; only the
        # physical spawn of A changes. Keep the original start admission check.
        p["releases"]=[r for r in p["releases"] if r["index"]>=35]
        first=p["releases"][0]
        assert first["move"]=="A" and first["index"]==35
        p["starts"]={"A":first["start"],"B":first["parked"]}
        dx=int(os.environ["R1_OFFSET_MM"])
        angle=int(os.environ["R1_YAW_DEG"])
        spawn={"A":[first["start"][0]+dx/1000,first["start"][1]],"B":first["parked"]}
        yaw={"A":math.radians(90+angle),"B":-math.pi/2}
        Path("/out/initial.json").write_text(json.dumps(dict(offset_mm=dx,angle_deg=angle,
            spawn=spawn,yaw_rad=yaw,nominal=p["starts"]),indent=2))
elif case in ("entry-offset", "entry-before-stop"):
    stamp = "134425" if case=="entry-offset" else "133605"
    segment=a.parents[1]/("swap-execute-20261211T"+stamp+"Z")
    p=json.loads((segment/"plan.json").read_text())
    p["exit_turn_release"]=None
    with (segment/"trajectory.csv").open() as f:
        reader=csv.DictReader(f)
        first_index=1 if case=="entry-offset" else 31
        rows=[next(row for row in reader if int(row["release"])==first_index),next(reader)]
    p["releases"]=[r for r in p["releases"] if r["index"]>=first_index]
    first=p["releases"][0]
    p["starts"]={first["move"]:first["start"],first["hold"]:first["parked"]}
    spawn={}
    yaw={}
    for row in rows:
        k=next(k for k,n in p["robot_ids"].items() if n==row["robot"])
        spawn[k]=[float(row["x"]),float(row["y"])]
        yaw[k]=float(row["yaw_rad"])
else:
    raise ValueError(case)
ns={"A":"tb_lab8_a","B":"tb_lab8_b"}
mount=Path("../localisation/initialization.json")
m=json.loads(mount.read_text())
mount.write_text(json.dumps({n:m[p["robot_ids"][k]] for k,n in ns.items()}))
p["robot_ids"]=ns
for f in (Path("plan.json"),Path("/out/plan.json")): f.write_text(json.dumps(p,indent=2))
import yaml
Path("robots.yaml").write_text(yaml.safe_dump([dict(robot_name=n,x=spawn[k][0],y=spawn[k][1],
           yaw=yaw[k]) for k,n in ns.items()]))
seeds=yaml.safe_load(Path("robots.yaml").read_text())
if case in ("entry-align","full-align"):
    robot=next(s for s in seeds if s["robot_name"]==ns["A"])
    for var,scale,key in (("SEED_X_MM",.001,"x"),("SEED_Y_MM",.001,"y"),("SEED_DEG",math.pi/180,"yaw")):
        robot[key]+=float(os.environ.get(var,"0"))*scale
    Path("/out/seeds.json").write_text(json.dumps(dict(spawn=yaml.safe_load(Path("robots.yaml").read_text()),amcl=seeds),indent=2))
Path("amcl-seeds.yaml").write_text(yaml.safe_dump(seeds))
nav=(a/"control.launch.py").read_text().replace('"184"','"203"').replace('("tb_111","tb_116")',
           '("tb_lab8_a","tb_lab8_b")').replace('"use_sim_time":False','"use_sim_time":True')
Path("sim_nav.launch.py").write_text(nav)
PY
args=(/lab8/launch/navigation.launch.py robots_file:=/tmp/test/stack/robots.yaml)
ros2 launch "${args[@]}" component:=sim world_file:=/lab8/maps/field-320x300/field.world gui:=false camera:=false >/out/gazebo.log 2>&1 &
for i in {1..100}; do
    if grep -q 'Successfully spawned entity \[tb_lab8_a\]' /out/gazebo.log && grep -q 'Successfully spawned entity \[tb_lab8_b\]' /out/gazebo.log; then break; fi
    sleep 1
done
grep -q 'Successfully spawned entity \[tb_lab8_b\]' /out/gazebo.log
ros2 launch /lab8/launch/navigation.launch.py robots_file:=/tmp/test/stack/amcl-seeds.yaml component:=localise map_file:=/lab8/maps/field-320x300/field.yaml >/out/amcl.log 2>&1 &
ros2 launch /tmp/test/stack/sim_nav.launch.py >/out/nav.log 2>&1 &
for i in {1..75}; do
    if [[ $(grep -c 'Managed nodes are active' /out/nav.log || true) -ge 2 && $(grep -c 'Managed nodes are active' /out/amcl.log || true) -ge 3 ]]; then break; fi
    if [[ $i == 15 ]] && grep -q 'failed to send response' /out/amcl.log; then
        # A lost lifecycle response can leave a configured simulator node
        # inactive. Only complete its startup, before recording or actuation.
        for node in /map_server /tb_lab8_a/amcl /tb_lab8_b/amcl; do
            state=$(timeout 4 ros2 lifecycle get "$node" || true)
            if [[ "$state" == 'inactive [2]' ]]; then
                timeout 5 ros2 lifecycle set "$node" activate >>/out/amcl-startup.log 2>&1 || true
            fi
        done
    fi
    if [[ -f /out/amcl-startup.log ]] && [[ $(grep -c 'createLaserObject' /out/amcl.log || true) -ge 2 && $(grep -c 'Managed nodes are active' /out/nav.log || true) -ge 2 ]]; then break; fi
    sleep 1
done
if [[ "${R1_CASE:-}" == *align ]] && [[ $(grep -c 'Managed nodes are active' /out/nav.log || true) -lt 2 ]]; then
    echo "Simulator startup failed: both Nav2 stacks must be active before any release." >&2
    exit 2
fi
export PYTHONPATH=/lab8:/tmp/test/stack:/out/policy:${PYTHONPATH:-}
extra=()
if [[ "${R1_CASE:-full}" == entry-* || "${R1_CASE:-full}" == full-align ]]; then extra+=(/tb_lab8_a/scan /tb_lab8_a/collision_checked /tb_lab8_a/amcl_pose /tb_lab8_a/initialpose); fi
ros2 bag record -o /out/bag /clock /tf /tf_static /tb_lab8_a/cmd_vel /tb_lab8_b/cmd_vel /tb_lab8_a/odom /tb_lab8_b/odom "${extra[@]}" >/out/record.log 2>&1 &
rec=$!
echo "$rec" >/out/bag.pid
stdbuf -oL gz topic -e /gazebo/lab7_field_320x300/pose/info | python3 -m scripts.record_field_truth /out/truth.csv &
sleep 2
rc=0
executor=sim_executor
if [[ "${R1_CASE:-}" == full-align ]]; then executor=full_alignment; fi
python3 -u "/out/policy/$executor.py" --ros-args -p use_sim_time:=true >/out/execution.log 2>&1 || rc=$?
sleep 1
kill -INT "$rec"
wait "$rec" || true
echo "$rc" >/out/exit.txt
exit "$rc"
