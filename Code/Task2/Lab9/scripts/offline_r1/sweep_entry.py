"""Run paired fresh, network-isolated Gazebo trials; keep every recording."""
import argparse
import csv
import itertools
import json
import math
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from verify_sim import evaluate


ROOT = Path(__file__).resolve().parents[3]
OUTPUT = ROOT/"Lab9/results/offline-r1-entry-sweep"
CASES = list(itertools.product((-16, 0, 16), (-12, 0, 12)))
CASES += [(0,-18),(0,18),(-24,18),(24,-18),(-24,0),(24,0),(-32,0)]
DOOR = json.loads((ROOT/"Lab9/results/readonly-rviz-20261211T123927Z/retry-1324/stack/doorway.json").read_text())


def geometric_gap(x):
    left,right=DOOR["side_limits_m"]
    projected_half_width=.15*(math.cos(math.radians(14))+math.sin(math.radians(14)))
    return min(x-max(.70,left),min(1.15,right)-x)-projected_half_width


def run_case(wsl_root, dx, yaw, repeat, *, folder=None, case="entry-sweep",seed=(0,0,0)):
    folder = folder or OUTPUT/f"x{dx:+03d}_yaw{yaw:+03d}_r{repeat}"
    folder.mkdir(parents=True,exist_ok=False)
    mount = f"{wsl_root}/{folder.relative_to(ROOT).as_posix()}"
    args = ["wsl","-d","Ubuntu-26.04","--exec","podman","run","--rm","--pull=never",
            "--network=none","--shm-size=512m","--env","ROS_DOMAIN_ID=203","--env","ROS_LOCALHOST_ONLY=1",
            "--env","LAB8_FIELD_SERIAL=1","--env",f"R1_CASE={case}","--env",f"R1_OFFSET_MM={dx}",
            "--env",f"SEED_X_MM={seed[0]}","--env",f"SEED_Y_MM={seed[1]}","--env",f"SEED_DEG={seed[2]}",
            "--env",f"R1_YAW_DEG={yaw}","--env","GAZEBO_MODEL_DATABASE_URI=","--env","PYTHONDONTWRITEBYTECODE=1",
            "--volume",f"{wsl_root}/Lab8/8:/lab8:ro","--volume",f"{wsl_root}/Lab9:/lab9:ro",
            "--volume",f"{mount}:/out:rw","localhost/comp0182-lab7:humble","bash","-c",
            "cp /lab9/scripts/offline_r1/sim_setup.sh /tmp/run.sh && exec bash /tmp/run.sh"]
    with (folder/"container.log").open("wb") as log:
        code = subprocess.run(args,stdout=log,stderr=subprocess.STDOUT).returncode
    print(folder.name, "exit",code, flush=True)
    if (folder/"result.json").is_file():
        try:
            (folder/"verification.json").write_text(json.dumps(evaluate(folder),indent=2))
        except (ValueError,FileNotFoundError,TypeError) as e:
            print(folder.name,"recording:",str(e),flush=True)


def summarize():
    rows=[]
    for f in sorted(OUTPUT.glob("x*_r*")):
        if not (f/"result.json").exists():
            continue
        start=json.loads((f/"initial.json").read_text())
        r=json.loads((f/"result.json").read_text())
        o=r["last_entry_observation"]
        with (f/"trajectory.csv").open() as trace:
            gaps=[geometric_gap(float(sample["x"])) for sample in csv.DictReader(trace)
                  if sample["robot"]=="tb_lab8_a" and sample["R1_padded_scan_gap_m"]]
        if o.get("inside"):
            gaps.append(geometric_gap(o["x"]))
        verify=f/"verification.json"
        v=json.loads(verify.read_text()) if verify.exists() else {}
        detail = stop_reason(r["failure"],o)
        rows.append(dict(trial=f.name,offset_mm=start["offset_mm"],yaw_deg=start["angle_deg"],
            pose_test_started=bool(o),passed=v.get("all_releases_completed",False),completed=len(r["arrivals"]),
            min_door_gap_mm=round(1000*r["min_entry_gap_m"],2) if r["min_entry_gap_m"] is not None else None,
            min_geometric_gap_mm=round(1000*min(gaps),2) if gaps else None,
            stop=r["failure"],detail=detail,last_release=o.get("release"),last_x_m=o.get("x"),last_y_m=o.get("y"),
            last_yaw_deg=o.get("yaw_deg"),last_padded_gap_m=o.get("padded_gap_m"),
            nonzero_command_overlap=v.get("command_topic_overlap_count"),ended_stopped=v.get("command_topics_ended_stopped")))
    if rows:
        with (OUTPUT/"trials.csv").open("w",newline="",encoding="utf-8-sig") as f:
            writer=csv.DictWriter(f,fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
        write_table(rows)


def stop_reason(failure,obs):
    if not failure:
        return "完成"
    if "Wrong Gazebo start" in failure:
        return "起点距计划超过 25 mm，未放行"
    if "R1 pose or clearance guard" in failure:
        why=[]
        offset=obs["x"]-DOOR["axis_lane_x_m"]
        tilt=abs(math.remainder(obs["yaw_deg"]-90,180))
        if abs(offset)>.03:
            why.append("横偏超过 30 mm")
        if tilt>14:
            why.append(f"偏航 {tilt:.1f}°")
        if obs["padded_gap_m"]<.008:
            why.append("激光余量低于 8 mm")
        if geometric_gap(obs["x"])<.008:
            why.append("地图门边余量低于 8 mm")
        return "、".join(why) or failure
    if "turning in place" in failure:
        return "门内原地转向"
    if "laser clearance exhausted" in failure:
        return "激光余量低于 8 mm"
    if "FollowPath result 6" in failure:
        return "Nav2 中止跟踪"
    return failure


def write_table(rows):
    lines=["# 116 进入 R1 的离线位姿对照", "",
           "每次重新启动断网 Gazebo、AMCL 和 Nav2。116 从 y = 1.7719 m 开始，距门区边界 35.1 mm。横向 0 对应 x = 0.91536 m，负值向地图左，正值向右。角度 0 表示朝地图正上方，正角向左、负角向右。111 固定从 (2.275, 1.364) m 朝南开始。两车完成第 35–42 次串行放行算通过，共 8 段。", "",
           "激光余量取门区内模拟激光点到 30 cm 加宽正方形外廓的最短距离。地图余量用 AMCL 车心到两侧门边的较短距离，扣除允许偏航 14° 时外廓的最大横向投影半宽 181.83 mm。门边取实测与地图两者中较窄的范围，两项保护下限均为 8 mm。含触发保护的采样。未进入门区记为“—”。失败轮次的余量仅覆盖已观测路段。AMCL 以各次设定的出生位姿初始化。", "",
           "| 横偏 mm | 角偏 ° | 完成次数 / 试验次数 | 各轮最小激光余量 mm | 各轮最小地图余量 mm | 各轮结果与原始记录 |",
           "|---:|---:|---:|---|---|---|"]
    tested=[r for r in rows if r["pose_test_started"]]
    for (dx,yaw),group in itertools.groupby(sorted(tested,key=lambda r:(r["offset_mm"],r["yaw_deg"],int(r["trial"].rsplit("r",1)[1]))),
                                              key=lambda r:(r["offset_mm"],r["yaw_deg"])):
        runs=list(group)
        gaps=" / ".join("—" if r["min_door_gap_mm"] is None else f'{r["min_door_gap_mm"]:.1f}' for r in runs)
        map_gaps=" / ".join("—" if r["min_geometric_gap_mm"] is None else f'{r["min_geometric_gap_mm"]:.1f}' for r in runs)
        verdicts="；".join(f'[{r["completed"]}/8 {r["detail"]}]({r["trial"]}/result.json)' for r in runs)
        lines.append(f"| {dx:+d} | {yaw:+d} | {sum(r['passed'] for r in runs)}/{len(runs)} | {gaps} | {map_gaps} | {verdicts} |")
    for r in rows:
        if not r["pose_test_started"]:
            lines+=["",f'[{r["trial"]} 初始化记录]({r["trial"]}/execution.log)：未取得首个有效的位姿采样，不计入位姿试验。']
    lines+=["","[逐轮数据 CSV](trials.csv)。每个试验目录包含初始位姿、轨迹、录包、控制器日志、真值及核验结果。",
            "","从仓库根目录复现某组并另存为新轮次，例如 `python -B Lab9/scripts/offline_r1/sweep_entry.py --case -16 12 --repetitions 3`。"]
    (OUTPUT/"comparison.md").write_text("\n".join(lines)+"\n",encoding="utf-8")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summary-only",action="store_true")
    parser.add_argument("--repetitions",type=int,nargs="+",default=[1,2])
    parser.add_argument("--workers",type=int,choices=(1,2,3),default=3)
    parser.add_argument("--case",type=int,nargs=2,action="append",metavar=("MM","DEG"))
    args=parser.parse_args()
    if not args.summary_only:
        wsl_root=subprocess.check_output(["wsl","-d","Ubuntu-26.04","--exec","wslpath","-u",ROOT.as_posix()],
                                         text=True).strip()
        trials=[(dx,yaw,i) for i in args.repetitions for dx,yaw in (args.case or CASES)]
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            futures=[pool.submit(run_case,wsl_root,*trial) for trial in trials]
            for future in futures:
                future.result()
    summarize()
