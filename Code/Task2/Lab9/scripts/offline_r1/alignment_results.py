"""Audit both simulated robots and summarize repetitions of the current controller."""
import csv
import ast
import hashlib
import itertools
import json
import math
from pathlib import Path

from sweep_entry import DOOR, geometric_gap
from test_alignment_sim import OUT


def load(path):
    return json.loads(path.read_text())


def closest_at(samples,stamp):
    return min(samples,key=lambda r:abs(int(r["sim_ns"])-stamp))


def metrics(folder):
    run=load(folder/"result.json")
    seeds=load(folder/"seeds.json")
    simulated=seeds["spawn"][0]
    seed=seeds["amcl"][0]
    assert simulated["robot_name"]==seed["robot_name"]=="tb_lab8_a"
    dx=round(1000*(seed["x"]-simulated["x"]))
    dy=round(1000*(seed["y"]-simulated["y"]))
    deg=round(math.degrees(seed["yaw"]-simulated["yaw"]))
    name=folder.name.split("_")[0]
    base=dict(trial=folder.name,scenario=name,seed_dx_mm=dx,seed_dy_mm=dy,seed_deg=deg,
              started=bool(run["last_entry_observation"]),completed=len(run["arrivals"]),
              failure=run["failure"],passed=False)
    if not (folder/"verification.json").exists():
        return base
    v=load(folder/"verification.json")
    with (folder/"trajectory.csv").open() as f:
        xs=[float(r["x"]) for r in csv.DictReader(f)
            if r["robot"]=="tb_lab8_a" and r["R1_padded_scan_gap_m"]]
    obs=run["last_entry_observation"]
    if obs.get("inside"):
        xs.append(obs["x"])
    gap=run["min_entry_gap_m"]
    base.update(laser_mm=1000*gap if gap is not None else None,
                map_mm=1000*min(map(geometric_gap,xs)) if xs else None,
                min_peer_m=v["min_truth_centres_m"],overlap=v["command_topic_overlap_count"],
                ends_zero=v["command_topics_ended_stopped"],elapsed_s=v["executor_elapsed_wall_s"],
                err111_mm=1000*v["truth_final_errors_m"]["B"],err116_mm=1000*v["truth_final_errors_m"]["A"])
    events=load(folder/"alignment.json") if (folder/"alignment.json").exists() else []
    done=next((e for e in events if e["event"]=="aligned and stopped"),None)
    if not done or "sim_ns" not in done:
        if v["all_releases_completed"]:
            base["passed"]=None  # Early pilot has no timestamp to audit the gate.
        return base
    begin=next(e for e in events if e["event"]=="before staging")
    with (folder/"truth.csv").open() as f:
        truth=list(csv.DictReader(f))
    for robot,number in (("A",116),("B",111)):
        door=[r for r in truth if r["robot"]==robot and .66<float(r["x"])<1.17 and 1.807<float(r["y"])<2.42]
        if door:
            base[f"truth_map{number}_mm"]=1000*min(geometric_gap(float(r["x"])) for r in door)
            base[f"truth_door{number}_max_deg"]=max(abs(math.degrees(math.remainder(float(r["yaw_rad"])-math.pi/2,math.pi))) for r in door)
    a=closest_at((r for r in truth if r["robot"]=="A"),done["sim_ns"])
    held=[r for r in truth if r["robot"]=="B" and begin["sim_ns"]<=int(r["sim_ns"])<=done["sim_ns"]]
    assert abs(int(a["sim_ns"])-done["sim_ns"])<100_000_000 and held
    xy=lambda r:(float(r["x"]),float(r["y"]))
    base.update(gate_true_offset_mm=1000*(float(a["x"])-DOOR["axis_lane_x_m"]),
                gate_true_angle_deg=math.degrees(float(a["yaw_rad"]))-90,
                gate_true_y_m=float(a["y"]),
                held111_drift_mm=1000*max(math.dist(xy(held[0]),xy(r)) for r in held))
    truth_door_ok=all(base.get(f"truth_map{n}_mm",8)>=8 and base.get(f"truth_door{n}_max_deg",0)<=14 for n in (111,116))
    base["passed"]=(v["all_releases_completed"] and base["overlap"]==0 and base["ends_zero"] and truth_door_ok
                    and base["min_peer_m"]>=load(folder/"plan.json")["guard_m"]+.01
                    and max(base["err111_mm"],base["err116_mm"])<=35 and base["held111_drift_mm"]<=25
                    and min(base["map_mm"],base["laser_mm"])>=8 and base["gate_true_y_m"]<1.807
                    and abs(base["gate_true_offset_mm"])<=10 and abs(base["gate_true_angle_deg"])<=4)
    return base


def main():
    def signature(path):
        if path.name=="sim_executor.py":
            # The entry-point extraction for the full-field subclass did not
            # change the imported functions or the short-case executor class.
            tree=ast.parse(path.read_text(encoding="utf-8"))
            return tuple(ast.dump(n) for n in tree.body if isinstance(n,(ast.Import,ast.ImportFrom,ast.ClassDef)))
        return hashlib.sha256(path.read_text().encode()).digest()
    source=Path(__file__).parent
    files=("align_entry.py","sim_executor.py","door_policy.py")
    rows=[]
    for folder in sorted(OUT.iterdir()):
        if (folder/"result.json").exists():
            r=metrics(folder)
        elif (folder/"container.log").is_file() and "Simulator startup failed" in (folder/"container.log").read_text(errors="replace"):
            r=dict(trial=folder.name,scenario=folder.name.split("_")[0],started=False,
                   passed=False,completed=0,failure="Both Nav2 stacks were not active before dispatch")
        else:
            continue
        r["current_policy"]=all(signature(folder/"policy"/f)==signature(source/f) for f in files)
        if r["scenario"]=="full":
            r["current_policy"] &= all((folder/"policy"/f).exists() and signature(folder/"policy"/f)==signature(source/f)
                                      for f in ("approach_plan.py","full_alignment.py"))
        rows.append(r)
    fields=list(dict.fromkeys(k for r in rows for k in r))
    with (OUT/"trials.csv").open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    lines=["# R1 自动对中离线复测", "",
           "left / right 分别为左偏 24 mm 朝左 18°、右偏 24 mm 朝右 18°，从第 35 次放行开始，共 8 段。full 从原始 R8/R1 起点开始，共 42 段。误差为 116 的 AMCL 初值减 Gazebo 出生位姿，111 在每轮均参与执行。","","| 场景 | AMCL 误差 (x mm, y mm, °) | 双车通过 | 最小激光余量 mm | 最小地图余量 mm | 各轮记录 |",
           "|---|---|---:|---:|---:|---|"]
    key=lambda r:(r["scenario"],r["seed_dx_mm"],r["seed_dy_mm"],r["seed_deg"])
    current=[r for r in rows if r["current_policy"] and r["started"]]
    for group,items in itertools.groupby(sorted(current,key=key),key=key):
        rr=list(items)
        def minimum(k):
            values=[r[k] for r in rr if r.get(k) is not None]
            return f"{min(values):.1f}" if values else "—"
        links=" / ".join(f'[{r["completed"]} 段]({r["trial"]}/result.json)' for r in rr)
        lines.append(f"| {group[0]} | {group[1:]} | {sum(r['passed'] for r in rr)}/{len(rr)} | {minimum('laser_mm')} | {minimum('map_mm')} | {links} |")
    focused=[r for r in current if r["scenario"]!="full"]
    if focused and all(r["passed"] for r in focused):
        def peak(k):
            return max(abs(r[k]) for r in focused)
        lines+=["",f"入门场景共 {len(focused)} 轮。116 门外停稳时的真值最大横偏 {peak('gate_true_offset_mm'):.1f} mm、最大角偏 {peak('gate_true_angle_deg'):.1f}°。111、116 的最大真值终点误差分别为 {peak('err111_mm'):.1f}、{peak('err116_mm'):.1f} mm。"]
    lines+=["","| 整场记录 | 完成段数 | 用时 s | 最小真值车心距 m | 111 真值终点误差 mm | 116 真值终点误差 mm |",
            "|---|---:|---:|---:|---:|---:|"]
    for r in current:
        if r["scenario"]=="full" and "elapsed_s" in r:
            lines.append(f"| [{r['trial']}]({r['trial']}/verification.json) | {r['completed']}/42 | {r['elapsed_s']:.1f} | {r['min_peer_m']:.3f} | {r['err111_mm']:.1f} | {r['err116_mm']:.1f} |")
    prior_full=[r for r in rows if r["scenario"]=="full" and not r["current_policy"]]
    if prior_full:
        lines+=["","### 之前的整场试验","","| 记录 | 完成段数 | 结果 |","|---|---:|---|"]
        for r in prior_full:
            verdict=r["failure"] or ("通过真值核验" if r["passed"] else "未通过事后真值核验")
            artifact="result.json" if (OUT/r["trial"]/"result.json").exists() else "container.log"
            lines.append(f"| [{r['trial']}]({r['trial']}/{artifact}) | {r['completed']}/42 | {verdict} |")
    for r in rows:
        if r["current_policy"] and not r["started"]:
            lines+=["",f'[{r["trial"]} 初始化日志]({r["trial"]}/container.log)：未开始位姿测试，单独保留。']
    lines+=["","两项余量均指 116 位于门区时的最小值。激光余量相对 30 cm 加宽外廓；地图余量按原 14° 偏航包络计算。两项下限都是 8 mm。初始估计有偏差时先在静止状态进行激光匹配，保持 25 mm 起点验收条件。",
        "","第 35 次放行轮到 116 时，111 原地等待。116 在门外转向、朝中心线横移、停稳，再转向 R1。静止时用多帧激光与墙面配准来校正 AMCL。对中指令经过 Nav2 速度平滑器、碰撞监测和串行执行器的速度许可，门内直行继续使用 FollowPath。横偏 ≤10 mm、角偏 ≤4° 才交还路径跟踪。整个对中过程要求定位车心 y < 1.800 m，门区从 1.807 m 开始。",
        "","整场执行在每段放行前停稳校核活动车辆的定位，第 35 段由专门的对中流程完成。111 离开 R1，在旧的门外禁转边界外分段转向，转动间歇停车匹配墙面；驶向 R8 时，累计行驶 0.45 m 或转角超过 45° 也触发定位复核。116 在 R4 旁的转弯点向通道中部移约 60 mm。所有米制线段重新验证墙距、车距及 CBS 放行顺序，第 35–42 段的目标与局部试验一致。",
        "","静止配准遇到传感器过期时，两车速度持续置零。只有所有原检查恢复通过、双车里程计连续 0.35 s 确认停稳，才继续；3 s 内无法恢复便结束执行。行驶中继续使用原有的立即停车逻辑。",
        "","通过要求涵盖全部预定放行、两车无速度指令重叠、最终均零指令、两车真值目标误差均 ≤35 mm、对中时 111 真值移动 ≤25 mm，以及 116 在门外摆正后真值横偏 ≤10 mm、角偏 ≤4°。同时核对真值轨迹的两车中心间距、门内朝向及地图外廓余量。真值只用于事后审核。",
        "","从仓库根目录复现入门组：`python -B Lab9/scripts/offline_r1/test_alignment_sim.py --bias 0 -1 1 --rep 101`。整场组使用 `--sides full --bias 0 1 --rep 101`。编号须选择新的轮次，以保留之前的录包。",
        "","[逐轮 CSV](trials.csv) 包含初始化失败、早期版本及真值指标。每个目录保留策略快照、出生与定位初值、对中事件、轨迹和录包。"]
    (OUT/"comparison.md").write_text("\n".join(lines)+"\n",encoding="utf-8")


if __name__=="__main__":
    main()
