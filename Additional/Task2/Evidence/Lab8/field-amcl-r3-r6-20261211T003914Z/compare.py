"""Summarise one uninterrupted run using AMCL feedback and an independent truth trace."""
import csv
import json
import re
from collections import Counter
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import numpy as np

base = Path(__file__).resolve().parent
def read_json(name):
    return json.loads((base/name).read_text())
def rows(name):
    with (base/name).open() as stream:
        return list(csv.DictReader(stream))

start, end, plan = (read_json(n) for n in ("start.json", "end.json", "plan.json"))
log = (base/"execution.log").read_text()
trace = rows("amcl-trajectory.csv")
clock = np.array([float(r["sim_s"]) for r in trace])
begin_s = clock[0]
def stopped_time(snapshot):
    return max(robot["odom_window_s"][-1] for robot in snapshot["robots"].values())
initial_s, end_s = stopped_time(start), stopped_time(end)

series = {k: [] for k in ("A","B")}
for row in rows("gazebo-truth.csv"):
    series[row["robot"]].append((int(row["sim_ns"])/1e9,float(row["x"]),float(row["y"])))
series = {k: np.array(points) for k,points in series.items()}
for k,t in series.items():
    if t[0,0] > initial_s or t[-1,0] < end_s or np.any(np.diff(t[:,0]) < 0):
        raise ValueError(f"Truth time coverage incomplete for {k}")
def at(k, times):
    t=series[k]
    return np.stack([np.interp(times,t[:,0],t[:,i]) for i in (1,2)],axis=-1)
joint = np.intersect1d(series["A"][:,0],series["B"][:,0])
times = joint[(joint>=begin_s)&(joint<=end_s)]
if not len(times):
    raise ValueError("No synchronized Gazebo observations")
pos={k:at(k,times) for k in series}
gap=np.linalg.norm(pos["A"]-pos["B"],axis=1)
i=int(np.argmin(gap))
amcl={k:np.array([[float(r[k.lower()+"x"]),float(r[k.lower()+"y"])] for r in trace]) for k in series}
tf_gap=np.linalg.norm(amcl["A"]-amcl["B"],axis=1)
final_est={k:np.array(end["robots"][k]["map_tf"][:2]) for k in series}
actual={k:at(k,end_s) for k in series}
sources={k:Counter() for k in series}
for sample in rows("tf-sources.csv"):
    for k in series:
        if sample["child"] == f"tb_lab8_{k.lower()}/odom":
            sources[k][sample["publisher"]] += 1
source_ok=all(list(sources[k])==[f"/tb_lab8_{k.lower()}/amcl"] for k in series)
def dist(a,b): return float(np.linalg.norm(np.array(a)-np.array(b)))
robots={}
for k,other in (("A","B"),("B","A")):
    target=plan["goals"][k]
    robots[k]={"target_m":target,"amcl_end_m":final_est[k].tolist(),"gazebo_end_m":actual[k].tolist(),
               "amcl_target_error_m":dist(final_est[k],target),"gazebo_target_error_m":dist(actual[k],target),
               "gazebo_error_to_peer_true_start_m":dist(actual[k],at(other,initial_s)),
               "end_localization_error_m":dist(actual[k],final_est[k]),"stop_samples":end["robots"][k]["odom_samples"],
               "max_stopped_speed_mps":end["robots"][k]["max_speed_mps"]}
confirmed = [(int(i),k) for i,k in re.findall(r"step (\d+): ([AB]) arrival confirmed",log)]
released = [(int(i),k) for i,k in re.findall(r"step (\d+): release ([AB])",log)]
rc=int((base/"executor-exit.txt").read_text())
limits={"stopped_goal_m":.03,"nav2_goal_m":.02,"centre_guard_m":plan["guard_m"],
        "footprint_radius_m":plan["radius_m"],"cbs_tracking_margin_m":plan["planning_gap_m"]-plan["guard_m"]}
last_release=plan["releases"][released[-1][0]-1] if released else None
violations=[r for r in rows("hold.csv") if r["violation"]=="1"]
hold_event=None
if violations:
    r=violations[0]
    hold_event={"held":r["held"],"moving":r["active"],"speed_mps":float(r["speed_mps"]),
                "turn_radps":float(r["turn_radps"]),"waypoint_error_m":float(r["error_m"]),
                "odom_ns":int(r["odom_ns"]),"separation_estimate_m":float(r["separation_m"])}
out={"localization":"AMCL only","tf_authority_ok":source_ok,"map_to_odom_publishers":sources,
     "resumed":False,"replans_after_start":0,"executor_exit":rc,"planned_releases":len(plan["releases"]),
     "confirmed_releases":len(confirmed),"last_release":last_release,"exchange_completed_by_executor":rc==0 and len(confirmed)==len(plan["releases"]),
     "both_true_ends_within_tolerance":all(r["gazebo_target_error_m"]<=limits["stopped_goal_m"] for r in robots.values()),
     "stop_reason":next((line for line in reversed(log.splitlines()) if "RuntimeError:" in line),None),
     "hold_violation":hold_event,"limits":limits,"planned_min_centre_m":plan["min_peer_m"],"truth_min_centre_m":float(gap[i]),
     "truth_min_at_sim_s":float(times[i]),"truth_closest_poses_m":{k:p[i].tolist() for k,p in pos.items()},
     "truth_synchronized_samples":len(times),"truth_max_paired_sample_gap_s":float(np.max(np.diff(times))),
     "recorded_execution_sim_s":float(clock[-1]-clock[0]),"amcl_min_centre_m":float(min(tf_gap)),
     "truth_guard_met":bool(min(gap)>=plan["guard_m"]),"robots":robots}
(base/"summary.json").write_text(json.dumps(out,indent=2)+"\n")
fig,(ax,bx)=plt.subplots(1,2,figsize=(11,5.1),gridspec_kw={"width_ratios":[1.15,1]},constrained_layout=True)
for x0,y0,x1,y1 in plan["walls"]:
    ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,color="#455459"))
colors={"A":"#057c93","B":"#c85d20"}
for k in series:
    route=np.array([plan["starts"][k]]+[r["end"] for r in plan["releases"] if r["move"]==k])
    ax.plot(*route.T,":",lw=1.6,color=colors[k],alpha=.6)
    ax.plot(*pos[k].T,color=colors[k],lw=2.5)
    ax.plot(*amcl[k].T,"--",color=colors[k],lw=1.3,alpha=.85)
    ax.plot(*actual[k],"o",color=colors[k],ms=6)
    ax.plot(*plan["goals"][k],marker="x",color=colors[k],ms=10,mew=2)
ax.text(2.50,2.53,"R3"); ax.text(.50,.48,"R6")
ax.set(xlim=(-.05,3.25),ylim=(-.05,3.05),aspect="equal",xlabel="Map x (m)",ylabel="Map y (m)",title="A: R3 to R6     B: R6 to R3")
ax.legend(handles=[Line2D([0],[0],color="#324348",ls=s,label=l) for s,l in [("-","Gazebo"),("--","AMCL"),(":","CBS plan")]],fontsize=8,loc="upper left")
bx.plot(times-begin_s,gap,label="Gazebo",color="#007586",lw=2)
bx.plot(clock-begin_s,tf_gap,"--",label="AMCL",color="#a45318",lw=1.3)
bx.axhline(plan["guard_m"],ls=":",label="Serial guard",color="#6f3d50")
bx.scatter(times[i]-begin_s,gap[i],s=24,color="#007586")
bx.set(xlabel="Simulation time since release checks began (s)",ylabel="Centre distance (m)",title="Robot separation")
bx.grid(alpha=.2); bx.legend(fontsize=9)
fig.savefig(base/"observed.png",dpi=150)
print(json.dumps(out,indent=2))
