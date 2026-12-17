"""Validate the remaining serial releases after the R1 straight-out recovery."""
import json
import math
import sys
from pathlib import Path
base=Path(__file__).resolve().parent
sys.path.insert(0,str(base.parents[3]/"Lab8/8"))
from scripts.field_swap_plan import SerialReplay

def read(path): return json.loads(path.read_text())
def build(actual):
    original=read(base/"stack/plan.json")
    names=original["robot_ids"]
    starts={k:tuple(actual[n][:2]) for k,n in names.items()}
    x,y=starts["B"]
    if not (.89<x<.945 and 1.74<y<1.84):
        raise ValueError("111 recovery pose differs from the stopped doorway pose")
    if math.dist(starts["A"],(2.008,1.237))>.04:
        raise ValueError("116 no longer at its verified hold")
    sim=SerialReplay(starts,original["walls"],original["radius_m"],original["planning_gap_m"])
    def move(k,goal,label):
        sim.phase=label
        sim.move(k,sim.positions[k],tuple(goal),sim.positions.copy())
    move("B",(x,1.68),"R1 直行离开门口")
    for row in original["releases"][9:]:
        k=row["move"]
        goal=list(row["end"])
        if row["index"]==10: goal[1]=1.68
        elif row["index"]==12: goal[1]=1.72
        move(k,goal,"原放行 "+str(row["index"]))
    assert all(math.dist(sim.positions[k],g)<1e-10 for k,g in original["goals"].items())
    return dict(original,source="Recovery from recorded stop; serial CBS route with checked R1 exit connector",
                starts=starts,releases=sim.rows,min_peer_m=sim.minimum,
                min_wall_m=min(r["wall_m"] for r in sim.rows),executed=False)

if __name__=="__main__":
    state=read(base.parent/"swap-execute-20261211T133004Z/audit.json")["stopped_pose"]
    actual={n:(s["x"],s["y"]) for n,s in state.items()}
    d=build(actual)
    (base/"resume-preview.json").write_text(json.dumps(d,indent=2,ensure_ascii=False),encoding="utf-8")
    print(len(d["releases"]),d["min_peer_m"],d["min_wall_m"])
