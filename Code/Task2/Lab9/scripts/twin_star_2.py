"""Offline CBS experiment with shared approaches and a central passing loop."""
import json
import math
from pathlib import Path

from r1_doorway_cbs import (Grid, SerialReplay, cbs_plan, door_clearance, execute, load,
                           planar_origin, save, space_time_a_star, validate_clearance,
                           validate_path, wall_distance)
from exercises.supplied.paths import minimum_distance

RESULTS = Path(__file__).resolve().parents[1]/"results"
OUT = RESULTS/"twin-star-2"
GAP = .470


def corridor_grid(old,lane):
    # Mask the navigable floor to two common approaches and one passing loop.
    # Both branches are available to both robots. CBS chooses the assignment.
    step=(2.275-lane)/17
    gx,gy=lane-12.5*step,1.5-19.5*step
    costs=[]
    for j in range(40):
        for i in range(42):
            x,y=i-12,j-19
            doors=(x==0 and 0<=y<=9) or (x==17 and -9<=y<=0)
            approaches=y==0 and (0<=x<=5 or 12<=x<=17)
            loop=(x in (5,12) and abs(y)<=3) or (abs(y)==3 and 5<=x<=12)
            p=lane+x*step,1.5+y*step
            free=(doors or approaches or loop) and wall_distance(p,p,old["walls"])>=old["radius_m"]
            costs.append(0 if free else 254)
    return Grid(42,40,tuple(costs),step,planar_origin(gx,gy),"map")


def shared_segments(routes):
    def edges(route):
        return {tuple(sorted((u,v))):i for i,(u,v) in enumerate(zip(route,route[1:]),1) if u!=v}
    a,b=edges(routes["A"]),edges(routes["B"])
    shared=[]
    for (u,v),i in a.items():
        if (u,v) in b:
            j=b[(u,v)]
            assert abs(i-j)>1
            shared.append(dict(start=u,end=v,A=i,B=j))
    return shared


def solve():
    old=load(RESULTS/"offline-r1-alignment/full_bias+0_r13/plan.json")
    door=load(RESULTS/"readonly-rviz-20261211T123927Z/retry-1324/stack/doorway.json")
    grid=corridor_grid(old,door["axis_lane_x_m"])
    starts={k:tuple(p) for k,p in old["starts"].items()}
    goals={k:tuple(p) for k,p in old["goals"].items()}
    start_cell={k:grid.map_to_cell(p) for k,p in starts.items()}
    goal_cell={k:grid.map_to_cell(p) for k,p in goals.items()}
    cells=cbs_plan(nav2_cost_map=grid.as_costmap(),starts=start_cell,goals=goal_cell,
                   low_level=space_time_a_star,min_separation_m=GAP)
    if not cells:
        raise ValueError("CBS found no schedule on the proposed corridor")
    validate_clearance(cells,grid.resolution,GAP/2)
    routes={}
    for k,path in cells.items():
        validate_path(grid,start_cell[k],goal_cell[k],path,allow_wait=True)
        routes[k]=[starts[k],*[grid.cell_to_map(c) for c in path[1:-1]],goals[k]]
    steps=max(map(len,routes.values()))-1
    for k,path in routes.items():
        path.extend([goals[k]]*(steps+1-len(path)))
    replay=SerialReplay(starts,old["walls"],old["radius_m"],GAP)
    gaps=[]
    for i in range(1,steps+1):
        legs={k:r[i-1:i+1] for k,r in routes.items()}
        gaps.append(minimum_distance(*legs["A"],*legs["B"]))
        replay.phase=f"CBS {i}"
        execute(legs,replay,GAP,log=lambda _:None)
    shared=shared_segments(routes)
    length=sum(math.dist(e["start"],e["end"]) for e in shared)
    central=sum(math.dist(e["start"],e["end"]) for e in shared if e["start"][1]==e["end"][1])
    assert replay.positions==goals and central>.7
    assert old["guard_m"]+.01<GAP<=min(gaps)<=old["min_peer_m"]
    plan=dict(name="双星二号",executed=False,source="CBS with shared approaches, offline metric interpolation",
              starts=starts,goals=goals,walls=old["walls"],field_size_m=old["field_size_m"],
              radius_m=old["radius_m"],guard_m=old["guard_m"],planning_gap_m=GAP,
              cell_m=grid.resolution,cells=cells,cbs_steps=steps,routes=routes,shared=shared,
              shared_m=length,central_shared_m=central,step_min_m=gaps,min_peer_m=min(gaps),
              min_wall_m=min(r["wall_m"] for r in replay.rows),releases=replay.rows,
              serial_min_m=replay.minimum,old_min_m=old["min_peer_m"],old_gap_m=old["planning_gap_m"],
              previous={k:[starts[k],*[r["end"] for r in old["releases"] if r["move"]==k]] for k in starts})
    plan["r1"]=door_clearance(plan,door["side_limits_m"],.15)
    assert plan["r1"]["any_yaw_m"]>=0
    return plan


if __name__=="__main__":
    data=solve()
    OUT.mkdir(exist_ok=True)
    save(OUT/"plan.json",data)
    template=(OUT/"src/presentation/graphics/replay.template.html").read_text(encoding="utf-8")
    (OUT/"replay.html").write_text(template.replace("__PLAN_JSON__",json.dumps(data)),encoding="utf-8")
