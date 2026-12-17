"""Offline R1 doorway measurement and serial CBS replay from saved robot data."""
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

LAB8 = Path(__file__).resolve().parents[2] / "Lab8/8"
sys.path.insert(0, str(LAB8))
from exercises.cbs import cbs_plan
from exercises.space_time_astar import space_time_a_star
from exercises.supplied.grid import Grid, planar_origin
from exercises.supplied.paths import position_at, validate_path
from scripts.field_swap_plan import SerialReplay, field_geometry, wall_distance
from scripts.schedule_io import validate_clearance
from scripts.schedule_motion import execute


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def measure(frames, fit, translation):
    # The recorded AMCL snapshot contains x/y only. Retain the scan-fit yaw.
    origin = np.array(fit["laser_xy_m"]) + translation
    widths = []
    bounds = []
    sample_points = []
    for frame in frames:
        ranges = np.array(frame["r"], float)
        bearings = frame["angle"] + np.arange(len(ranges))*frame["inc"] + math.radians(fit["laser_yaw_deg"])
        points = origin + ranges[:, None] * np.column_stack((np.cos(bearings), np.sin(bearings)))
        x, y = points[np.isfinite(ranges)].T
        # Two overlapping wall spans seen by 111; the far side of the right
        # divider also returns echoes. Use the near edge in each cross-section.
        slices = []
        for low, high in ((2.00,2.065),(2.095,2.155)):
            band = (y >= low+translation[1]) & (y <= high+translation[1])
            left = x[band & (x > .45) & (x < .90)]
            right = x[band & (x >= .90) & (x < 1.36)]
            if len(left) >= 2 and len(right) >= 2:
                slices.append((max(left),min(right)))
        if slices:
            widths.append(min(r-l for l,r in slices))
            bounds.append((max(l for l,r in slices),min(r for l,r in slices)))
        sample_points.append(np.column_stack((x,y)))
    if len(bounds) < len(frames)*.75:
        raise ValueError("Insufficient repeated observations of both jambs")
    left, right = np.asarray(bounds).T
    return dict(total_frames=len(frames),paired_frames=len(bounds),
                minimum_slice_width_p05_p50_p95_m=np.quantile(widths,[.05,.5,.95]).tolist(),
                side_limits_m=[float(np.quantile(left,.95)),float(np.quantile(right,.05))],
                scan_height_only=True), sample_points


def build_plan(snapshot, old, lane, measured_limits):
    walls,size = field_geometry(snapshot)
    starts = {k:tuple(p) for k,p in old["starts"].items()}
    goals = {k:starts["B" if k=="A" else "A"] for k in starts}
    radius,gap = old["radius_m"],old["planning_gap_m"]
    # Keep the original R8 door column. Place the R1 door column on the new lane.
    step = (2.275-lane)/10
    gx = lane - (math.ceil(lane/step)+.5)*step
    gy = 1.5 - (math.ceil(1.5/step)+.5)*step
    width,height = math.ceil((size[0]-gx)/step),math.ceil((size[1]-gy)/step)
    costs = []
    for row in range(height):
        for col in range(width):
            p = gx+(col+.5)*step, gy+(row+.5)*step
            free = (0<p[0]<size[0] and 0<p[1]<size[1] and wall_distance(p,p,walls)>=radius)
            if .7<p[0]<1.15 and 1.98<=p[1]<=2.23:
                free = free and measured_limits[0]+radius<=p[0]<=measured_limits[1]-radius
            costs.append(0 if free else 254)
    grid = Grid(width,height,tuple(costs),step,planar_origin(gx,gy),"map")
    cells = {k:grid.map_to_cell(v) for k,v in starts.items()}
    targets = {k:grid.map_to_cell(v) for k,v in goals.items()}
    paths = cbs_plan(nav2_cost_map=grid.as_costmap(),starts=cells,goals=targets,
                     low_level=space_time_a_star,min_separation_m=gap)
    if not paths: raise ValueError("No CBS solution on doorway-adjusted grid")
    validate_clearance(paths,step,gap/2)
    centres = {k:[grid.cell_to_map(c) for c in route] for k,route in paths.items()}
    routes = {k:p.copy() for k,p in centres.items()}
    for k,route in paths.items():
        validate_path(grid,cells[k],targets[k],route,allow_wait=True)
        for i,c in enumerate(route):
            if c != cells[k]: break
            routes[k][i] = starts[k]
        for i in reversed(range(len(route))):
            if route[i] != targets[k]: break
            routes[k][i] = goals[k]
    replay = SerialReplay(starts,walls,radius,gap)
    steps = max(map(len,routes.values()))-1
    for n in range(1,steps+1):
        replay.phase = f"CBS {n}"
        execute({k:[position_at(route,n-1),position_at(route,n)] for k,route in routes.items()},
                replay,gap,log=lambda _:None)
    assert replay.positions == goals
    return dict(source="Recorded stationary real-robot positions and R1 laser measurement",
                executed=False, starts=starts,goals=goals,robot_ids=old["robot_ids"],start_rooms=old["start_rooms"],
                walls=walls,field_size_m=size,radius_m=radius,guard_m=old["guard_m"],planning_gap_m=gap,
                cell_m=step,grid_origin=[gx,gy],cells=paths,cell_centres_m=centres,cbs_steps=steps,
                releases=replay.rows,min_peer_m=replay.minimum,min_wall_m=min(r["wall_m"] for r in replay.rows))


def door_clearance(data, limits, half):
    # Extended jamb envelope across the throat. Include segments whose body
    # (the circumscribed circle) overlaps its y band. Clip before measuring x.
    lower, upper = 1.99-data["radius_m"], 2.18+data["radius_m"]
    records = []
    for row in data["releases"]:
        (x,y),(u,v)=row["start"],row["end"]
        if min(x,u)>1.15 or max(x,u)<.70 or max(y,v)<lower or min(y,v)>upper: continue
        if v != y:
            t0,t1=sorted(((lower-y)/(v-y),(upper-y)/(v-y)))
            x,u = (x+t*(u-x) for t in (max(0,t0),min(1,t1)))
        # Heading for a forward or reverse straight segment has the same square projection.
        dx,dy=np.subtract(row["end"],row["start"])
        extent=half*(abs(dx)+abs(dy))/math.hypot(dx,dy)
        left=min(x,u)-limits[0]
        right=limits[1]-max(x,u)
        records.append(dict(release=row["index"],robot=row["move"],left_m=left-extent,
                            right_m=right-extent,any_yaw_m=min(left,right)-math.sqrt(2)*half))
    return {k:min(r[k] for r in records) for k in ("left_m","right_m","any_yaw_m")}


def draw_survey(path, cloud, plan, prior, limits, lane):
    image=np.full((690,850,3),252,np.uint8)
    def xy(x,y): return round(65+(x-.49)*850), round(100+(2.40-y)*850)
    def label(text, point, size=.54, color=(55,52,46)):
        cv2.putText(image,text,point,cv2.FONT_HERSHEY_SIMPLEX,size,color,1,cv2.LINE_AA)
    label("R1 doorway | stationary laser returns from robot 111",(35,44),.84)
    label("Map frame (metres). Top-down view at laser height.",(36,78))
    for a,b,c,d in plan["walls"]:
        a,c=max(a,.49),min(c,1.36)
        b,d=max(b,1.84),min(d,2.40)
        if a<c and b<d: cv2.rectangle(image,xy(a,d),xy(c,b),(229,228,222),-1)
    pts=np.concatenate(cloud)
    region=pts[(pts[:,0]>.49)&(pts[:,0]<1.36)&(pts[:,1]>1.84)&(pts[:,1]<2.40)]
    for x,y in region: cv2.circle(image,xy(x,y),1,(144,91,24),-1)
    for x in limits:
        cv2.line(image,xy(x,1.99),xy(x,2.18),(54,58,179),2)
    for data, color in [(prior,(84,127,180)),(plan,(46,125,30))]:
        for row in data["releases"]:
            if row["move"]!="B": continue
            a,b=row["start"],row["end"]
            if .49<min(a[0],b[0]) and max(a[0],b[0])<1.36 and min(a[1],b[1])>1.84:
                cv2.line(image,xy(*a),xy(*b),color,2,cv2.LINE_AA)
    cv2.rectangle(image,xy(lane-.15,2.075+.15),xy(lane+.15,2.075-.15),(59,128,89),1)
    label("111",xy(*plan["starts"]["B"]))
    label("0.10 m",xy(.51,1.865),.43)
    cv2.line(image,xy(.51,1.85),xy(.61,1.85),(55,52,46),2)
    label("Blue dots: measured returns     Red: estimated inner limits",(40,610))
    label("Green: adjusted path / 30 cm padded footprint     Tan: previous path",(40,642))
    if not cv2.imwrite(str(path),image): raise OSError("Could not save doorway figure")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for arg in ("prior","survey","output"): parser.add_argument(arg,type=Path)
    args=parser.parse_args()
    old=load(args.prior/"plan.json")
    snap=load(args.prior/"snapshot.json")
    assert all(old["starts"][k]==r["map_tf"] for k,r in snap["robots"].items())
    survey=load(args.survey/"cbs-survey.json")
    fit=load(args.survey/"scan-fit.json")["tb_111"][0]
    seed=load(args.survey/"initialization.json")["tb_111"]
    shift=np.array(old["starts"]["B"])-[seed["x"],seed["y"]]
    report,cloud=measure(survey["tb_111"]["frames"],fit,shift)
    limits=report["side_limits_m"]
    # Maximise the minimum clearance common to the measured and nominal apertures.
    lane=(max(.70,limits[0])+min(1.15,limits[1]))/2
    plan=build_plan(snap,old,lane,limits)
    tuning=yaml.safe_load((Path(__file__).resolve().parents[1]/"real/config/nav_tuning.yaml").read_text())
    body=tuning["body_radius_m"]
    padded=body+tuning["body_clearance_m"]
    assert math.isclose(plan["radius_m"],math.sqrt(2)*padded)
    report.update(method="Per frame: nearest opposing returns in each of two overlapping-jamb y bands; take narrower paired width. Use one-sided repeated edge percentiles for route comparison.",
                  fit_y_bands_m=[[2.00,2.065],[2.095,2.155]],
                  limitations="Repeated scans from one stationary viewpoint; span and percentiles do not include calibration, pose, wall-height or robot dimensional uncertainty. Vehicle sizes are the shared course model, not measurements of either physical unit.",
                  raw_survey_sha256=hashlib.sha256((args.survey/"cbs-survey.json").read_bytes()).hexdigest(),
                  scan_to_snapshot_translation_m=shift.tolist(),axis_lane_x_m=lane,body_model_width_m=2*body,
                  padded_width_m=2*padded,route_comparison={
                      name: {version: door_clearance(data,limits,half) for version,half in
                             (("body_model",body),("nav2_padded",padded))}
                      for name,data in (("old",old),("new",plan))})
    args.output.mkdir(exist_ok=True,parents=True)
    save(args.output/"doorway.json",report)
    save(args.output/"plan.json",plan)
    draw_survey(args.output/"r1-scan.png",cloud,plan,old,limits,lane)
    page=(LAB8/"scripts/field_swap_view.html").read_text(encoding="utf-8")
    page=page.replace("起点来自静止仿真的定位读数。","A 为 116（R8），B 为 111（R1）。起点取自实机静止定位，R1 通道按激光调整。")
    page=page.replace("动画演示 CBS 计划的放行顺序，播放速度仅供观察。","虚线标出实测门边与新通行线。下方动画为规划回放。")
    page=page.replace("最小中心到墙距离","地图墙体的保守中心距").replace("下方动画为规划回放。","下方动画为规划回放。 <a href=\"r1-scan.png\">查看门口激光测量图</a>")
    marks=[[limits[0],"#942b3b"],[limits[1],"#942b3b"],[lane,"#407743"]]
    page=page.replace("for(const [k,pos] of Object.entries(d.starts)){",
                      "for (const [x,c] of "+json.dumps(marks)+") shape('line',{x1:100*x,x2:100*x,y1:height-220,y2:height-198,stroke:c,'stroke-width':1,'stroke-dasharray':'2 1'});\nfor(const [k,pos] of Object.entries(d.starts)){")
    (args.output/"replay.html").write_text(page.replace("__PLAN_JSON__",json.dumps(plan)),encoding="utf-8")
    print(json.dumps(report),plan["cbs_steps"],len(plan["releases"]),plan["min_peer_m"])


if __name__=="__main__":
    main()
