"""Fit the laser frame to the walls inside the operator-confirmed room."""
import json
from pathlib import Path
import numpy as np

here = Path(__file__).resolve().parent
field = here.parents[3] / "Lab8/8/maps/field-320x300"
walls = np.array([w["bounds_m"] for w in json.loads((field/"geometry.json").read_text())["walls"]])
theta = np.deg2rad(np.arange(720) / 2)
dx, dy = (np.where(np.abs(v) < 1e-9, 1e-9, v) for v in (np.cos(theta), np.sin(theta)))

def wall_ranges(x, y):
    tx, tx2 = ((walls[:, k, None] - x) / dx for k in (0, 2))
    ty, ty2 = ((walls[:, k, None] - y) / dy for k in (1, 3))
    enter = np.maximum(np.minimum(tx, tx2), np.minimum(ty, ty2))
    leave = np.minimum(np.maximum(tx, tx2), np.maximum(ty, ty2))
    return np.min(np.where(leave >= np.maximum(enter, 0), np.maximum(enter, 0), 10), axis=0)

def beams(frame, stride=1):
    r = np.asarray(frame["r"], dtype=float)
    i = np.flatnonzero(np.isfinite(r))[::stride]
    a = (np.rint(np.rad2deg(frame["angle"] + i*frame["inc"])*2)).astype(int)
    return a, r[i]

def candidates(xs, ys, headings, a, r):
    indices = (headings[:,None] + a) % 720
    found = []
    for x in xs:
        for y in ys:
            model = wall_ranges(x,y)
            if model.min() < .09:
                continue
            delta = abs(model[indices] - r)
            scores = np.minimum(delta, .30).mean(axis=1)
            for i in np.argsort(scores)[:6]:
                found.append((scores[i], x, y, headings[i] % 720))
    return sorted(found)

def distinct(items, count):
    best = []
    for row in items:
        if all(np.hypot(row[1]-b[1],row[2]-b[2]) > .14 or
               abs((row[3]-b[3]+360)%720-360) > 40 for b in best):
            best.append(row)
            if len(best) == count: break
    return best

def fit(frames, bounds):
    a, r = beams(frames[0],2)
    x1,x2,y1,y2 = bounds
    coarse = candidates(np.arange(x1,x2,.04),np.arange(y1,y2,.04),np.arange(0,720,6),a,r)
    refined = []
    for _,x,y,h in distinct(coarse, 6):
        refined.extend(candidates(x+np.arange(-.04,.041,.01),y+np.arange(-.04,.041,.01),
                                  h+np.arange(-8,9),a,r))
    reports = []
    for _,x,y,h in distinct(sorted(refined),3):
        model=wall_ranges(x,y)
        errors=[]
        for f in frames[1::8]:
            a,r=beams(f)
            errors.extend(abs(model[(a+h)%720]-r))
        e=np.array(errors)
        reports.append(dict(laser_xy_m=[round(x,3),round(y,3)], laser_yaw_deg=float(h/2),
                            median_range_error_m=round(float(np.median(e)),3),
                            within_10cm=round(float(np.mean(e<=.10)),3),validation_rays=len(e)))
    return reports

if __name__ == "__main__":
    data=json.loads((here/"cbs-survey.json").read_text())
    boxes={"tb_111":(.32,1.1,1.98,2.72),"tb_116":(2.0,2.9,.30,1.05)}
    result={k:fit(data[k]["frames"],box) for k,box in boxes.items()}
    (here/"scan-fit.json").write_text(json.dumps(result,indent=2))
    print(json.dumps(result))

