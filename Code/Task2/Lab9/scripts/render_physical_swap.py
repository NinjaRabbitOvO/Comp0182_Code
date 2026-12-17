"""Render measured map-frame poses from one recorded physical serial run."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("plan",type=Path)
    args=parser.parse_args()
    plan=json.loads(args.plan.read_text(encoding="utf-8"))
    simulation=set(plan["robot_ids"].values())=={"tb_lab8_a","tb_lab8_b"}
    result_file="result.json" if simulation else "summary.json"
    summary=json.loads((args.run/result_file).read_text())
    with (args.run/"trajectory.csv").open() as f:
        rows=list(csv.DictReader(f))
    samples={name:[r for r in rows if r["robot"]==name] for name in plan["robot_ids"].values()}
    start=float(rows[0]["time_s"])
    times={n:[float(r["time_s"])-start for r in rr] for n,rr in samples.items()}
    duration=float(rows[-1]["time_s"])-start
    size=(1000,680)
    base=np.full((size[1],size[0],3),249,np.uint8)
    def xy(x,y): return (round(30+185*x),round(620-185*y))
    def label(img,text,x,y,scale=.55,color=(49,47,41)):
        cv2.putText(img,text,(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,color,1,cv2.LINE_AA)
    title="CBS / offline Gazebo swap" if simulation else "CBS / physical swap"
    label(base,title,30,38,1.0)
    for a,b,c,d in plan["walls"]:
        cv2.rectangle(base,xy(a,d),xy(c,b),(75,80,76),-1)
    names=plan["robot_ids"]
    colors={names["B"]:(167,108,15),names["A"]:(22,87,188)}
    for letter,n in plan["robot_ids"].items():
        route=[plan["starts"][letter],*[r["end"] for r in plan["releases"] if r["move"]==letter]]
        cv2.polylines(base,[np.int32([xy(*p) for p in route])],False,(176,172,160),2,cv2.LINE_AA)
    label(base,"Recorded AMCL + odometry / 4x playback",30,662,.60)
    label(base,"Map-frame measurements",650,117,.76)
    label(base,"111   R1 / S2 to R8 / S1",650,165,.67,colors[names["B"]])
    label(base,"116   R8 / S1 to R1 / S2",650,202,.67,colors[names["A"]])
    label(base,"Thin grey: planned CBS route",650,540,.55)
    label(base,"Colour: measured centre track",650,573,.55)
    label(base,"R1 gap uses 26 cm body model",650,606,.55)
    output=args.run/("sim-swap.mp4" if simulation else "measured-swap.mp4")
    fps=15
    video=cv2.VideoWriter(str(output),cv2.VideoWriter_fourcc(*"mp4v"),fps,size)
    if not video.isOpened(): raise RuntimeError("Video encoder unavailable")
    history={n:[] for n in samples}
    cursors={n:0 for n in samples}
    for t in np.linspace(0,duration,max(2,math.ceil(duration*fps/4)+1)):
        img=base.copy()
        for n,rr in samples.items():
            i=max(0,bisect.bisect_right(times[n],t)-1)
            for s in rr[cursors[n]:i+1]:
                pt=xy(float(s["x"]),float(s["y"]))
                if not history[n] or history[n][-1]!=pt: history[n].append(pt)
            cursors[n]=i+1
            row=rr[i]
            x,y,h=map(float,(row["x"],row["y"],row["yaw_rad"]))
            if len(history[n])>1:
                cv2.polylines(img,[np.int32(history[n])],False,colors[n],3,cv2.LINE_AA)
            corners=[]
            for u,v in ((.13,.13),(.13,-.13),(-.13,-.13),(-.13,.13)):
                corners.append(xy(x+u*math.cos(h)-v*math.sin(h),y+u*math.sin(h)+v*math.cos(h)))
            cv2.polylines(img,[np.int32(corners)],True,colors[n],2,cv2.LINE_AA)
            cv2.arrowedLine(img,xy(x,y),xy(x+.13*math.cos(h),y+.13*math.sin(h)),colors[n],2,cv2.LINE_AA)
            if row["R1_model_scan_gap_m"]:
                number="111" if n==names["B"] else "116"
                label(img,f'{number} R1 gap: {100*float(row["R1_model_scan_gap_m"]):.1f} cm',650,450 if number=="111" else 482)
        label(img,f'{t:.1f} s     Release {row["release"]} / {len(plan["releases"])}',650,300,.67)
        label(img,f'Centre spacing: {float(row["peer_m"]):.3f} m',650,343,.67)
        video.write(img)
    for _ in range(fps): video.write(img)
    video.release()
    cap=cv2.VideoCapture(str(output))
    if not cap.isOpened() or not cap.read()[0]: raise RuntimeError("Could not decode recorded replay")
    cap.release()
    completed=len(summary["arrivals"]) if simulation else summary["completed_releases"]
    print(output,duration,"seconds of data;",completed,"completed releases")

if __name__=="__main__": main()
