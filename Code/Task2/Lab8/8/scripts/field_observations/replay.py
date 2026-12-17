"""Draw the station plan and a time-stamped replay from Gazebo samples."""
import bisect
import csv
import json
import sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

base = Path(sys.argv[1])
plan = json.loads((base / "plan.json").read_text())
scale = 148
def xy(p):
    return round(34+scale*p[0]), round(491-scale*p[1])
def box(p, radius):
    x,y=xy(p)
    return (x-radius,y-radius,x+radius,y+radius)
font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",14)
bold = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",17)
bg = Image.new("RGB",(740,535),"#faf9f5")
draw = ImageDraw.Draw(bg)
for left,bottom,right,top in plan["walls"]:
    draw.rectangle((*xy((left,top)),*xy((right,bottom))),fill="#485757")
colors={"A":"#007d88","B":"#be5221"}
for name in colors:
    points=[plan["starts"][name]]+[r["end"] for r in plan["releases"] if r["move"]==name]
    draw.line([xy(p) for p in points],fill=colors[name],width=2)
    draw.ellipse(box(points[0],5),fill=colors[name])
gate = plan["gate"]
for p,label in [(plan["starts"]["A"],"S1 / R8"),(plan["starts"]["B"],"S2 / R1"),(gate["wait_at"],"A waits")]:
    x,y=xy(p)
    draw.text((x+7,y-19),label,font=font,fill="#131f24",stroke_width=2,stroke_fill="white")
draw.text((30,10),"Lab 9   |   R8 and R1 diagonal swap",font=bold,fill="#233838")
draw.text((530,67),"Serial CBS route",font=bold,fill="#233838")
for r in plan["releases"]:
    n=r["index"]
    suffix={gate["delay_release"]:" clears",gate["entry_release"]:" enters"}.get(n," moves")
    draw.text((530,80+23*n),str(n)+"   "+r["move"]+suffix,fill=colors[r["move"]],font=font)
draw.text((35,506),"Map dimensions 3.20 x 3.00 m",font=font,fill="#233838")
bg.save(base/"station-plan.png")
if not (base/"end.json").exists():
    sys.exit()
with (base/"amcl-trajectory.csv").open() as stream:
    track=list(csv.DictReader(stream))
ticks=[float(r["sim_s"]) for r in track]
with (base/"gazebo-truth.csv").open() as stream:
    poses={"A":[],"B":[]}
    for r in csv.DictReader(stream):
        poses[r["robot"]].append((int(r["sim_ns"])/1e9,(float(r["x"]),float(r["y"]))))
times={k:[p[0] for p in rows] for k,rows in poses.items()}
frames=[]
step=.5
count=int((ticks[-1]-ticks[0])/step)+2
for i in range(count):
    t=min(ticks[-1],ticks[0]+i*step)
    sample=track[max(0,bisect.bisect_right(ticks,t)-1)]
    frame=bg.copy()
    d=ImageDraw.Draw(frame)
    for k in poses:
        index=max(0,bisect.bisect_right(times[k],t)-1)
        p=poses[k][index][1]
        d.ellipse(box(p,11),fill=colors[k],outline="white",width=2)
        x,y=xy(p)
        d.text((x-5,y-8),k,font=font,fill="white")
    d.text((530,291),f"{t-ticks[0]:.1f} sim s",font=bold,fill="#233838")
    d.text((530,325),"Active: "+(sample["active"] or "both hold"),font=font,fill="#233838")
    d.text((530,351),"Confirmed: "+sample["releases_done"]+" / 6",font=font,fill="#233838")
    frames.append(frame.convert("P",palette=Image.ADAPTIVE))
frames[0].save(base/"observed-replay.gif",save_all=True,append_images=frames[1:],duration=100,loop=0)
