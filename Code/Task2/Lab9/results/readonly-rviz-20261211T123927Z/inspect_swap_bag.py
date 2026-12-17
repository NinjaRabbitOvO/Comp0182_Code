"""Measure departure positions, heading and twist from the physical preflight bag."""
import json
import math
import sqlite3
import sys
from pathlib import Path
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

folder=Path(sys.argv[1])
con=sqlite3.connect(next(folder.glob("*.db3")).as_uri()+"?mode=ro",uri=True)
meta={i:(name,get_message(typ)) for i,name,typ in con.execute("select id,name,type from topics")}
last={}
scans={}
motion={}
def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y))
for i,t,b in con.execute("select topic_id,timestamp,data from messages order by timestamp"):
    name,typ=meta[i]
    m=deserialize_message(b,typ)
    if name=="/tf":
        for tr in m.transforms: last[(tr.header.frame_id,tr.child_frame_id)]=tr.transform
    if name.endswith("/odom"):
        tw=m.twist.twist
        motion.setdefault(name.split("/")[1],[]).append([abs(tw.linear.x),abs(tw.angular.z)])
    if name.endswith("/scan"):
        scans[name.split("/")[1]]=scans.get(name.split("/")[1],0)+1
result={}
for n in motion:
    a=last["map",n+"/odom"]; b=last[n+"/odom",n+"/base_footprint"]
    h=yaw(a.rotation)
    result[n]=dict(x=a.translation.x+math.cos(h)*b.translation.x-math.sin(h)*b.translation.y,
                   y=a.translation.y+math.sin(h)*b.translation.x+math.cos(h)*b.translation.y,
                   yaw_deg=math.degrees(math.remainder(h+yaw(b.rotation),2*math.pi)),
                   max_v_mps=max(v for v,w in motion[n]),max_w_radps=max(w for v,w in motion[n]),
                   scan_count=scans[n])
(folder/"departure.json").write_text(json.dumps(result,indent=2))
print(json.dumps(result))
