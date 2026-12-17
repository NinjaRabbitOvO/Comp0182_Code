"""Audit synchronized TF separation and each R1 laser scan across the saved bag."""
import json,math,sqlite3,sys
from pathlib import Path
import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer,TransformException

run=Path(sys.argv[1])
here=Path(__file__).resolve().parent
plan=json.loads((here/"plan.json").read_text())
mounts=json.loads((here.parent/"localisation/initialization.json").read_text())
db=sqlite3.connect(next((run/"bag").glob("*.db3")).as_uri()+"?mode=ro",uri=True)
meta={i:(n,get_message(t)) for i,n,t in db.execute("select id,name,type from topics")}
lo,hi=db.execute("select min(timestamp),max(timestamp) from messages").fetchone()
buf=Buffer(cache_time=Duration(seconds=(hi-lo)*1e-9+5))
scans=[]
lo,hi=db.execute("select min(timestamp),max(timestamp) from messages").fetchone()
commands={}
for i,t,b in db.execute("select topic_id,timestamp,data from messages order by timestamp"):
    name,typ=meta[i]
    if name not in ["/tf","/tb_111/scan","/tb_116/scan","/tb_111/cmd_vel","/tb_116/cmd_vel"]: continue
    m=deserialize_message(b,typ)
    if name=="/tf":
        for tf in m.transforms:
            if tf.header.frame_id in ("map","tb_111/odom","tb_116/odom"): buf.set_transform(tf,"bag")
    elif name.endswith("/scan"): scans.append((name.split("/")[1],m))
    else: commands[name]=[m.linear.x,m.angular.z]
def pose(n,t):
    tr=buf.lookup_transform("map",n+"/base_footprint",Time(nanoseconds=int(t))).transform
    return np.array([tr.translation.x,tr.translation.y])
dist=[]
for t in range(lo,hi,20_000_000):
    try: dist.append((float(np.linalg.norm(pose("tb_111",t)-pose("tb_116",t))),t))
    except TransformException: pass
gaps={}
for n,m in scans:
    t=Time.from_msg(m.header.stamp).nanoseconds
    try: x,y=pose(n,t)
    except TransformException: continue
    if not (.66<x<1.17 and 1.807<y<2.42): continue
    r=np.array(m.ranges);valid=np.isfinite(r)&(r>=m.range_min)&(r<m.range_max)
    dx,dy,dh=mounts[n]["mount"]
    ang=m.angle_min+np.flatnonzero(valid)*m.angle_increment+dh
    xx=np.abs(dx+r[valid]*np.cos(ang));yy=np.abs(dy+r[valid]*np.sin(ang))
    gaps.setdefault(n,[]).append([float(np.min(np.hypot(np.maximum(xx-h,0),np.maximum(yy-h,0)))) for h in (.13,.15)])
stopped=json.loads((run/"stopped/departure.json").read_text())
result=dict(bag_duration_s=(hi-lo)*1e-9,tf_comparison_at_hz=50,tf_coverage_s=(dist[-1][1]-dist[0][1])*1e-9,
            min_centres_m=min(dist)[0],last_recorded_commands=commands,
            door={n:dict(scans=len(z),min_body_m=min(a for a,b in z),min_padded_m=min(b for a,b in z)) for n,z in gaps.items()},
            stopped_pose=stopped,distance_remaining_m={n:math.dist((stopped[n]["x"],stopped[n]["y"]),plan["goals"][k]) for k,n in plan["robot_ids"].items()})
(run/"audit.json").write_text(json.dumps(result,indent=2))
print(json.dumps(result))
