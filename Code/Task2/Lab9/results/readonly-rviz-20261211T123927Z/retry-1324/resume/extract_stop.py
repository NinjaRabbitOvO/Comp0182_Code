"""Extract the last stationary lidar reference in the measured map frame."""
import json,math,sqlite3
from pathlib import Path
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
here=Path(__file__).resolve().parent
ref=here.parents[1]/"swap-execute-20261211T133004Z"
poses=json.loads((ref/"audit.json").read_text())["stopped_pose"]
mounts=json.loads((here.parent/"localisation/initialization.json").read_text())
con=sqlite3.connect(next((ref/"stopped").glob("*.db3")).as_uri()+"?mode=ro",uri=True)
raw,fit={},{}
for n,pose in poses.items():
    raw[n]={"frames":[]}
    for (blob,) in con.execute("select data from messages where topic_id=(select id from topics where name=?) order by timestamp",("/"+n+"/scan",)):
        m=deserialize_message(blob,LaserScan)
        raw[n]["frames"].append(dict(r=[v if math.isfinite(v) and m.range_min<=v<m.range_max else None for v in m.ranges],
                                     inc=m.angle_increment, angle=m.angle_min))
    dx,dy,dh=mounts[n]["mount"];h=math.radians(pose["yaw_deg"])
    fit[n]=[dict(laser_xy_m=[pose["x"]+math.cos(h)*dx-math.sin(h)*dy,pose["y"]+math.sin(h)*dx+math.cos(h)*dy],
                 laser_yaw_deg=math.degrees(h+dh))]
(here/"stop-scans.json").write_text(json.dumps(raw))
(here/"stop-fit.json").write_text(json.dumps(fit))
