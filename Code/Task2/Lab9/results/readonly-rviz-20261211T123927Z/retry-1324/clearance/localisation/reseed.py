"""Initialize control-side AMCL from the static wall fit and observed mounting geometry."""
import json
import math
import os
import time
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from visualization_msgs.msg import MarkerArray, Marker
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time

here=Path(__file__).resolve().parent
fit=json.loads((here/"scan-fit.json").read_text())
assert os.environ.get("ROS_DOMAIN_ID")=="184"
rclpy.init()
node=rclpy.create_node("control_room_scan_initialization")
buf=Buffer()
listener=TransformListener(buf,node)
markers={}
def collect(msg):
    for marker in msg.markers:
        if marker.type==Marker.ARROW:
            markers[marker.id]=marker
node.create_subscription(MarkerArray,"/inspection/labels_and_poses",collect,10)
pubs={n:node.create_publisher(PoseWithCovarianceStamped,"/"+n+"/initialpose",10) for n in fit}
def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
samples={n:[] for n in fit}
deadline=time.monotonic()+9
while time.monotonic()<deadline:
    rclpy.spin_once(node,timeout_sec=.08)
    for i,n in enumerate(fit):
        m=markers.pop(i*10,None)
        if m is None: continue
        try:
            tr=buf.lookup_transform("inspection_layout","inspection/"+n+"/laser",Time.from_msg(m.header.stamp)).transform
        except TransformException:
            markers[i*10]=m
            continue
        # Both displayed poses have the identical layout offset at this timestamp.
        # Relative translation/rotation cancels that offset and recovers the mount.
        b=m.pose
        bx,by=tr.translation.x-b.position.x,tr.translation.y-b.position.y
        c,s=math.cos(yaw(b.orientation)),math.sin(yaw(b.orientation))
        angle=math.remainder(yaw(tr.rotation)-yaw(b.orientation),2*math.pi)
        samples[n].append((c*bx+s*by,-s*bx+c*by,angle))
record={}
for n,values in samples.items():
    if len(values)<5: raise ValueError(f"Too few paired mount observations for {n}: {len(values)}")
    med=np.median(values,axis=0)
    if np.max(np.abs(values-med))>.02: raise ValueError("Unstable laser mount estimate")
    dx,dy,da=med
    laser=fit[n][0]
    heading=math.radians(laser["laser_yaw_deg"])-da
    c,s=math.cos(heading),math.sin(heading)
    lx,ly=laser["laser_xy_m"]
    record[n]=dict(x=lx-c*dx+s*dy,y=ly-s*dx-c*dy,yaw=math.remainder(heading,2*math.pi),
                   mount=med.tolist(),samples=len(values))
    if not pubs[n].get_subscription_count(): raise ValueError("No local AMCL subscribers")
print(record,flush=True)
current={"robots":{n:{"map_to_base_xy_m":None} for n in record}}
for n,p in record.items():
    if current["robots"][n]["map_to_base_xy_m"] is not None:
        p["already_initialized"]=True
        continue
    m=PoseWithCovarianceStamped()
    m.header.frame_id="map"
    m.header.stamp=node.get_clock().now().to_msg()
    m.pose.pose.position.x=p["x"]
    m.pose.pose.position.y=p["y"]
    m.pose.pose.orientation.z=math.sin(p["yaw"]/2)
    m.pose.pose.orientation.w=math.cos(p["yaw"]/2)
    m.pose.covariance[0]=m.pose.covariance[7]=.04**2
    m.pose.covariance[35]=math.radians(4)**2
    pubs[n].publish(m)
    rclpy.spin_once(node,timeout_sec=.2)
(here/"initialization.json").write_text(json.dumps(record,indent=2))
node.destroy_node()
rclpy.shutdown()
