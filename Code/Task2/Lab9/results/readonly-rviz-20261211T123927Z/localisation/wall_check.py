"""Control-side, passive verification of live wall alignment and map-frame TF."""
import json
import math
import time
from collections import deque
from pathlib import Path
import numpy as np
import cv2
import rclpy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener, TransformException
rclpy.init()
node=rclpy.create_node("joint_wall_alignment_check")
buf=Buffer()
listener=TransformListener(buf,node)
names=["tb_111","tb_116"]
mapping={}
scans={n:deque(maxlen=20) for n in names}
hits={n:deque(maxlen=30) for n in names}
initial={}
poses={}
def map_cb(m):
    pixels=np.asarray(m.data).reshape(m.info.height,m.info.width)
    mask=(pixels<65).astype("uint8")
    d=cv2.distanceTransform(mask,cv2.DIST_L2,cv2.DIST_MASK_PRECISE)*m.info.resolution
    mapping.update(d=d,ox=m.info.origin.position.x,oy=m.info.origin.position.y,res=m.info.resolution)
def note(data,n,m):
    data[n]=dict(x=m.pose.pose.position.x,y=m.pose.pose.position.y,frame=m.header.frame_id,
                 stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9)
node.create_subscription(OccupancyGrid,"/map",map_cb,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
for n in names:
    node.create_subscription(LaserScan,"/"+n+"/scan",lambda m,n=n:scans[n].append(m),qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped,"/"+n+"/initialpose",lambda m,n=n:note(initial,n,m),10)
    node.create_subscription(PoseWithCovarianceStamped,"/"+n+"/amcl_pose",lambda m,n=n:note(poses,n,m),
                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
def sample(n,m):
    t=buf.lookup_transform("map",m.header.frame_id,Time.from_msg(m.header.stamp)).transform
    q=t.rotation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    r=np.asarray(m.ranges)
    valid=np.isfinite(r)&(r>=m.range_min)&(r<m.range_max)
    a=m.angle_min+np.where(valid)[0]*m.angle_increment+yaw
    x=np.floor((t.translation.x+r[valid]*np.cos(a)-mapping["ox"])/mapping["res"]).astype(int)
    y=np.floor((t.translation.y+r[valid]*np.sin(a)-mapping["oy"])/mapping["res"]).astype(int)
    d=mapping["d"]
    inside=(x>=0)&(y>=0)&(x<d.shape[1])&(y<d.shape[0])
    hit=np.full(len(x),np.inf)
    hit[inside]=d[y[inside],x[inside]]
    if len(x):
        hits[n].append((time.monotonic(),hit))
deadline=0
while rclpy.ok():
    rclpy.spin_once(node,timeout_sec=.05)
    for n in names:
        if scans[n] and mapping:
            try:
                sample(n,scans[n][0]); scans[n].popleft()
            except TransformException:
                pass
    if time.monotonic()<deadline: continue
    deadline=time.monotonic()+2
    status={"map_received":bool(mapping),"initial_pose_inputs":initial,"amcl_outputs":poses,"robots":{}}
    for n in names:
        data={}
        try:
            t=buf.lookup_transform("map",n+"/base_footprint",Time())
            data["map_to_base_xy_m"]=[t.transform.translation.x,t.transform.translation.y]
            data["map_to_base_age_s"]=(node.get_clock().now().nanoseconds-Time.from_msg(t.header.stamp).nanoseconds)/1e9
        except TransformException:
            data["map_to_base_xy_m"]=None
        recent=[a for tm,a in hits[n] if time.monotonic()-tm<5]
        if recent:
            rays=np.concatenate(recent)
            data.update(scan_frames=len(recent),finite_returns=len(rays),within_10cm_fraction=float(np.mean(rays<=.10)),
                        median_wall_distance_m=float(np.median(rays)) if np.isfinite(np.median(rays)) else None)
        status["robots"][n]=data
    path=Path("/view/localisation/wall-check.tmp");path.write_text(json.dumps(status,indent=2))
    path.replace("/view/localisation/wall-check.json")
