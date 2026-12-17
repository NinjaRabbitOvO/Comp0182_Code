import copy
import hashlib
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException

rclpy.init()
node = rclpy.create_node("joint_readonly_inspection")
buffer = Buffer()
listener = TransformListener(buffer,node)
broadcaster = TransformBroadcaster(node)
markers = node.create_publisher(MarkerArray,"/inspection/labels_and_poses",10)
names=["tb_111","tb_116"]
state={n:{"scan_count":0,"odom_count":0,"displayed_scans":0} for n in names}
origin={}
latest={}
original_scan={}
last_draw={}
maps={}
start=time.monotonic()
def odometry(n,m):
    state[n]["odom_count"]+=1
    state[n]["odom_frame"]=m.header.frame_id
    state[n]["base_frame"]=m.child_frame_id
    p=m.pose.pose.position
    state[n]["own_odom_xy_m"]=[p.x,p.y]
    latest[n]=m
    origin.setdefault(n,(p.x,p.y))
def scan(n,m):
    state[n]["scan_count"]+=1
    state[n]["laser_frame"]=m.header.frame_id
    original_scan[n]=m
def record_map(topic,m):
    maps[topic]={"frame":m.header.frame_id,"width":m.info.width,"height":m.info.height,
                 "resolution":m.info.resolution,"data_sha256":hashlib.sha256(bytes((v+256)%256 for v in m.data)).hexdigest()}
def lookup(target,source,stamp=None):
    try:
        return buffer.lookup_transform(target,source,stamp or Time())
    except TransformException:
        return None
scan_pubs={}
for n in names:
    node.create_subscription(LaserScan,"/"+n+"/scan",lambda m,n=n:scan(n,m),qos_profile_sensor_data)
    node.create_subscription(Odometry,"/"+n+"/odom",lambda m,n=n:odometry(n,m),qos_profile_sensor_data)
    scan_pubs[n]=node.create_publisher(LaserScan,"/inspection/"+n+"/scan",qos_profile_sensor_data)
for t in ("/map","/tb_111/map","/tb_116/map"):
    node.create_subscription(OccupancyGrid,t,lambda m,t=t:record_map(t,m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))

def draw(i,n):
    if n not in original_scan or n not in latest: return
    m=original_scan[n]
    stamp=Time.from_msg(m.header.stamp)
    if last_draw.get(n)==stamp.nanoseconds: return
    od=latest[n]
    # Interpolate to the actual scan timestamp, retry after the next odom callback.
    tf=lookup(od.header.frame_id,m.header.frame_id,stamp)
    if tf is None: return
    ox,oy=origin[n]
    shift=(i*7-3.5-ox,-oy)
    now=node.get_clock().now().to_msg()
    t=copy.deepcopy(tf)
    t.header.frame_id="inspection_layout"
    t.header.stamp=now
    t.child_frame_id="inspection/"+n+"/laser"
    t.transform.translation.x+=shift[0]
    t.transform.translation.y+=shift[1]
    broadcaster.sendTransform(t)
    msg=copy.copy(m)
    msg.header=copy.deepcopy(m.header)
    msg.header.frame_id=t.child_frame_id
    msg.header.stamp=now
    # This diagnostic copy represents one sweep at its acquisition pose.
    msg.time_increment=0.0
    scan_pubs[n].publish(msg)
    objs=[]
    for kind in (Marker.ARROW,Marker.TEXT_VIEW_FACING):
        obj=Marker()
        obj.header=t.header
        obj.id=i*10+kind
        obj.type=kind
        obj.action=Marker.ADD
        obj.pose=copy.deepcopy(od.pose.pose)
        obj.pose.position.x+=shift[0]
        obj.pose.position.y+=shift[1]
        obj.scale.x,obj.scale.y,obj.scale.z=(.45,.14,.14) if kind==Marker.ARROW else (.1,.1,.28)
        obj.color.r,obj.color.g,obj.color.b,obj.color.a=(.15,.87,1.,1.) if i==0 else (1.,.64,.19,1.)
        if kind==Marker.TEXT_VIEW_FACING:
            obj.pose.position.y+=.7
            obj.text=n+" / own odom"
        obj.lifetime=Duration(seconds=2).to_msg()
        objs.append(obj)
    markers.publish(MarkerArray(markers=objs))
    last_draw[n]=stamp.nanoseconds
    state[n]["displayed_scans"]+=1

def report():
    for n in names:
        s=state[n]
        if "laser_frame" not in s or "base_frame" not in s: continue
        for tag,target,source in [("odom_to_base",s["odom_frame"],s["base_frame"]),
                                 ("base_to_scan",s["base_frame"],s["laser_frame"]),
                                 ("map_to_odom","map",s["odom_frame"]),
                                 ("map_to_base","map",s["base_frame"]),
                                 ("map_at_scan_time","map",s["laser_frame"])]:
            tf=lookup(target,source,Time.from_msg(original_scan[n].header.stamp) if tag=="map_at_scan_time" else None)
            s[tag]=tf is not None
            if tag=="map_to_base" and tf:
                s["map_xy_m"]=[tf.transform.translation.x,tf.transform.translation.y]
                s["map_tf_age_s"]=(node.get_clock().now().nanoseconds-Time.from_msg(tf.header.stamp).nanoseconds)/1e9
        s["rviz_scan_subscribers"]=[x.node_name for x in node.get_subscriptions_info_by_topic("/inspection/"+n+"/scan")]
    report={"sample_s":round(time.monotonic()-start,1),"robots":state,"map_messages":maps,
            "map_topic_types":[t for t,types in node.get_topic_names_and_types() if "nav_msgs/msg/OccupancyGrid" in types]}
    temp=Path("/view/latest.tmp")
    temp.write_text(json.dumps(report,indent=2))
    temp.replace("/view/latest.json")
deadline=0
while rclpy.ok():
    rclpy.spin_once(node,timeout_sec=.05)
    for i,n in enumerate(names): draw(i,n)
    if time.monotonic()>=deadline:
        report()
        deadline=time.monotonic()+3
