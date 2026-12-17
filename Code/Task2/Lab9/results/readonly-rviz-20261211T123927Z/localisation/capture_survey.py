import json,time,math
from pathlib import Path
import rclpy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener,TransformException
rclpy.init()
node=rclpy.create_node("cbs_static_survey")
buf=Buffer();listener=TransformListener(buf,node)
data={n:{"frames":[],"motion":[],"extrinsic":None} for n in ("tb_111","tb_116")}
def scan(n,m):
    a=data[n]
    a["frames"].append(dict(t=Time.from_msg(m.header.stamp).nanoseconds,
        angle=m.angle_min,inc=m.angle_increment,r=[float(x) if math.isfinite(x) and m.range_min<=x<m.range_max else None for x in m.ranges]))
    try:
        tr=buf.lookup_transform(n+"/base_footprint",m.header.frame_id,Time()).transform
        q=tr.rotation
        a["extrinsic"]=[tr.translation.x,tr.translation.y,q.x,q.y,q.z,q.w]
    except TransformException: pass
for n in data:
    node.create_subscription(LaserScan,"/"+n+"/scan",lambda m,n=n:scan(n,m),qos_profile_sensor_data)
    node.create_subscription(Odometry,"/"+n+"/odom",lambda m,n=n:data[n]["motion"].append([m.twist.twist.linear.x,m.twist.twist.angular.z]),qos_profile_sensor_data)
end=time.monotonic()+10
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
Path("localisation/cbs-survey.json").write_text(json.dumps(data))
for n,v in data.items():print(n,len(v["frames"]),v["extrinsic"],len(v["motion"]))
