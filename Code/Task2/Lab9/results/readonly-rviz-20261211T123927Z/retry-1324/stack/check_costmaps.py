"""Check fresh, nonempty live local costmaps on both control-side controllers."""
import json
import time
from pathlib import Path
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
rclpy.init()
node=rclpy.create_node("predeparture_costmap_check")
result={}
def read(n,m):
    age=(node.get_clock().now().nanoseconds-(m.header.stamp.sec*10**9+m.header.stamp.nanosec))/1e9
    occupied=sum(x>=99 for x in m.data)
    if -.2<age<1.5 and occupied and m.header.frame_id==n+"/odom":
        result[n]=dict(age_s=age,occupied_cells=occupied,free_cells=sum(x==0 for x in m.data))
for n in ("tb_111","tb_116"):
    node.create_subscription(OccupancyGrid,"/"+n+"/local_costmap/costmap",lambda m,n=n:read(n,m),
                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
end=time.monotonic()+8
while len(result)<2 and time.monotonic()<end: rclpy.spin_once(node,timeout_sec=.2)
print(result,flush=True)
Path("/view/retry-1324/stack/costmap-check.json").write_text(json.dumps(result,indent=2))
node.destroy_node();rclpy.shutdown()
if len(result)!=2: raise SystemExit(1)
