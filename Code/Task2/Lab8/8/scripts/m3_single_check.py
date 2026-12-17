"""M3 SIM one-robot check: FollowPath from S1/A1 to B1, then read fresh camera frames."""
import json
import math
import time
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener, TransformException
from dispatch import NavigationSession
from aruco_reader import detect_markers
from scripts.field_swap_plan import wall_distance
from scripts.schedule_io import footprint_radius

out = Path("/out")
rclpy.init()
node = rclpy.create_node("m3_b1_check",parameter_overrides=[Parameter("use_sim_time",value=True)])
tf = Buffer()
listener = TransformListener(tf,node)
client = ActionClient(node,FollowPath,"/tb_lab8_a/follow_path")
frames, odom = [], []
def latest(seq,msg):
    seq[:] = [msg]
node.create_subscription(Image,"/tb_lab8_a/camera/image_raw",lambda m:latest(frames,m),qos_profile_sensor_data)
node.create_subscription(Odometry,"/tb_lab8_a/odom",lambda m:latest(odom,m),qos_profile_sensor_data)
def stamp(msg):
    return Time.from_msg(msg.header.stamp).nanoseconds
def pose():
    try:
        t=tf.lookup_transform("map","tb_lab8_a/base_footprint",Time())
    except TransformException:
        return None
    if abs(stamp(t)-node.get_clock().now().nanoseconds)>1e9:
        return None
    p=t.transform.translation
    return p.x,p.y
def wait(test,seconds,label):
    until=time.monotonic()+seconds
    while time.monotonic()<until:
        rclpy.spin_once(node, timeout_sec=.05)
        if test():
            return
    raise RuntimeError("Timeout: "+label)
try:
    wait(lambda: pose() and frames and odom and client.server_is_ready(),90,"camera, TF, odometry and navigation")
    initial=pose()
    assert math.dist(initial,(2.275,.690))<.055
    # Same checked passages as the diagonal route. B1 faces the board on the north wall.
    route=[initial,(2.275,1.23),(.925,1.23),(.925,2.38)]
    geometry=json.loads(Path("maps/field-320x300/geometry.json").read_text())
    walls=[wall["bounds_m"] for wall in geometry["walls"]]
    assert all(wall_distance(a,b,walls)>=footprint_radius() for a,b in zip(route,route[1:]))
    begin=node.get_clock().now().nanoseconds
    for goal in route[1:]:
        req=FollowPath.Goal()
        req.path=NavigationSession.path(node,[pose(),goal])
        req.controller_id="FollowPath"
        req.goal_checker_id="field_final_goal_checker" if goal==route[-1] else "goal_checker"
        future=client.send_goal_async(req)
        wait(future.done,10,"action acceptance")
        handle=future.result()
        if not handle.accepted: raise RuntimeError("FollowPath rejected")
        response=handle.get_result_async()
        wait(response.done,180,"FollowPath completion")
        if response.result().status!=4: raise RuntimeError("Unsuccessful FollowPath")
        print("Reached",goal,flush=True)
    def stopped():
        p=pose()
        v=odom[0].twist.twist
        return (p and math.dist(p,route[-1])<=.055 and
                abs(node.get_clock().now().nanoseconds-stamp(odom[0]))<.25e9 and
                math.hypot(v.linear.x,v.linear.y)<.01 and abs(v.angular.z)<.08)
    wait(stopped,12,"stopped at B1")
    arrived=node.get_clock().now().nanoseconds
    observations=[]
    bridge=CvBridge()
    last=[arrived]
    def read():
        msg=frames[0]
        ts=stamp(msg)
        if ts<=last[0] or abs(node.get_clock().now().nanoseconds-ts)>1e9:
            return False
        last[0]=ts
        image=bridge.imgmsg_to_cv2(msg,"bgr8")
        ids,corners=detect_markers(image,"DICT_4X4_50")
        if not stopped() or len(ids)!=1:
            observations.clear()
            return False
        if observations and observations[-1]["id"]!=ids[0]:
            observations.clear()
        observations.append(dict(id=ids[0],stamp_ns=ts))
        if len(observations)<3: return False
        import numpy as np
        cv2.aruco.drawDetectedMarkers(image,corners,np.array(ids).reshape(-1,1))
        cv2.imwrite(str(out/"b1-reading.png"),image)
        return True
    wait(read,30,"three fresh B1 marker readings")
    result=dict(start=initial, b1=route[-1], amcl_end=pose(), arrival_error_m=math.dist(pose(),route[-1]),
                navigation_sim_s=(arrived-begin)/1e9, observations=observations,
                expected_sim_id=7, verified=observations[-1]["id"]==7)
    (out/"marker-check.json").write_text(json.dumps(result,indent=2))
    assert result["verified"]
finally:
    node.destroy_node()
    rclpy.shutdown()
