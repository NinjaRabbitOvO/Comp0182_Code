"""One physical run. Release only the active robot's collision-checked command."""
import csv
import json
import math
import os
from pathlib import Path
import signal
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException

HERE=Path(__file__).resolve().parent
PLAN=json.loads((HERE/"plan.json").read_text())
DOOR=json.loads((HERE/"doorway.json").read_text())
MOUNTS=json.loads((HERE.parent/"localisation/initialization.json").read_text())
NAMES=PLAN["robot_ids"]

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y))

class Run(Node):
    def __init__(self, out):
        super().__init__("physical_serial_swap")
        self.out=out
        self.buffer=Buffer()
        self.listener=TransformListener(self.buffer,self)
        self.scan,self.odom,self.checked={},{},{}
        self.active=None
        self.pose={}
        self.clears={}
        self.stop_requested=False
        self.completed=0
        self.goal_handle=None
        self.goals={}
        self.pubs={}
        self.stage=None
        self.arrived_straight=False
        self.parked=None
        self.minimum=math.inf
        self.min_door={}
        self.sent=False
        self.samples=0
        self.record=open(out/"trajectory.csv","w",buffering=1)
        self.writer=csv.writer(self.record)
        self.writer.writerow("time_s,release,enabled,robot,x,y,yaw_rad,linear_mps,angular_radps,peer_m,R1_model_scan_gap_m,R1_padded_scan_gap_m,command_v,command_w".split(","))
        pending={}
        for k,n in NAMES.items():
            self.goals[k]=ActionClient(self,FollowPath,f"/{n}/follow_path")
            self.pubs[k]=self.create_publisher(Twist,f"/{n}/cmd_vel",1)
            for typ,topic,store in [(LaserScan,"scan",self.scan),(Odometry,"odom",self.odom),(Twist,"collision_checked",self.checked)]:
                self.create_subscription(typ,f"/{n}/{topic}",lambda m,key=k,d=store:d.update({key:(m,time.monotonic())}),
                                         qos_profile_sensor_data)

    def zero(self):
        for p in self.pubs.values(): p.publish(Twist())

    def sample(self):
        now=time.monotonic()
        rosnow=self.get_clock().now().nanoseconds*1e-9
        for k,n in NAMES.items():
            s,ts=self.scan[k]
            o,to=self.odom[k]
            if s.header.frame_id!=n+"/base_scan" or o.child_frame_id!=n+"/base_footprint":
                raise RuntimeError("Unexpected robot frame for "+n)
            for data,received in ((s,ts),(o,to)):
                age=rosnow-(data.header.stamp.sec+data.header.stamp.nanosec*1e-9)
                if not -.2<age<.55 or now-received>.45: raise RuntimeError("Stale input for "+n)
            tr=self.buffer.lookup_transform("map",n+"/base_footprint",Time())
            tf_age=rosnow-(tr.header.stamp.sec+tr.header.stamp.nanosec*1e-9)
            if not -1.1<tf_age<.45: raise RuntimeError("Stale map TF for "+n)
            t=tr.transform
            x,y,h=t.translation.x,t.translation.y,yaw(t.rotation)
            self.pose[k]=(x,y,h)
            ranges=np.asarray(s.ranges)
            valid=np.isfinite(ranges)&(ranges>=s.range_min)&(ranges<s.range_max)
            if valid.sum()<30: raise RuntimeError("Insufficient lidar returns for "+n)
            dx,dy,dh=MOUNTS[n]["mount"]
            a=s.angle_min+np.flatnonzero(valid)*s.angle_increment+dh
            bx=dx+ranges[valid]*np.cos(a)
            by=dy+ranges[valid]*np.sin(a)
            if not np.isfinite([x,y,h]).all(): raise RuntimeError("Invalid pose")
            self.clears[k]=[float(np.hypot(np.maximum(abs(bx)-half,0),np.maximum(abs(by)-half,0)).min()) for half in (.13,.15)]
        separation=math.dist(self.pose["A"][:2],self.pose["B"][:2])
        self.minimum=min(self.minimum,separation)
        if separation<PLAN["guard_m"]+.01: raise RuntimeError("Pair clearance lost")
        return separation

    def tick(self,enable=False):
        # Drain inputs and action feedback before every short command lease.
        end=time.monotonic()+.045
        while time.monotonic()<end: rclpy.spin_once(self,timeout_sec=.005)
        if self.stop_requested or (HERE/"STOP").exists(): raise RuntimeError("Operator stop")
        if not (self.out/"bag.pid").exists() or not Path("/proc/"+(self.out/"bag.pid").read_text().strip()).is_dir():
            raise RuntimeError("Recorder unavailable")
        sep=self.sample()
        pending={}
        for k,n in NAMES.items():
            x,y,h=self.pose[k]
            in_door=.66<x<1.17 and 1.807<y<2.42
            v=w=0.
            if self.stage and k==self.stage["hold"]:
                if math.dist((x,y),self.parked)>.025 or abs(self.odom[k][0].twist.twist.linear.x)>.022:
                    raise RuntimeError(n+" moved while holding")
            if k==self.active and enable:
                a,b=np.array(self.stage["start"]),np.array(self.stage["end"])
                line=b-a
                u=np.clip(np.dot(np.array([x,y])-a,line)/np.dot(line,line),0,1)
                if np.linalg.norm(np.array([x,y])-a-u*line)>.046: raise RuntimeError(n+" beyond route tolerance")
                m,tm=self.checked.get(k,(Twist(),0))
                if tm>=self.released and time.monotonic()-tm<.18:
                    v,w=m.linear.x,m.angular.z
                if not (math.isfinite(v) and math.isfinite(w) and -.0001<=v<=.0401 and abs(w)<=.221):
                    raise RuntimeError(n+" command exceeds low-speed limits")
                if self.clears[k][1]<.008: raise RuntimeError(n+" laser clearance exhausted")
                if in_door:
                    tilt=abs(math.remainder(h-math.pi/2,math.pi))
                    extent=.15*(math.cos(math.radians(14))+math.sin(math.radians(14)))
                    if min(x-max(.70,DOOR["side_limits_m"][0]), min(1.15,DOOR["side_limits_m"][1])-x)<extent+.008: raise RuntimeError(n+" insufficient R1 side clearance")
                    if tilt>math.radians(14) or abs(x-DOOR["axis_lane_x_m"])>.03:
                        raise RuntimeError(n+" misaligned at R1")
                    # End command forwarding inside the configured 2 cm goal
                    # tolerance. The caller verifies cancellation and a stopped base.
                    if math.dist((x,y),b)<=.018:
                        self.arrived_straight=True
                        v=w=0.
                    if abs(w)>.035 and v<.005: raise RuntimeError(n+" turning in place at R1")
                if abs(v)>1e-6 or abs(w)>1e-6: self.sent=True
            cmd=Twist();cmd.linear.x=v;cmd.angular.z=w
            pending[k]=cmd
            if in_door:
                prev=self.min_door.get(n,[math.inf,math.inf])
                self.min_door[n]=[min(p,c) for p,c in zip(prev,self.clears[k])]
            twist=self.odom[k][0].twist.twist
            self.writer.writerow([time.time(),self.stage["index"] if self.stage else 0,self.active or "",n,x,y,h,twist.linear.x,twist.angular.z,sep,
                                  *(self.clears[k] if in_door else ["",""]),v,w])
        for k,cmd in pending.items(): self.pubs[k].publish(cmd)
        self.samples+=1

    def run(self,check_only=False):
        for _ in range(600):
            rclpy.spin_once(self,timeout_sec=.01)
            if all(k in self.scan and k in self.odom and self.goals[k].server_is_ready() and
                   self.buffer.can_transform("map",n+"/base_footprint",Time()) and self.pubs[k].get_subscription_count()
                   for k,n in NAMES.items()): break
        for k,n in NAMES.items():
            pubs=self.get_publishers_info_by_topic("/"+n+"/cmd_vel")
            receivers=self.get_subscriptions_info_by_topic("/"+n+"/cmd_vel")
            if len(pubs)!=1 or pubs[0].node_name!=self.get_name() or not any(r.node_name=="swap_velocity_sender" for r in receivers):
                raise RuntimeError("Unexpected hardware command graph for "+n+": "+repr([(r.node_name) for r in receivers]))
            if not self.goals[k].server_is_ready(): raise RuntimeError("No FollowPath for "+n)
        for _ in range(14): self.tick()
        for k in NAMES:
            if math.dist(self.pose[k][:2],PLAN["starts"][k])>.025: raise RuntimeError("Start changed")
        if any(r["move"]!="B" for r in PLAN["releases"]) or math.dist(self.pose["A"][:2],PLAN["goals"]["A"])>.035: raise RuntimeError("116 must remain stopped at its verified goal")
        print("Departure verified",self.pose,flush=True)
        if check_only: return
        for r in PLAN["releases"]:
            self.stage=r
            self.arrived_straight=False
            k=self.active=r["move"]
            self.parked=self.pose[r["hold"]][:2]
            if math.dist(self.pose[k][:2],r["start"])>.038: raise RuntimeError("Release start mismatch")
            # Keep each path tangent to its verified segment, including at R1.
            a,b=np.array(r["start"]),np.array(r["end"])
            h=math.atan2(*(b-a)[::-1])
            path=NavPath();path.header.frame_id="map";path.header.stamp=self.get_clock().now().to_msg()
            for pt in np.linspace(a,b,12):
                pose=PoseStamped();pose.header=path.header
                pose.pose.position.x,pose.pose.position.y=map(float,pt)
                pose.pose.orientation.w=math.cos(h/2);pose.pose.orientation.z=math.sin(h/2)
                path.poses.append(pose)
            goal=FollowPath.Goal();goal.path=path;goal.controller_id="FollowPath";goal.goal_checker_id="goal_checker"
            self.released=time.monotonic()
            accept=self.goals[k].send_goal_async(goal)
            while not accept.done():
                self.tick()
                if time.monotonic()-self.released>4: raise RuntimeError("Action acknowledgement timeout")
            self.goal_handle=accept.result()
            if not self.goal_handle.accepted: raise RuntimeError("FollowPath rejected")
            done=self.goal_handle.get_result_async()
            print("Release",r["index"],NAMES[k],r["end"],flush=True)
            while not done.done():
                self.tick(enable=True)
                if self.arrived_straight:
                    self.zero()
                    self.handle_straight_arrival(done)
                    break
                if time.monotonic()-self.released>40: raise RuntimeError("Release timed out")
            self.active=None
            self.zero()
            allowed=[GoalStatus.STATUS_SUCCEEDED]
            if self.arrived_straight: allowed.append(GoalStatus.STATUS_CANCELED)
            if done.result().status not in allowed: raise RuntimeError("FollowPath failed")
            self.goal_handle=None
            still_since=None
            settle_start=time.monotonic()
            while still_since is None or time.monotonic()-still_since<.35:
                self.tick()
                if all(abs(self.odom[z][0].twist.twist.linear.x)<.012 and abs(self.odom[z][0].twist.twist.angular.z)<.055 for z in NAMES):
                    if still_since is None: still_since=time.monotonic()
                else: still_since=None
                if time.monotonic()-settle_start>3: raise RuntimeError("Stop not confirmed")
            if math.dist(self.pose[k][:2],b)>.035: raise RuntimeError("Arrival not confirmed")
            self.completed=r["index"]

    def handle_straight_arrival(self,done):
        self.goal_handle.cancel_goal_async()
        end=time.monotonic()+2
        while not done.done():
            self.tick(enable=False)
            if time.monotonic()>end: raise RuntimeError("No terminal acknowledgement at R1")

def main():
    import sys
    if os.environ.get("ROS_DOMAIN_ID")!="184": raise RuntimeError("Wrong control domain")
    out=Path(sys.argv[1])
    rclpy.init()
    node=Run(out)
    def stop(*_): node.stop_requested=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    error=None
    try: node.run(check_only="--check" in sys.argv)
    except Exception as exc: error=f"{type(exc).__name__}: {exc}"; print(error,flush=True)
    finally:
        node.active=None
        if node.goal_handle and node.goal_handle.accepted: node.goal_handle.cancel_goal_async()
        for _ in range(20):
            node.zero();rclpy.spin_once(node,timeout_sec=.01);time.sleep(.035)
        try: node.sample()
        except Exception: pass
        summary=dict(error=error,completed_releases=node.completed,issued_motion=node.sent,
                     min_center_m=node.minimum if math.isfinite(node.minimum) else None,
                     R1_laser_to_model_and_padded_m=node.min_door,recorded_cycles=node.samples,last_pose=node.pose,
                     endpoint_errors_m={k:math.dist(p[:2],PLAN["goals"][k]) for k,p in node.pose.items()})
        (out/"summary.json").write_text(json.dumps(summary,indent=2));print(summary,flush=True)
        node.record.close();node.destroy_node();rclpy.shutdown()
    if error: raise SystemExit(1)
if __name__=="__main__": main()
