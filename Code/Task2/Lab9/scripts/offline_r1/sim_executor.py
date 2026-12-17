"""Execute candidate releases exclusively against the isolated Gazebo models."""
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path as NavPath
from rclpy.time import Time

from door_policy import (ARRIVAL_RADIUS, TURN_ENABLE_Y, check_door_pose, doorway_leg,
                         should_brake, straight_continuation, tracking_segment)
from run_once import DOOR, MOUNTS, NAMES, PLAN, Run, yaw


class Simulation(Run):
    def __init__(self,out):
        super().__init__(out)
        self.braking = False
        self.arrivals = []
        self.entry_observation = {}
        self.min_entry_gap = None
        self.deadline = time.monotonic()+600
        self.aligner=None
        self.staging=False
        if os.environ.get("R1_CASE") in ("entry-align","full-align"):
            from align_entry import EntryAlignment
            self.aligner=EntryAlignment(self)

    def sample(self):
        sep=super().sample()
        if self.aligner or os.environ.get("R1_CASE")=="entry-sweep":
            x,y,h=self.pose["A"]
            gap=self.clears["A"][1]
            inside=.66<x<1.17 and 1.807<y<2.42
            if self.staging and y>=1.800:
                raise RuntimeError("Alignment reached the staging boundary")
            if inside:
                self.min_entry_gap=gap if self.min_entry_gap is None else min(gap,self.min_entry_gap)
            self.entry_observation=dict(x=x,y=y,yaw_deg=math.degrees(h),padded_gap_m=gap,
                inside=inside,release=self.stage["index"] if self.stage else None,active=self.active)
        if time.monotonic()>self.deadline: raise RuntimeError("Simulation timeout")
        if self.active:
            k=self.active
            x,y,h=self.pose[k]
            check_door_pose(x,y,h,DOOR["axis_lane_x_m"],DOOR["side_limits_m"],self.clears[k][1])
            if self.stage["index"]==PLAN["exit_turn_release"] and y>TURN_ENABLE_Y:
                raise RuntimeError("Exit turn has insufficient setback")
            within_continuation = self.continuation and math.dist((x,y),self.stage["end"])<=.025
            if should_brake(self.stage,(x,y)) or within_continuation:
                self.active=None
                self.braking=True
        return sep

    def ready(self):
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.03)
            if all(k in self.odom and k in self.scan and self.goals[k].server_is_ready()
                   and self.buffer.can_transform("map",n+"/base_footprint",Time())
                   and self.buffer.can_transform(n+"/base_footprint",n+"/base_scan",Time())
                   for k,n in NAMES.items()):
                break
        for k,n in NAMES.items():
            t=self.buffer.lookup_transform(n+"/base_footprint",n+"/base_scan",Time()).transform
            MOUNTS[n]["mount"]=[t.translation.x,t.translation.y,yaw(t.rotation)]
            if not self.pubs[k].get_subscription_count(): raise RuntimeError("No simulated base")
        self.tick()
        if self.aligner:
            self.aligner.localise_at_rest()
        for k in NAMES:
            if math.dist(self.pose[k][:2],PLAN["starts"][k])>.025: raise RuntimeError("Wrong Gazebo start")

    def send(self,k,row):
        path=NavPath()
        path.header.frame_id="map"
        path.header.stamp=self.get_clock().now().to_msg()
        start,target=tracking_segment(row,DOOR["axis_lane_x_m"],self.pose[k][0])
        if self.continuation:
            target=self.continuation
        heading=math.atan2(target[1]-start[1],target[0]-start[0])
        for x,y in np.linspace(start,target,20):
            p=PoseStamped()
            p.header=path.header
            p.pose.position.x,p.pose.position.y=float(x),float(y)
            p.pose.orientation.w=math.cos(heading/2)
            p.pose.orientation.z=math.sin(heading/2)
            path.poses.append(p)
        g=FollowPath.Goal()
        g.path,g.controller_id,g.goal_checker_id=path,"FollowPath","goal_checker"
        self.released=time.monotonic()
        future=self.goals[k].send_goal_async(g)
        while not future.done():
            self.tick()
            if time.monotonic()-self.released>4: raise RuntimeError("Goal ACK timeout")
        self.goal_handle=future.result()
        if not self.goal_handle.accepted: raise RuntimeError("Rejected path")

    def run_plan(self):
        self.ready()
        for row in PLAN["releases"]:
            k=row["move"]
            self.stage=row
            self.parked=self.pose[row["hold"]][:2]
            if self.aligner:
                self.aligner.check_111_approach(row)
            if math.dist(self.pose[k][:2],row["start"])>.038: raise RuntimeError("Start mismatch")
            self.braking=False
            self.active=None
            self.continuation=None if doorway_leg(row) else straight_continuation(row,PLAN["releases"])
            if self.aligner and row["index"]==35:
                self.staging=True
                try:
                    self.aligner.align()
                finally:
                    self.staging=False
            self.send(k,row)
            self.active=k
            result=self.goal_handle.get_result_async()
            cancel_time=None
            print("release",row["index"],k,flush=True)
            while not result.done():
                self.tick(enable=True)
                if self.braking and cancel_time is None:
                    self.zero()
                    self.goal_handle.cancel_goal_async()
                    cancel_time=time.monotonic()
                if cancel_time is not None and time.monotonic()-cancel_time>2: raise RuntimeError("Cancel timeout")
                if time.monotonic()-self.released>40: raise RuntimeError("Release timeout")
            self.zero()
            self.active=None
            status=result.result().status
            if status!=GoalStatus.STATUS_SUCCEEDED and not (self.braking and status==GoalStatus.STATUS_CANCELED):
                raise RuntimeError(f"FollowPath result {status}")
            self.goal_handle=None
            start=time.monotonic()
            still=None
            while still is None or time.monotonic()-still<.35:
                self.tick()
                if all(abs(o.twist.twist.linear.x)<.012 and abs(o.twist.twist.angular.z)<.055 for o,_ in self.odom.values()):
                    if still is None: still=time.monotonic()
                else: still=None
                if time.monotonic()-start>3: raise RuntimeError("Robot did not settle")
            error=math.dist(self.pose[k][:2],row["end"])
            if error>ARRIVAL_RADIUS: raise RuntimeError(f"Stopped error {error:.4f}")
            self.completed=row["index"]
            self.arrivals.append(dict(release=self.completed,stopped_xy=self.pose[k][:2],error_m=error,
                                      braked_at_waypoint=self.braking,action_status=status))


def main(simulation_type=Simulation):
    if ({p.name for p in Path("/sys/class/net").iterdir()}!={"lo"} or os.environ.get("ROS_DOMAIN_ID")!="203"
            or set(NAMES.values())!={"tb_lab8_a","tb_lab8_b"}):
        raise SystemExit("Requires network-isolated simulation models")
    rclpy.init()
    out=Path("/out")
    node=simulation_type(out)
    failure=None
    try:
        node.run_plan()
    except Exception as exc:
        failure=repr(exc)
        raise
    finally:
        node.active=None
        node.zero()
        if node.goal_handle: node.goal_handle.cancel_goal_async()
        for _ in range(15):
            rclpy.spin_once(node,timeout_sec=.012)
            node.zero()
            time.sleep(.02)
        (out/"result.json").write_text(json.dumps(dict(failure=failure,arrivals=node.arrivals,
            min_estimated_centres_m=node.minimum,final_estimated=node.pose,
            last_entry_observation=node.entry_observation,min_entry_gap_m=node.min_entry_gap),indent=2))
        node.record.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    main()
