"""Doorway staging in the network-isolated Nav2 simulation, before release 35."""
import json
import math
import time

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from run_once import DOOR, MOUNTS, NAMES, PLAN


def scan_fit(points, pose):
    """Fit bounded pose corrections to mapped axis-aligned wall segments."""
    walls=np.asarray(PLAN["walls"])
    x0,y0,x1,y1=walls.T
    fixed=np.concatenate([x0,x1,y0,y1])
    lo=np.concatenate([y0,y0,x0,x0])
    hi=np.concatenate([y1,y1,x1,x1])
    vertical=np.arange(len(fixed))<2*len(walls)
    state=np.array(pose)
    for _ in range(12):
        x,y,h=state
        c,s=math.cos(h),math.sin(h)
        u=points[:,0]*c-points[:,1]*s
        v=points[:,0]*s+points[:,1]*c
        along=np.where(vertical,(y+v)[:,None],(x+u)[:,None])
        residual=np.where(vertical,(x+u)[:,None],(y+v)[:,None])-fixed
        cost=np.where((along>lo+.012)&(along<hi-.012),abs(residual),np.inf)
        idx=cost.argmin(axis=1)
        d=residual[np.arange(len(u)),idx]
        ok=cost.min(axis=1)<.055
        norm_x=vertical[idx]
        if min(sum(ok&norm_x),sum(ok&~norm_x))<60:
            raise RuntimeError("Insufficient wall observations for static localisation")
        jac=np.stack((norm_x,~norm_x,np.where(norm_x,-v,u)),axis=1)[ok]
        weights=np.sqrt(np.minimum(1,.009/np.maximum(abs(d[ok]),1e-6)))
        step=np.linalg.lstsq(jac*weights[:,None],-d[ok]*weights,rcond=None)[0]
        state+=step
        if np.linalg.norm(step)<.00005: break
    if (np.linalg.norm(state[:2]-pose[:2])>.041 or abs(state[2]-pose[2])>math.radians(9)
            or np.median(abs(d[ok]))>.015 or np.mean(ok)<.60):
        raise RuntimeError("Uncertain static scan fit")
    return state.tolist()


class EntryAlignment:
    def __init__(self,node):
        self.node=node
        self.request=node.create_publisher(Twist,"/"+NAMES["A"]+"/cmd_vel_nav",1)
        self.seeds={r:node.create_publisher(PoseWithCovarianceStamped,"/"+n+"/initialpose",10)
                    for r,n in NAMES.items()}
        self.b_distance=0.
        self.b_reference_yaw=None
        self.events=[]

    def log(self,event,robot="A",**extra):
        self.events.append(dict(event=event,sim_ns=self.node.get_clock().now().nanoseconds,
                                robot=robot,pose=self.node.pose[robot],**extra))
        (self.node.out/"alignment.json").write_text(json.dumps(self.events,indent=2))

    def localise_at_rest(self,robot="A"):
        node=self.node
        points=[]
        previous=None
        deadline=time.monotonic()+5
        dx,dy,dh=MOUNTS[NAMES[robot]]["mount"]
        while len(points)<10:
            self.static_tick()
            scan=node.scan[robot][0]
            stamp=(scan.header.stamp.sec,scan.header.stamp.nanosec)
            if time.monotonic()>deadline: raise RuntimeError("Missing static scan frames")
            if previous==stamp: continue
            previous=stamp
            r=np.asarray(scan.ranges)
            use=np.flatnonzero(np.isfinite(r)&(r>=scan.range_min)&(r<scan.range_max))[::2]
            a=scan.angle_min+use*scan.angle_increment+dh
            points.append(np.column_stack((dx+r[use]*np.cos(a),dy+r[use]*np.sin(a))))
        fit=scan_fit(np.vstack(points),node.pose[robot])
        self.log("static lidar fit",robot,fit=fit)
        p=PoseWithCovarianceStamped()
        p.header.frame_id="map"
        p.header.stamp=node.get_clock().now().to_msg()
        p.pose.pose.position.x,p.pose.pose.position.y=fit[:2]
        p.pose.pose.orientation.z=math.sin(fit[2]/2)
        p.pose.pose.orientation.w=math.cos(fit[2]/2)
        p.pose.covariance[0]=p.pose.covariance[7]=.0015**2
        p.pose.covariance[35]=math.radians(.4)**2
        self.seeds[robot].publish(p)
        end=time.monotonic()+1.5
        while time.monotonic()<end: self.static_tick()
        self.log("AMCL after static fit",robot)

    def static_tick(self):
        """Only a stationary scanner may wait for a fresh stream with zero leases."""
        node=self.node
        if node.active is not None or node.goal_handle is not None:
            raise RuntimeError("Static localisation requested with an active motion lease")
        deadline=time.monotonic()+3
        fresh_since=None
        waiting=False
        while time.monotonic()<deadline:
            try:
                node.tick()
            except RuntimeError as exc:
                if not str(exc).startswith("Stale input for "): raise
                self.request.publish(Twist())
                node.zero()
                if not waiting: self.log("waiting stopped for fresh sensors")
                waiting=True
                fresh_since=None
                continue
            if not waiting: return
            if any(abs(o.twist.twist.linear.x)>=.012 or abs(o.twist.twist.angular.z)>=.055 for o,_ in node.odom.values()):
                raise RuntimeError("Unexpected motion while waiting for fresh sensors")
            if fresh_since is None: fresh_since=time.monotonic()
            if time.monotonic()-fresh_since>=.35:
                self.log("fresh sensors and standstill confirmed")
                return
        raise RuntimeError("Sensors unavailable at stationary alignment")

    def check_111_approach(self,row):
        """Refresh 111's AMCL at stops along the eastward aisle and R8 approach."""
        if row["move"]!="B": return
        yaw=self.node.pose["B"][2]
        if self.b_reference_yaw is None: self.b_reference_yaw=yaw
        turned=abs(math.remainder(yaw-self.b_reference_yaw,2*math.pi))
        if row["start"][0]>=1.18 and (self.b_distance>=.45 or turned>math.pi/4):
            self.localise_at_rest("B")
            self.b_reference_yaw=self.node.pose["B"][2]
            self.b_distance=0.
        self.b_distance+=math.dist(row["start"],row["end"])

    def settle(self):
        node=self.node
        node.active=None
        self.request.publish(Twist())
        node.zero()
        deadline=time.monotonic()+3
        since=None
        while since is None or time.monotonic()-since<.35:
            node.tick()
            if time.monotonic()>deadline: raise RuntimeError("Alignment stop not confirmed")
            if all(abs(o.twist.twist.linear.x)<.012 and abs(o.twist.twist.angular.z)<.055 for o,_ in node.odom.values()):
                if since is None: since=time.monotonic()
            else: since=None

    def motion(self, target_heading, direction=0):
        node=self.node
        lane=DOOR["axis_lane_x_m"]
        node.released=time.monotonic()
        node.active="A"
        deadline=node.released+55
        turn_reference=node.pose["A"]
        try:
            while True:
                x,y,h=node.pose["A"]
                if y>=1.800 or time.monotonic()>deadline:
                    raise RuntimeError("Alignment outside its staging bounds or timed out")
                angle=math.remainder(target_heading-h,2*math.pi)
                cmd=Twist()
                if direction:
                    dist=(lane-x)*direction
                    if dist<=.003: break
                    if abs(angle)>math.radians(8): raise RuntimeError("Lateral tracking angle lost")
                    cmd.linear.x=min(.018,max(.005,1.0*dist))
                elif abs(angle)<=math.radians(1.4): break
                elif (abs(math.remainder(h-turn_reference[2],2*math.pi))>math.radians(28)
                      or math.dist((x,y),turn_reference[:2])>.006):
                    # During an in-place turn the base centre is stationary.
                    # Stop and reconcile AMCL with the walls before drift can
                    # consume the original route or doorway margin.
                    self.settle()
                    self.localise_at_rest()
                    turn_reference=node.pose["A"]
                    node.released=time.monotonic()
                    node.active="A"
                    continue
                cmd.angular.z=float(np.clip(1.6*angle,-.19,.19))
                self.request.publish(cmd)
                node.tick(enable=True)
        finally:
            self.settle()

    def align(self):
        node=self.node
        lane=DOOR["axis_lane_x_m"]
        self.log("before staging")
        for _ in range(3):
            x,y,h=node.pose["A"]
            if abs(lane-x)>.008:
                direction=1 if lane>x else -1
                heading=0 if direction==1 else math.pi
                self.motion(heading)
                # A long turn can shift map->odom. Update the stopped AMCL
                # estimate before translating, then verify again facing north.
                self.localise_at_rest()
                self.motion(heading,direction)
            self.motion(math.pi/2)
            self.localise_at_rest()
            x,y,h=node.pose["A"]
            if abs(lane-x)<=.010 and y<1.800 and abs(math.remainder(h-math.pi/2,2*math.pi))<=math.radians(4):
                self.log("aligned and stopped")
                return
        raise RuntimeError("Automatic centring did not converge")
