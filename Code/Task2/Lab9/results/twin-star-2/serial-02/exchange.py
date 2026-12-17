"""Twin Star 2, Gazebo only. One batch per CBS step, or two serial batches."""
import json, math, time
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from action_msgs.msg import GoalStatus
from sim_executor import Simulation, main
from run_once import Run, PLAN, DOOR, NAMES
from door_policy import check_door_pose, doorway_leg, ARRIVAL_RADIUS

def angle(r):
    x,y=r["start"]
    return math.atan2(r["end"][1]-y,r["end"][0]-x)

def wrap(h):
    return math.remainder(h,2*math.pi)

class Exchange(Simulation):
    def __init__(self,out):
        super().__init__(out)
        self.deadline=time.monotonic()+1500
        self.turners={'A':self.aligner.request,'B':self.create_publisher(Twist,'/'+NAMES['B']+'/cmd_vel_nav',1)}
        self.handles={}
        self.events=open(out/'events.csv','w',buffering=1)
        self.events.write('sim_ns,wall_s,event,batch\n')
        self.batch={}
        self.continuation=None
        self.last_fit={}
        self.traveled={k:0. for k in NAMES}
        self.mode=PLAN['mode']
        assert self.mode in ('parallel','serial') and PLAN['guard_m']>=.44426

    def event(self,label):
        ids='+'.join(str(r['index']) for r in self.batch.values())
        self.events.write(f'{self.get_clock().now().nanoseconds},{time.time()},{label},{ids}\n')
        print(ids,label,self.pose,flush=True)

    def correlate(self,k):
        self.aligner.localise_at_rest(k)
        self.traveled[k]=0
        self.last_fit[k]=self.pose[k]

    def cycle(self,leases,brake=False):
        end=time.monotonic()+.045
        while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.005)
        if self.stop_requested or time.monotonic()>self.deadline:raise RuntimeError('Execution deadline')
        if not Path('/proc/'+(self.out/'bag.pid').read_text().strip()).is_dir():raise RuntimeError('Recorder unavailable')
        sep=self.sample()
        pending={}
        for k,n in NAMES.items():
            x,y,h=self.pose[k]
            door=.66<x<1.17 and 1.807<y<2.42
            o=self.odom[k][0].twist.twist
            if k in self.holds:
                if math.dist((x,y),self.holds[k])>.025 or abs(o.linear.x)>.022:
                    raise RuntimeError(n+' moved while holding')
            v=w=0.
            r=self.batch.get(k)
            if k in leases:
                a,b=r['start'],r['end']
                d=math.dist(a,b)
                u=(b[0]-a[0])/d
                t=(b[1]-a[1])/d
                p=(x-a[0])*u+(y-a[1])*t
                q=min(d,max(0,p))
                if math.hypot(x-a[0]-q*u,y-a[1]-q*t)>.046:raise RuntimeError(n+' beyond route tolerance')
                check_door_pose(x,y,h,DOOR['axis_lane_x_m'],DOOR['side_limits_m'],self.clears[k][1])
                if self.clears[k][1]<.008:raise RuntimeError(f'{n} laser clearance exhausted: {self.clears[k][1]:.5f} m')
                if r['index']==PLAN['exit_turn_release'] and y>1.72:raise RuntimeError('Exit turn too early')
                if brake and d-p<=.007:
                    del leases[k]
                else:
                    cmd,tm=self.checked.get(k,(Twist(),0))
                    if tm>=leases[k] and time.monotonic()-tm<.18:
                        v,w=cmd.linear.x,cmd.angular.z
                    if not (-.0001<=v<=.0401 and abs(w)<=.221):raise RuntimeError('Speed limit')
                    if door and abs(w)>.035 and v<.005:raise RuntimeError('Pivot at R1')
            cmd=Twist()
            cmd.linear.x=v
            cmd.angular.z=w
            pending[k]=cmd
            self.writer.writerow([time.time(),r['index'] if r else self.stage['index'],k if k in leases else '',n,x,y,h,
                o.linear.x,o.angular.z,sep,*(self.clears[k] if door else ['','']),v,w])
        for k,cmd in pending.items():self.pubs[k].publish(cmd)

    def orient(self):
        targets={k:angle(r) for k,r in self.batch.items() if abs(wrap(angle(r)-self.pose[k][2]))>.35}
        deadline=time.monotonic()+90
        while targets:
            self.event('orient')
            ref={k:self.pose[k] for k in targets}
            leases={k:time.monotonic() for k in targets}
            try:
                while leases:
                    if time.monotonic()>deadline:raise RuntimeError('Pivot timeout')
                    for k in list(leases):
                        x,y,h=self.pose[k]
                        err=wrap(targets[k]-h)
                        if abs(err)<.023 or abs(wrap(h-ref[k][2]))>.45 or math.dist((x,y),ref[k][:2])>.007:
                            self.turners[k].publish(Twist())
                            del leases[k]
                            continue
                        cmd=Twist()
                        cmd.angular.z=max(-.185,min(.185,1.6*err))
                        self.turners[k].publish(cmd)
                    self.cycle(leases)
            finally:
                for k in targets:self.turners[k].publish(Twist())
                self.aligner.settle()
            for k in targets:self.correlate(k)
            targets={k:h for k,h in targets.items() if abs(wrap(h-self.pose[k][2]))>.045}

    def follow(self):
        self.event('follow')
        for k,r in self.batch.items():
            if math.dist(self.pose[k][:2],r['start'])>.038:raise RuntimeError(k+' start mismatch after alignment')
            self.continuation=None
            if not doorway_leg(r):
                h=angle(r)
                self.continuation=[r['end'][0]+.065*math.cos(h),r['end'][1]+.065*math.sin(h)]
            self.send(k,r)
            self.handles[k]=self.goal_handle
            self.goal_handle=None
        results={k:handle.get_result_async() for k,handle in self.handles.items()}
        leases={k:time.monotonic() for k in results}
        start=time.monotonic()
        cancels={}
        statuses={}
        while results:
            self.cycle(leases,True)
            for k in list(results):
                if results[k].done():
                    status=results.pop(k).result().status
                    if status!=GoalStatus.STATUS_SUCCEEDED and not (k in cancels and status==GoalStatus.STATUS_CANCELED):
                        raise RuntimeError(f'{k} FollowPath status {status}')
                    statuses[k]=status
                    leases.pop(k,None)
                    del self.handles[k]
                elif k not in leases:
                    if k not in cancels:
                        self.handles[k].cancel_goal_async()
                        cancels[k]=time.monotonic()
                    elif time.monotonic()-cancels[k]>2:raise RuntimeError(k+' cancel timeout')
            if time.monotonic()-start>40:raise RuntimeError('FollowPath timeout')
        self.aligner.settle()
        for k,r in self.batch.items():
            err=math.dist(self.pose[k][:2],r['end'])
            if err>ARRIVAL_RADIUS:raise RuntimeError(f'{k} stopped error {err}')
            self.arrivals.append(dict(release=r['index'],stopped_xy=self.pose[k][:2],error_m=err,
                        braked_at_waypoint=k in cancels,action_status=statuses[k]))
            self.traveled[k]+=math.dist(r['start'],r['end'])
        self.event('arrived')

    def run_plan(self):
        self.ready()
        self.event('ready')
        rows=PLAN['releases']
        size=1 if self.mode=='serial' else 2
        try:
            for i in range(0,len(rows),size):
                self.batch={r['move']:r for r in rows[i:i+size]}
                self.stage=rows[i] if size==1 else dict(rows[i],hold=None)
                self.holds={k:self.pose[k][:2] for k in NAMES if k not in self.batch}
                self.parked=next(iter(self.holds.values()),None)
                self.event('begin')
                for k,r in self.batch.items():
                    if k not in self.last_fit or self.traveled[k]>=.21 or abs(wrap(angle(r)-self.pose[k][2]))>.35:
                        self.correlate(k)
                    if math.dist(self.pose[k][:2],r['start'])>.038:raise RuntimeError(k+' start mismatch')
                if self.batch.get('A',{}).get('index')==PLAN['entry_release']:
                    self.event('centering')
                    self.staging=True
                    try:
                        self.correlate('A')
                        self.aligner.align()
                    finally:self.staging=False
                self.orient()
                self.follow()
            self.event('complete')
        finally:
            self.zero()
            for handle in self.handles.values():handle.cancel_goal_async()
            self.event('end')
            self.events.close()

if __name__=='__main__':main(Exchange)
