"""Audit recorded Star 2 runs after Gazebo exits. No ROS dependencies."""
import csv, json, math, sqlite3, sys, hashlib
from pathlib import Path
from itertools import groupby

HERE=Path(__file__).resolve().parent
OUT=HERE.parents[1]/'results/twin-star-2'
sys.path.insert(0,str(HERE.parent/'offline_r1'))
from verify_sim import evaluate
from sweep_entry import DOOR, geometric_gap

def read(p):
    return json.loads(p.read_text(encoding='utf8'))

def truth(folder):
    with (folder/'truth.csv').open() as f:
        for ns,rows in groupby(csv.DictReader(f),key=lambda r:r['sim_ns']):
            s={r['robot']:tuple(float(r[k]) for k in ('x','y','yaw_rad')) for r in rows}
            if len(s)==2:yield int(ns),s

def audit(folder):
    v=evaluate(folder)
    plan=read(folder/'plan.json')
    with (folder/'events.csv').open() as f:
        events=list(csv.DictReader(f))
    start=next(e for e in events if e['event']=='begin')
    end=events[-1]
    t0=int(start['sim_ns'])
    t1=int(end['sim_ns'])
    points=list(truth(folder))
    def nearby(t):
        return min(points,key=lambda item:abs(item[0]-t))
    closest,at=min((math.dist(p['A'][:2],p['B'][:2]),ns) for ns,p in points)
    assert abs(closest-v['min_truth_centres_m'])<1e-9
    span=(t1-t0)/1e9
    # Derive actual translation from centre displacements in consecutive ~0.1 s windows.
    motion={'A':0.,'B':0.,'both':0.}
    prev=None
    for ns,p in points:
        if not t0<=ns<=t1:continue
        if not prev:prev=(ns,p)
        dt=(ns-prev[0])/1e9
        if dt<.099:continue
        moving={k for k in p if math.dist(prev[1][k][:2],p[k][:2])/dt>.005}
        for k in moving:motion[k]+=dt
        if len(moving)==2:motion['both']+=dt
        prev=(ns,p)
    safe=plan['guard_m']+.01
    is_serial=plan['mode']=='serial'
    checks=dict(completed=v['all_releases_completed'],separation=closest>=safe,
                stopped_commands=v['command_topics_ended_stopped'],
                final_errors=max(v['truth_final_errors_m'].values())<=.035,
                actual_motion=(motion['both']==0 if is_serial else motion['both']>1),
                command_overlap=(v['command_topic_overlap_count']==0)==is_serial,
                speeds=v['max_abs_forward_mps']<=.0401 and v['max_abs_angular_radps']<=.221,
                covered=points[0][0]<=t0 and points[-1][0]>=t1-100000000)
    for k in ('A','B'):
        last=points[-1][1][k]
        before=nearby(points[-1][0]-300000000)[1][k]
        checks['stopped_'+k]=math.dist(before[:2],last[:2])<.001 and abs(math.remainder(before[2]-last[2],2*math.pi))<.01
    door={}
    for k in ('A','B'):
        poses=[p[k] for ns,p in points if .66<p[k][0]<1.17 and 1.807<p[k][1]<2.42]
        if not poses:
            checks['door_'+k]=False
            continue
        wall=min(geometric_gap(p[0]) for p in poses)
        tilt=max(abs(math.degrees(math.remainder(p[2]-math.pi/2,math.pi))) for p in poses)
        laser=v['R1_padded_scan_min_m'].get(k,0.)
        door[k]=dict(min_map_m=wall,max_heading_deg=tilt,min_padded_laser_m=laser)
        checks['door_'+k]=wall>=.008 and tilt<=14 and laser>=.008
    alignment=read(folder/'alignment.json') if (folder/'alignment.json').exists() else []
    aligned=next((e for e in alignment if e['event']=='aligned and stopped'),None)
    checks['auto_alignment']=False
    gate={}
    if aligned:
        ns,p=nearby(aligned['sim_ns'])
        x,y,h=p['A']
        begin=next(e['sim_ns'] for e in alignment if e['event']=='before staging')
        held=[q['B'][:2] for t,q in points if begin<=t<=ns]
        drift=max(math.dist(held[0],r) for r in held)
        gate=dict(offset_mm=(x-DOOR['axis_lane_x_m'])*1000,y_m=y,angle_deg=math.degrees(h)-90,held_drift_mm=1000*drift)
        checks['auto_alignment']=(abs(ns-aligned['sim_ns'])<100000000 and abs(gate['offset_mm'])<=10
            and abs(gate['angle_deg'])<=4 and y<1.807 and drift<=.025)
    db=next((folder/'bag').glob('*.db3'))
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True) as conn:
        checks['sqlite_integrity']=conn.execute('PRAGMA integrity_check').fetchall()==[('ok',)]
        counts=dict(conn.execute('SELECT name,count(*) FROM messages JOIN topics ON topic_id=topics.id GROUP BY name'))
        metadata=(folder/'bag/metadata.yaml').read_text()
        total=next(int(s.split(':')[1]) for s in metadata.splitlines() if s.startswith('  message_count:'))
        checks['bag_count']=sum(counts.values())==total
        checks['bag']=all(counts.get('/'+n+'/'+suffix,0)>0 for n in plan['robot_ids'].values()
                       for suffix in ('scan','odom','cmd_vel','amcl_pose','collision_checked'))
    v.update(folder=folder.name,mode=plan['mode'],elapsed_sim_s=span,elapsed_wall_s=float(end['wall_s'])-float(start['wall_s']),
        min_truth_at_s=(at-t0)/1e9,motion_s=motion,door=door,alignment_truth=gate,checks=checks,passed=all(checks.values()),
        bag_counts=counts,guard_m=safe,sim_start_ns=t0,sim_end_ns=t1,
        controller_sha256=hashlib.sha256((folder/'exchange.py').read_bytes()).hexdigest())
    (folder/'audit.json').write_text(json.dumps(v,indent=2))
    return v

if __name__=='__main__':
    for name in sys.argv[1:]:
        v=audit(OUT/name)
        print(name,v['passed'],v['checks'],v['elapsed_sim_s'],v['min_truth_centres_m'],v['truth_final_errors_m'],v['motion_s'])
