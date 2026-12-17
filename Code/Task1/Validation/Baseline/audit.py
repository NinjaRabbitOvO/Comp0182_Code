"""Audit completed or interrupted runs using only saved simulator evidence."""
import json
from pathlib import Path
import re
import cv2
import yaml
import math
import xml.etree.ElementTree as ET
from validate import inside

root=Path(__file__).resolve().parent
world=ET.parse('/lab/maps/field-320x300/field.world')
walls=[]
for link in world.findall('.//link'):
    size=link.find('collision/geometry/box/size')
    if size is not None:
        x,y,*_=map(float,link.findtext('pose').split())
        w,h,*_=map(float,size.text.split())
        walls.append((link.get('name'),x-w/2,x+w/2,y-h/2,y+h/2))

def check_wall(marker):
    x,y,z=marker['position_arena_m']
    yaw=marker['facing_yaw_arena_rad']
    c,s=math.cos(yaw),math.sin(yaw)
    # Probe both ends and centre of the board and ensure its face is exposed.
    def surface(depth,tangent):
        px,py=x+c*depth-s*tangent,y+s*depth+c*tangent
        return {n for n,x1,x2,y1,y2 in walls if x1<px<x2 and y1<py<y2}
    edges=(-.12,0,.12)
    support=set.intersection(*(surface(-.02,t) for t in edges))
    assert len(support)==1 and not any(surface(.01,t) for t in edges)
    return next(iter(support))

def audit(d):
    case=json.loads((d/'scenario.json').read_text())
    task=yaml.safe_load((d/'scene-task.yaml').read_text())
    support={p['id']:check_wall(p) for p in task['markers']['placements'].values()}
    state=next((d/f for f in ('acceptance.json','failure.json','progress.json') if (d/f).exists()),None)
    if state is None:return
    trial=json.loads(state.read_text())
    folder=next(d.glob('*/survey.json'),None)
    if folder is None:return
    report=json.loads(folder.read_text())
    events=[json.loads(line) for line in (folder.parent/'motion-events.jsonl').read_text().splitlines()]
    obs=[json.loads(line) for line in (folder.parent/'observations.jsonl').read_text().splitlines()]
    log=(d/'survey.log').read_text()
    expected=case['expected']
    actual={n:r['id'] for n,r in report['rooms'].items() if 'id' in r}
    verified={n:any(o['room']==n and not o['phase'].startswith('door') and v in o['stable_ids'] for o in obs)
              for n,v in actual.items()}
    details={}
    for room,sign in expected.items():
        mid=sign['id']
        rows=[o for o in obs if o['room']==room]
        details[room]=dict(
            door_stable=sum(o['phase'].startswith('door') and mid in o['stable_ids'] for o in rows),
            indoor_stable=[o['phase'] for o in rows if not o['phase'].startswith('door') and mid in o['stable_ids']],
            indoor_frames_with_id=sum(o['stats'].get('id_'+str(mid),0) for o in rows if not o['phase'].startswith('door')),
            edge_rejections=sum(o['stats'].get('near_image_edge',0) for o in rows))
    visits=trial['visits']
    tracked={n:inside(n,p) for n,p in visits.items()}
    # Secondary diagnostic only. The strict first-sweep boxes exclude the full
    # thickness of the transverse wall, even at its open end. Keep the original
    # acceptance gate and report centres in the open doorway strip separately.
    exceptions={}
    for n,(x,y) in visits.items():
        if tracked[n]:continue
        if n in ('R1','R3'):
            wall='left_rear_protrusion' if n=='R1' else 'right_rear_protrusion'
            lower,upper=next((a,b) for name,_,_,a,b in walls if name==wall)
            in_gap=(.7<x<1.15 if n=='R1' else 2.05<x<2.50) and lower<y<upper
            exceptions[n]=dict(x=x,y=y,open_doorway=in_gap,short_of_box_m=round(upper-y,6))
    parked=events[-1]['state']=='parked' and events[-1]['target_room']==case['target_room']
    collision='Server collision_monitor connected with bond.' in (d/'nav.log').read_text()
    correct=actual=={n:m['id'] for n,m in expected.items()}
    stationary=bool(parked and trial.get('final_room')==case['target_room'] and
                    inside(case['target_room'],trial['final_xy']) and inside(case['target_room'],trial['rest_xy'])
                    and trial['displacement']<.015)
    before_park=any(e['state']=='survey_complete' and e['target_room']==case['target_room']
                    and len(e['rooms'])==8 and all(e['rooms'].get(n,{}).get('fruit')==v['fruit'] for n,v in expected.items())
                    for e in events[:-1])
    success=trial['passed'] and parked and before_park and collision and len(tracked)==8 and all(tracked.values()) and correct and all(verified.values())
    videos={}
    for video in folder.parent.glob('*.mp4'):
        cap=cv2.VideoCapture(str(video))
        declared=int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        frames=0
        while cap.grab():
            frames+=1
        cap.release()
        videos[video.name]=dict(frames=frames,complete=frames==declared and frames>0)
    return dict(trial=d.name,spawn=case['spawn_room'],target=case['target'],target_room=case['target_room'],
                expected=expected,wall_support=support,visit_inside=tracked,first_sweep_exceptions=exceptions,actual=actual,
                indoor_confirmation=verified,observation_summary=details,collision_monitor=collision,
                parked=parked,stationary_in_target=stationary,completed_before_parking=before_park,passed=success,
                final_xy=trial.get('final_xy'),stationary_drift_m=trial.get('displacement'),
                waiting_for_parking=log.count('waiting_for_path: Parking'),deferred=log.count('Deferring '),
                refocus=log.count('edge ID'),probes=log.count('observing doorway from aisle'),
                scans=re.findall(r'Scanning (R\d+)',log),state=report['state'],
                elapsed_sim_s=round((events[-1]['stamp_ns']-events[0]['stamp_ns'])/1e9,2),
                evidence_folder=folder.parent.name,videos=videos)

results=[r for d in sorted(root.glob('case-*')) if d.is_dir() and (r:=audit(d))]
(root/'results.json').write_text(json.dumps(results,indent=2)+'\n')
for result in results:
    print(result['trial'],result['state'],result['actual'],result['passed'],result['videos'])
