"""Six independent 3.2 x 3.0 m field layouts. Only Gazebo receives the scene file."""
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import yaml

root = Path(__file__).resolve().parent
field = Path('/lab/survey-results/sim/field-R7-sidewall-20261210-153025')
pi = math.pi
starts = {7:(1.60,.57,pi/2), 6:(.89,.57,pi/2), 8:(2.29,.57,pi/2),
          2:(1.6,2.46,-pi/2), 1:(.91,2.48,-pi/2), 3:(2.29,2.48,-pi/2)}
walls = {
    '1N':(.90,2.79,-pi/2),'1W':(.21,2.50,0),
    '2N':(1.60,2.79,-pi/2),'2W':(1.36,2.41,0),
    '3N':(2.29,2.79,-pi/2),'3E':(2.99,2.53,pi),
    '4W':(.21,1.79,0),'5E':(2.99,1.53,pi),
    '6S':(.90,.21,pi/2),'6W':(.21,.55,0),
    '7S':(1.60,.21,pi/2),'7E':(1.84,.60,pi),
    '8S':(2.30,.21,pi/2),'8E':(2.99,.58,pi)}
# Start, target marker, then positions of banana 7, apple 23 and strawberry 42.
cases = [(7,42,'5E','3E','1N'),(6,23,'8E','2N','4W'),
         (8,7,'3N','6W','1W'),(2,42,'7S','5E','6S'),
         (1,23,'4W','7S','8S'),(3,7,'8S','1N','2W')]
bounds={1:(.2,1.15,2.225,2.80),2:(1.35,1.85,2.,2.8),3:(2.05,3.,2.225,2.8),
        4:(.2,.9,1.1,2.),5:(2.30,3.,1.10,2.),6:(.2,1.15,.2,1.0),
        7:(1.35,1.85,.2,1.),8:(2.05,3.,.2,1.)}

def inside(room,pos):
    x1,x2,y1,y2=bounds[int(room[1:])]
    return x1<pos[0]<x2 and y1<pos[1]<y2

def scenario(i):
    start,target,*positions=cases[i-1]
    task=yaml.safe_load((field/'scene-task.yaml').read_text())
    task['start']['pose_arena']=list(starts[start])
    expected={}
    for placement,wall in zip(task['markers']['placements'].values(),positions):
        x,y,angle=walls[wall]
        placement.update(position_arena_m=[x,y,.16],facing_yaw_arena_rad=angle)
        room='R'+wall[0]
        mid=placement['id']
        assert inside(room,[x,y]) and int(wall[0])!=start
        expected[room]=dict(id=mid,fruit=task['marker_id_to_fruit'][mid],wall=wall[1])
    assert len(expected)==3
    return task,dict(case=i,spawn_room='R'+str(start),spawn_pose=list(starts[start]),expected=expected,
                     target=task['marker_id_to_fruit'][target],target_room=next(k for k,v in expected.items() if v['id']==target),
                     domain=80+i,port=11780+i)

def save(name,value):
    path=out/name
    tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(value,indent=2)+'\n')
    tmp.replace(path)

def launch(name,*args):
    with (out/(name+'.log')).open('w') as log:
        procs[name]=subprocess.Popen(args,cwd='/lab',env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)

def make(name,target):
    launch(name,'make',target,'ROBOT_NAME=tb_112','ROS_DOMAIN_ID='+env['ROS_DOMAIN_ID'],
           'USE_SIM_TIME=true','ROS_LOCALHOST_ONLY=1','SURVEY_ALLOW_REVERSE=0')

def wait_for(name,text):
    deadline=time.monotonic()+155
    while text not in (out/(name+'.log')).read_text(errors='replace'):
        if procs[name].poll() is not None or time.monotonic()>deadline:
            raise RuntimeError(f'{name} failed to reach {text}')
        time.sleep(.5)

def position():
    for attempt in range(3):
        try:
            result=subprocess.run(['gz','model','-m','tb_112','-p'],env=env,capture_output=True,text=True,check=True,timeout=12)
            return list(map(float,result.stdout.strip().splitlines()[-1].split()[:2]))
        except (subprocess.SubprocessError,IndexError,ValueError) as err:
            print(f'Gazebo sample failed: {err}',flush=True)
            if attempt==2:raise
            time.sleep(.2)

def run():
    launch('sim','ros2','launch',str(field/'field.launch.py'),'robot_name:=tb_112','gui:=false',
           'task_config:='+str(out/'scene-task.yaml'))
    wait_for('sim','Successfully spawned entity')
    evidence['spawn']=position()
    assert math.dist(evidence['spawn'],case['spawn_pose'][:2])<.05
    make('mapping','mapping-record')
    make('nav','nav')
    make('rviz','rviz')
    wait_for('nav','Managed nodes are active')
    make('camera','check')
    wait_for('camera','PASS:')
    time.sleep(5)
    launch('survey','python3','scripts/survey_rooms.py')
    evidence['state']='surveying'
    save('progress.json',evidence)
    deadline=time.monotonic()+1200
    while procs['survey'].poll() is None:
        log=(out/'survey.log').read_text(errors='replace')
        for room in re.findall(r'(R\d+): sweep complete',log):
            if room not in evidence['visits']:
                evidence['visits'][room]=position()
                save('progress.json',evidence)
        if time.monotonic()>deadline:
            if 'PARKED ' not in log and 'All 8 physical rooms scanned; parking' not in log:
                save('validation-limit.json',dict(limit=1200,reason='20 min survey window'))
                procs['survey'].send_signal(signal.SIGINT)
                procs['survey'].wait(120)
                raise TimeoutError('Survey deadline')
            if time.monotonic()>deadline+180:
                procs['survey'].send_signal(signal.SIGINT)
                procs['survey'].wait(120)
                raise TimeoutError('Parking deadline')
        if (out/'stop-test').exists():
            raise InterruptedError('Test stopped with logs retained')
        time.sleep(.5)
    if procs['survey'].returncode:
        raise RuntimeError('Survey exited with '+str(procs['survey'].returncode))
    report=json.loads(next(out.glob('*/survey.json')).read_text())
    a=position()
    save('first-parking-sample.json',dict(xy=a))
    time.sleep(1)
    b=position()
    log=(out/'survey.log').read_text()
    actual={n:(r['id'],r['fruit']) for n,r in report['rooms'].items() if 'fruit' in r}
    expected={n:(r['id'],r['fruit']) for n,r in case['expected'].items()}
    evidence.update(state=report['state'],actual=actual,final_room=report.get('target_room'),
                    final_xy=a,rest_xy=b,displacement=math.dist(a,b),
                    parking_waits=log.count('waiting_for_path: Parking'),edge_retries=log.count('edge ID'),
                    door_probes=log.count('observing doorway from aisle'),deferred=log.count('Deferring '))
    evidence['passed']=(len(evidence['visits'])==8 and all(inside(n,p) for n,p in evidence['visits'].items())
                        and all(r['scanned'] for r in report['rooms'].values())
                        and actual==expected and report['target']==case['target']
                        and report['state']=='parked' and report['target_room']==case['target_room']
                        and inside(case['target_room'],a) and inside(case['target_room'],b)
                        and math.dist(a,b)<.015)
    save('acceptance.json',evidence)
    print(json.dumps(evidence),flush=True)

if __name__=='__main__':
    number=int(sys.argv[1])
    task,case=scenario(number)
    baseline=root.parent/'six-scenes-20261212-979115'/f'case-{number}'
    assert json.loads((baseline/'scenario.json').read_text())==case
    assert yaml.safe_load((baseline/'scene-task.yaml').read_text())==task
    out=root/sys.argv[2]
    out.mkdir()
    (out/'scene-task.yaml').write_text(yaml.safe_dump(task,sort_keys=False))
    save('scenario.json',case)
    env=dict(os.environ,ROS_DOMAIN_ID=str(case['domain']),ROS_LOCALHOST_ONLY='1',ROBOT_NAME='tb_112',
             USE_SIM_TIME='true',TURTLEBOT3_MODEL='burger',GAZEBO_MASTER_URI='http://127.0.0.1:'+str(case['port']),
             LAB7_MAP_DB_DIR=str(out/'mapper'),TARGET_FRUIT=case['target'],SURVEY_SCALE='auto',
             SURVEY_DIR=str(out),SURVEY_ALLOW_REVERSE='0',LAB7_RECORD_PATH='1',PYTHONUNBUFFERED='1')
    procs={}
    evidence=dict(case=case,visits={},state='starting',passed=False)
    try:
        run()
    except BaseException as exc:
        evidence.update(state='interrupted',error=str(exc))
        save('failure.json',evidence)
        raise
    finally:
        for proc in reversed(list(procs.values())):
            if proc.poll() is None:os.killpg(proc.pid,signal.SIGINT)
        for proc in procs.values():
            try:proc.wait(12)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM)
