"""Isolated Twin Star 2 simulator. Start a new recording for every invocation."""
import argparse, json, math, shutil, subprocess, sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
OUT=ROOT/'Lab9/results/twin-star-2'
sys.path[:0]=[str(ROOT/'Lab8/8/results/.offline-deps'),str(ROOT/'Lab9/scripts'),str(HERE.parent/'offline_r1')]
from r1_doorway_cbs import SerialReplay,load,save
from exercises.supplied.paths import minimum_distance
from verify_sim import evaluate

def configure(mode):
    p=load(OUT/'plan.json')
    assert not p['executed'] and p['cbs_steps']==41
    p.update(mode=mode,robot_ids={'A':'tb_116','B':'tb_111'})
    # Retain CBS order and central loop. Redistribute the last five horizontal
    # segments and use a shared ramp to leave room for turning at R4.
    lane=p['routes']['B'][9][0]
    fork=p['routes']['B'][14][0]
    pivot=.990
    p['r4_pivot_x_m']=pivot
    for route in p['routes'].values():
        for pt in route:
            if abs(pt[0]-lane)<1e-6 and 1.49<pt[1]<1.74:
                pt[0]+=max(0,(pivot-lane)*(1-(pt[1]-1.5)/.24))
            elif pt[1]==1.5 and lane<pt[0]<fork:
                pt[0]=pivot+(pt[0]-lane)*(fork-pivot)/(fork-lane)
    a,b=p['routes']['A'],p['routes']['B']
    rp=SerialReplay({k:tuple(s) for k,s in p['starts'].items()},p['walls'],p['radius_m'],p['planning_gap_m'])
    for i in range(1,42):
        p['step_min_m'][i-1]=minimum_distance(a[i-1],a[i],b[i-1],b[i])
        assert p['step_min_m'][i-1]>=p['planning_gap_m']
        rp.phase='CBS '+str(i)
        for k in ('A','B'):
            rp.move(k,rp.positions[k],tuple(p['routes'][k][i]),rp.positions.copy())
    p['releases']=rp.rows
    p['min_peer_m']=min(p['step_min_m'])
    p['serial_min_m']=rp.minimum
    p['min_wall_m']=min(row['wall_m'] for row in rp.rows)
    p['exit_turn_release']=next(r['index'] for r in rp.rows if r['move']=='B' and r['end'][0]-r['start'][0]>.04)
    p['entry_release']=next(r['index'] for r in rp.rows if r['move']=='A' and r['start'][0]<1.0 and r['start'][1]<1.807<r['end'][1])
    for k in ('shared','shared_m','central_shared_m','r1'):p.pop(k,None)
    return p

def simulate(p,folder,bias=None):
    wsl=['wsl','-d','Ubuntu-26.04','--exec']
    base=subprocess.check_output(wsl+['wslpath','-u',ROOT.as_posix()],text=True).strip()
    folder.mkdir(parents=True,exist_ok=False)
    print(folder,flush=True)
    save(folder/'input.json',p)
    for name in ('exchange.py','setup.sh','run.py'):shutil.copyfile(HERE/name,folder/name)
    seeds=[]
    if bias:
        save(folder/'bias.json',bias)
        for k,prefix in [('A','SEED_'),('B','B_SEED_')]:
            for axis,value in zip(['X_MM','Y_MM','DEG'],bias[k]):
                seeds.extend(['-e',f'{prefix}{axis}={value}'])
    command=wsl+['podman','run','--rm','--pull=never','--network=none','--shm-size=512m',*seeds,
        '-e','ROS_DOMAIN_ID=203','-e','ROS_LOCALHOST_ONLY=1','-e','LAB8_FIELD_SERIAL=1',
        '-e','R1_CASE=full-align','-e','GAZEBO_MODEL_DATABASE_URI=','-e','PYTHONDONTWRITEBYTECODE=1',
        '-v',base+'/Lab8/8:/lab8:ro','-v',base+'/Lab9:/lab9:ro','-v',base+'/'+folder.relative_to(ROOT).as_posix()+':/out:rw',
        'localhost/comp0182-lab7:humble','bash','/out/setup.sh']
    with (folder/'container.log').open('wb') as log:
        code=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT).returncode
    if (folder/'result.json').is_file():
        metrics=evaluate(folder)
        save(folder/'verification.json',metrics)
        print(folder.name,metrics['arrivals'],metrics['failure'],flush=True)
    return code

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['serial','parallel'])
    parser.add_argument('--check',action='store_true')
    args=parser.parse_args()
    p=configure(args.mode)
    print('exit, entry, gap',p['exit_turn_release'],p['entry_release'],p['min_peer_m'],flush=True)
    if args.check:sys.exit()
    folder=next(OUT/f'{args.mode}-{n:02}' for n in range(1,100) if not (OUT/f'{args.mode}-{n:02}').exists())
    sys.exit(simulate(p,folder))
