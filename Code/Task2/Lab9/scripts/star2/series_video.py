"""Render each completed run, including failed missions, and verify every frame."""
import argparse,concurrent.futures,hashlib,json,math,time
from recordings import OUT,read,write,cv,FPS,SPEED
from stability import names,verify_initial

def render(f):
    verify_initial(f)
    report=read(f/'audit.json')
    path=f/'recording.mp4'
    if not path.exists():write([f])
    video=cv.VideoCapture(str(path))
    assert video.isOpened()
    count=0
    while video.grab():count+=1
    assert count==math.ceil(report['elapsed_sim_s']*FPS/SPEED)+FPS
    assert abs(video.get(cv.CAP_PROP_FPS)-FPS)<.001
    video.release()
    files=[path,f/'truth.csv',f/'trajectory.csv',f/'events.csv',f/'alignment.json',f/'bag/metadata.yaml',*list((f/'bag').glob('*.db3'))]
    info=dict(frames=count,fps=FPS,speed=SPEED,source='Gazebo truth.csv',
              sha256={p.relative_to(f).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files if p.is_file()})
    (f/'recording.json').write_text(json.dumps(info,indent=2))
    print('Verified',f.name,count,flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--series',type=int,default=1)
    parser.add_argument('--wait',type=int,default=0)
    parser.add_argument('--workers',type=int,default=2,choices=(1,2,3))
    args=parser.parse_args()
    todo=names(OUT/f'stability-{args.series:02}')
    deadline=time.monotonic()+args.wait
    cv.setNumThreads(1)
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        jobs=[]
        while todo:
            for f in list(todo):
                if (f/'audit.json').exists():
                    jobs.append(pool.submit(render,f))
                    todo.remove(f)
            if time.monotonic()>=deadline:break
            if todo:time.sleep(5)
        for job in jobs:job.result()
    if todo:raise RuntimeError('No audit yet: '+str(todo))
