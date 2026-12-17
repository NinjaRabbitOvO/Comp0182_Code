"""Five paired initial-pose trials. One cold, isolated simulation per case."""
import json, argparse, concurrent.futures, time, traceback, hashlib
from run import HERE,OUT,configure,simulate,load,save
from audit import audit

# AMCL minus Gazebo spawn in map x mm, y mm, yaw deg. A=116, B=111.
CASES=[
    dict(A=[5,-5,2], B=[-5,5,-2]),
    dict(A=[-10,5,-4], B=[10,-5,4]),
    dict(A=[12,10,-3], B=[12,10,-3]),
    dict(A=[-15,-10,5], B=[-15,-10,5]),
    dict(A=[20,-10,6], B=[-20,10,-6])]
WAVES=[['serial-1','parallel-1','serial-2','parallel-2','serial-3'],
       ['serial-4','serial-5','parallel-3','parallel-4','parallel-5']]

def manifest():
    return dict(cases=CASES,waves=WAVES,controller=hashlib.sha256((HERE/'exchange.py').read_bytes()).hexdigest(),
                setup=hashlib.sha256((HERE/'setup.sh').read_bytes()).hexdigest())

def trial(folder):
    mode,n=folder.name.split('-')
    p=configure(mode)
    baseline=load(OUT/('serial-02' if mode=='serial' else 'parallel-01')/'input.json')
    assert baseline==json.loads(json.dumps(p))
    try:
        code=simulate(p,folder,CASES[int(n)-1])
        print(folder.name,'exit',code,flush=True)
        if (folder/'result.json').exists():
            v=audit(folder)
            print(folder.name,v['passed'],v['elapsed_sim_s'],flush=True)
    except Exception:
        traceback.print_exc()
        if folder.is_dir():(folder/'audit-error.txt').write_text(traceback.format_exc())

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('batch',type=int,choices=[1,2])
    ap.add_argument('--series',type=int,default=1)
    ap.add_argument('--workers',type=int,choices=range(1,6),default=5)
    ap.add_argument('--check',action='store_true')
    args=ap.parse_args()
    root=OUT/f'stability-{args.series:02}'
    items=WAVES[args.batch-1]
    assert (HERE/'exchange.py').read_bytes()==(OUT/'serial-02/exchange.py').read_bytes()
    for name in items:
        mode=name.split('-')[0]
        assert json.loads(json.dumps(configure(mode)))==load(OUT/('serial-02' if mode=='serial' else 'parallel-01')/'input.json')
        assert not (root/name).exists()
    if args.check:
        print(items,manifest())
        raise SystemExit
    if args.batch==1:
        root.mkdir(exist_ok=False)
        save(root/'manifest.json',manifest())
    assert load(root/'manifest.json')==manifest()
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        jobs=[]
        for name in items:
            if jobs:time.sleep(7)
            jobs.append(pool.submit(trial,root/name))
        for future in jobs:future.result()


