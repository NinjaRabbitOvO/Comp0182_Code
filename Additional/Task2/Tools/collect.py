"""Collect the Lab 8/9 CBS evidence. Never overwrite a different local file."""
from pathlib import Path
import hashlib,csv,shutil,json
D=Path(__file__).resolve().parents[1]
ROOT=D.parents[1]
src8=ROOT/'Lab8/8';src9=ROOT/'Lab9'
E=D/'Evidence'
C=D/'01_PreTest'
r8=src8/'results';r9=src9/'results'
real='readonly-rviz-20261211T123927Z'
rows={}
def digest(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def copy(p,d):
    if p.is_symlink() or not p.is_file() or p.name in ('.env','.env.real','STOP') or p.suffix in ('.pyc','.pid','.pyo') or set(p.parts)&{'.git','__pycache__','.pytest_cache'}:return
    d.parent.mkdir(exist_ok=True,parents=True)
    val=digest(p)
    if not d.exists():shutil.copy2(p,d)
    if digest(d)!=val:raise ValueError(f'copy mismatch: {d}')
    rows[d.relative_to(D).as_posix()]=(p.relative_to(ROOT).as_posix(),p.stat().st_size,val)
def tree(p,d,include=lambda x:True):
    assert p.is_dir(),p
    for f in p.rglob('*'):
        if f.is_file() and include(f.relative_to(p)):copy(f,d/f.relative_to(p))
for src in (src8,src9):
    dst=C/src.relative_to(ROOT)
    for sub in ['analysis','config','exercises','execution','figures','launch','maps','packages','scripts','tests','worlds','real']:
        if (src/sub).is_dir():tree(src/sub,dst/sub)
    for name in ['.env.example','Makefile','video.repos','README.md','LAB8.md','REPORT_GUIDE.md']:
        copy(src/name,dst/name)
    for name in ['schedule.json','schedule.html']:copy(src/'results'/name,dst/'results'/name)
tree(r8/'.offline-deps',C/'Lab8/8/results/.offline-deps',lambda x:x.parts[0]!='bin')
cr=C/'Lab9/results'
for s in ['twin-star-2/serial-02/exchange.py','twin-star-2/serial-02/seeds.json','twin-star-2/parallel-01/seeds.json',
          'twin-star-2/plan.json','twin-star-2/serial-02/input.json','twin-star-2/parallel-01/input.json',
          'twin-star-2/src/presentation/graphics/replay.template.html','offline-r1-alignment/full_bias+0_r13/plan.json']:
    copy(r9/s,cr/s)
tree(r9/real,cr/real,lambda x:x.suffix in ('.py','.sh','.rviz','.yaml','.pgm','.json') and not x.parts[0].startswith('swap-execute'))
tree(r9/real,E/'REAL'/real)
for name in ['real-cbs-20261211T130013Z','real-cbs-r1-doorway']:tree(r9/name,E/'REAL'/name)
print('Source and REAL',len(rows),flush=True)
tree(r9/'twin-star-2',E/'SIM/Star2',lambda x:x.parts[0] not in ('output','.wpe','docs','src','check.cjs'))
tree(r9/'offline-r1-alignment',E/'SIM/Star1',lambda x:len(x.parts)==1 or x.parts[0].endswith(('_r13','_r10','_r9')) or x.suffix in ('.csv','.json','.log','.txt'))
copy(r9/'R1-alignment-verified-14.zip',E/'SIM/Star1/R1-alignment-verified-14.zip')
for sub in ['offline-r1-entry-sweep','offline-r1-policy']:tree(r9/sub,E/'SIM'/sub,lambda x:x.suffix!='.db3')
print('Star1 and Star2',len(rows),flush=True)
tree(r8/'m7',E/'M7')
tree(r8,E/'Lab8',lambda x:x.parts[0] not in ('.offline-deps','m7') and 'm3-single' not in x.parts[0] and x.name!='recordings.zip')
with (E/'source-index.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f);w.writerow(['copy','source','bytes','sha256'])
    for k in sorted(rows):w.writerow([k,*rows[k]])
print('verified copies',len(rows),'bytes',sum(v[1] for v in rows.values()))
