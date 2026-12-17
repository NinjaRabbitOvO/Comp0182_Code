"""Copy immutable evidence from the adjacent course workspace. Never replace a differing file."""
from pathlib import Path
from hashlib import sha256
import csv,shutil
out=Path(__file__).resolve().parents[1]
base=out.parents[1]
lab=base/'Lab7/7'
grp=base/'Lab7-group36'
s=lab/'survey-results/sim'
r=lab/'survey-results/real'
ev=out/'Evidence'
rows=[]
def copy(p,d):
    assert p.is_file() and not p.is_symlink(),p
    d=ev/d
    d.parent.mkdir(exist_ok=True,parents=True)
    h=sha256(p.read_bytes()).hexdigest()
    if not d.exists():shutil.copy2(p,d)
    assert sha256(d.read_bytes()).hexdigest()==h,d
    rows.append([d.relative_to(out).as_posix(),p.relative_to(base).as_posix(),p.stat().st_size,h])
def tree(source,dest,omit=()):
    assert source.is_dir(),source
    for p in sorted(source.rglob('*')):
        if p.is_file() and not any(x in p.relative_to(source).parts for x in omit) and p.suffix not in {'.db','.pyc','.zip'}:
            copy(p,Path(dest)/p.relative_to(source))
for name in ['20261211-110249-003645','20261211-160725-746520']:
    tree(r/name,'REAL/'+name)
for src,dest in [('six-retest-20261212-036406','SIM'),('six-scenes-20261212-979115','Baseline')]:
    for f in (s/src).iterdir():
        if f.is_dir() and (f.name.startswith('case-') or f.name=='repeat-4'):
            tree(f,dest+'/'+f.name,('mapper','__pycache__'))
        elif f.suffix in ('.log','.json','.yaml') or f.name in ('validate.py','audit.py','replay_door.py'):
            copy(f,dest+'/'+f.name)
for sub in ['lower-right','original-a-repeat','original-a']:
    tree(grp/'sim-task2-swap'/sub,'Lab7/Task2/'+sub)
tree(grp/'room-search/pear-side-wall','Lab7/SideWall',('models',))
for p in grp.glob('task3-*.log'):copy(p,'Lab7/Blind/'+p.name)
for a,b in [('auto-survey',['large-3','small-3','small-4','mixed-3','mixed-r6-final']),('room-survey',['aisle-apple','aisle-pear'])]:
    for name in b:
        for f in ('survey.log','gazebo-check.json','collision-audit.json','visits.json'):
            if (grp/a/name/f).is_file():copy(grp/a/name/f,'History/'+name+'/'+f)
        for f in (grp/a/name).glob('*/survey.json'):copy(f,'History/'+name+'/survey.json')
    for f in (grp/a).glob('*.png'): copy(f,'History/'+f.name)
for name in ['field-320x300-R7-20261210-122903','field-320x300-R7-retest-20261210-123301','field-R7-forward-20261210-124840','field-R7-wide-20261210-130744','field-R7-inflation020-20261210-135105','field-R7-sidewall-20261210-153025','field-R7-resume-final-20261210-171930','field-R7-parking-1796989987411','field-R7-edge-revisit-ros78-1797028069212']:
    for f in (s/name).iterdir():
        if f.is_file() and (f.name=='survey.log' or f.suffix=='.json'):
            copy(f,'History/'+name+'/'+f.name)
for f in ('preview.png','geometry.json','field.world'):copy(lab/'maps/field-320x300'/f,'History/field/'+f)
for f in ('scripts/sim_blind_search.py','exercises/explore_starter.launch.py','config/sim_nav_tuning.yaml','tests/check_survey_recovery.py','tests/check_survey.py','tests/replay_survey_revisit.py'):
    copy(lab/f,'Lab7/Reference/'+f)
with (ev/'source-index.csv').open('w',encoding='utf-8-sig',newline='') as fo:
    w=csv.writer(fo);w.writerow(['archive_path','original_path','bytes','sha256']);w.writerows(sorted(rows))
print(len(rows),'files verified;',round(sum(f[2] for f in rows)/1e6,2),'MB')
