"""Add an independent one-agent control with the archived M7.2 worker."""
import json,platform,sys,importlib,math,statistics
from pathlib import Path
D=Path(__file__).resolve().parents[1]
lab=D/'01_PreTest/Lab8/8'
sys.path[:0]=[str(lab/'analysis/m7'),str(lab/'results/.offline-deps')]
m=importlib.import_module('02_scalability')
if __name__=='__main__':
    rows=[]
    for trial in range(1,11):
        r=m.run_case(1)
        assert r['status']=='SOLVED' and r['safe'] and len(r['paths'])==1 and r['soc']==8,r
        r.update(robots=1,repeat=trial,minimum_separation_m=None,safety_margin_m=None)
        rows.append(r)
    out=dict(origin='New offline control, not part of historical M7',platform=platform.platform(),python=sys.version,
        mean_ms=statistics.mean(r['planning_ms'] for r in rows),samples=rows)
    print(out['mean_ms'],out['samples'][0])
    (D/'Metrics/one-robot.json').write_text(json.dumps(out,indent=2,allow_nan=False),encoding='utf8')
