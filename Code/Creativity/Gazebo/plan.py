from pathlib import Path
import sys,importlib,json
base=Path(__file__).resolve().parent
root=base.parents[1]/'Task2/Lab8/8'
sys.path.insert(0,str(root/'analysis/m7'))
m=importlib.import_module('02_scalability')
if __name__=='__main__':
 for n in (4,8):
  r=m.run_case(n)
  print(n,{k:v for k,v in r.items() if k in ('status','detail','planning_ms','total_moves','total_waits','makespan','soc','minimum_separation_m')},flush=True)
  (base/f'CBS_{n}_run.json').write_text(json.dumps(r,indent=2))

