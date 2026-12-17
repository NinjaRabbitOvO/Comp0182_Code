"""Counterfactual replay: use only actual doorway votes; ignore all indoor frames."""
from pathlib import Path
import json
import numpy as np
from survey_geometry import doorway_pair

root=Path(__file__).resolve().parent
summary=[]
for i,name,mid in [(1,'R5',7),(2,'R4',42)]:
    folder=next((root/f'case-{i}').glob('*/survey.json')).parent
    room=json.loads((folder/'survey.json').read_text())['rooms'][name]
    door=room['entrance']
    a,b=np.array(door['jambs_map_xy'])
    normal=np.array([b[1]-a[1],a[0]-b[0]])/np.linalg.norm(b-a)
    if (np.array(room['centre_xy'])-a)@normal<0:normal*=-1
    views=[]
    for line in (folder/'observations.jsonl').read_text().splitlines():
        obs=json.loads(line)
        if obs['room']!=name or not obs['phase'].startswith('door') or mid not in obs['stable_ids']:
            continue
        wall=obs['walls'][str(mid)]
        views.append(('door',np.array(obs['xy']),np.array(wall['xy']),wall['stamps_ns']))
        if len(views)==2:break
    assert len(views)==2
    first,second=views
    result=doorway_pair(views,door,normal)
    assert result is not None
    assert doorway_pair([first],door,normal) is None
    assert doorway_pair([first,('door',first[1],*second[2:])],door,normal) is None
    assert doorway_pair([first,('door',second[1],second[2]+normal*.25,second[3])],door,normal) is None
    summary.append(dict(case=i,room=name,marker=mid,baseline_m=float(np.linalg.norm(first[1]-second[1])),
                        wall_delta_m=float(np.linalg.norm(first[2]-second[2])),frames=[len(v[3]) for v in views],
                        wall_xy=result.tolist(),indoor_votes_used=0,negative_controls_rejected=3))
print(json.dumps(summary))
(root/'door-only-replay.json').write_text(json.dumps(summary,indent=2)+'\n')
