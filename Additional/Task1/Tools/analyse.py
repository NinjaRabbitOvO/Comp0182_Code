"""Offline metrics from the archived evidence. No ROS imports or network access."""
import csv, json, math, re, statistics, itertools
from pathlib import Path
root=Path(__file__).resolve().parents[1]
ev=root/'Evidence'
data=root/'Metrics'
fig=root/'Routes'
for f in [data,fig]:f.mkdir(exist_ok=True)
def read(f):return json.loads(f.read_text(encoding='utf-8'))
def items(f):return [json.loads(t) for t in f.read_text(encoding='utf-8').splitlines() if t]
def save(name,rows):
    with (data/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def rel(p):return p.relative_to(root).as_posix()
def tm(s):return f'{int(s//60):02}:{s%60:04.1f}'
def link(t,p):
    assert p.exists(),p
    return f'[{t}]({rel(p)})'
def co(p):return ' / '.join(f'{x:.3f}' for x in p) if p else '—'
def inside(n,p):
    box=[(.2,1.15,2.225,2.80),(1.35,1.85,2.,2.8),(2.05,3.,2.225,2.8),(.2,.9,1.1,2.),(2.30,3.,1.10,2.),(.2,1.15,.2,1.),(1.35,1.85,.2,1.),(2.05,3.,.2,1.)][int(n[1:])-1]
    return box[0]<p[0]<box[1] and box[2]<p[1]<box[3]
cn={7:'香蕉',23:'苹果',42:'草莓'}
fr={'banana':'香蕉','apple':'苹果','strawberry':'草莓'}
def plot(k,d,r,order,motion,park,t0,scanned,start,goal,lang):
    # Transform map-metre samples into the pixel axes of the final occupancy grid.
    raw=(d/'map.pgm').read_bytes()
    form,sz,m,pix=raw.split(b'\n',3)
    w,h=map(int,sz.split())
    assert form==b'P5' and len(pix)==w*h
    meta=(d/'map.yaml').read_text()
    ox,oy=map(float,re.findall(r'(?m)^- ([-.0-9]+)',meta)[:2])
    res=float(re.search('resolution: (.+)',meta)[1])
    coords=[(i%w,i//w) for i,b in enumerate(pix) if b==0]
    x0,x1=min(x for x,y in coords),max(x for x,y in coords)+1
    y0,y1=min(y for x,y in coords),max(y for x,y in coords)+1
    z=min(478/(x1-x0),414/(y1-y0))
    dx=266-(x0+x1)*z/2;dy=260-(y0+y1)*z/2
    def pt(p):return dx+(p[0]-ox)*z/res,dy+(h-(p[1]-oy)/res)*z
    en = lang == 'en'
    def tr(zh,english):return english if en else zh
    fruit = {7:'Banana',23:'Apple',42:'Strawberry'} if en else cn
    title = k+'   /   '+(start+' → '+goal if start else tr('实机','Real robot'))+'   ·   '+tr(fr[r['target']],r['target'].capitalize())
    status = {'H1':tr('人工协助到达 R3','Assisted parking in R3'),
              'H2':tr('巡查中断','Survey interrupted'),
              'S4':tr('停车采样不全','Parking data incomplete')}.get(k,tr('停车已核验','Parking verified'))
    clip=f'map-{k}-{lang}'
    v=[f'<svg xmlns="http://www.w3.org/2000/svg" width="928" height="538" viewBox="0 0 928 538" xml:lang="{lang}" font-family="Segoe UI, Microsoft YaHei, Noto Sans CJK SC, sans-serif">',
       f'<title>{title} — {status}</title>',
       f'<defs><clipPath id="{clip}" clipPathUnits="userSpaceOnUse"><rect x="12" y="44" width="509" height="432"/></clipPath></defs>',
       '<rect width="928" height="538" rx="15" fill="#f1f5f8"/>',
       f'<g id="map-{k}-{lang}-layers" clip-path="url(#{clip})">']
    def txt(x,y,t,size=16,col='#17354c',weight=400,anchor='start'):
        v.append(f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}" font-size="{size}" fill="{col}" font-weight="{weight}">{t}</text>')
    # Match the grid to the measured wall bounds even in viewers that ignore clips.
    for val,color in [(254,'#ffffff'),(0,'#40556a')]:
        parts=[]
        for y in range(y0,y1):
            for m in re.finditer(bytes([val])+b'+',pix[y*w+x0:y*w+x1]):
                x=x0+m.start()
                parts.append(f'M{x} {y}h{len(m[0])}v1H{x}Z')
        v.append(f'<path transform="translate({dx:.3f} {dy:.3f}) scale({z:.4f})" fill="{color}" shape-rendering="crispEdges" d="{"".join(parts)}"/>')
    paths=['',''];prev=None
    for t,seg,p in motion:
        x,y=pt(p);j=int(bool(park and t>=park))
        paths[j]+= ('L' if prev==(seg,j) else 'M')+f'{x:.1f} {y:.1f}'
        prev=(seg,j)
    for path,c in zip(paths,['#0766c0','#c24712']):
        if path:v.append(f'<path d="{path}" stroke="{c}" stroke-width="3.6" fill="none" stroke-linejoin="round" stroke-linecap="round" opacity=".87"/>')
    # Keep a dot on the actual sample when adjacent labels need space.
    marks=[(pt(scanned[n][1]),str(i+1),'#027862' if 'id' in r['rooms'][n] else '#26485d') for i,n in enumerate(order)]
    marks.extend([(pt(motion[0][2]),'S','#17354c'),(pt(motion[-1][2]),'P' if r['state']=='parked' else 'X','#b9420c')])
    positions=[p for p,_,_ in marks]
    for i,j in itertools.combinations(range(len(marks)),2):
        a,b=positions[i],positions[j]
        distance=math.dist(a,b)
        if distance>=29:continue
        ux,uy=((a[0]-b[0])/distance,(a[1]-b[1])/distance) if distance else (1,0)
        positions[i]=(a[0]+22*ux,a[1]+22*uy)
        positions[j]=(b[0]-22*ux,b[1]-22*uy)
    for ((px,py),mark,c),(x,y) in zip(marks,positions):
        if (px,py)==(x,y):continue
        for stroke,width in [('white',4),(c,1.8)]:
            v.append(f'<path d="M{px:.1f} {py:.1f}L{x:.1f} {y:.1f}" stroke="{stroke}" stroke-width="{width}"/>')
        v.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="2.7" fill="{c}" stroke="white" stroke-width="1.2"/>')
    for (_,mark,c),(x,y) in zip(marks,positions):
        assert 27<x<506 and 59<y<461, (k,mark,x,y)
        if mark.isdigit():
            v.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="12.5" stroke="white" stroke-width="2" fill="{c}"/>')
            txt(x,y+5,mark,14,'white',700,'middle')
        else:
            v.append(f'<rect x="{x-10:.1f}" y="{y-10:.1f}" width="20" height="20" fill="{c}" stroke="white" stroke-width="1.5" rx="3"/>')
            txt(x,y+4.5,mark,13,'white',700,'middle')
    assert all(math.dist(a,b)>=29 for a,b in itertools.combinations(positions,2))
    v.append('</g>')
    # Keep all typography and the opaque table above the complete map group.
    txt(23,29,tr('SLAM  /  局部地图坐标系','SLAM  /  Local map frame'),15,weight=700)
    txt(510,29,status,14,'#90401d' if k in ('H1','H2','S4') else '#036957',600,'end')
    for x,symbol,label,c in [(24,'S',tr('首个采样点','First sample'),'#17354c'),
                              (159,'1',tr('扫完顺序','Scan order'),'#26485d'),
                              (282,'P',tr('停车','Parked'),'#b9420c'),
                              (388,'X',tr('中断','Interrupted'),'#b9420c')]:
        v.append(f'<rect x="{x}" y="496" width="20" height="20" rx="{10 if symbol=="1" else 3}" fill="{c}"/>')
        txt(x+10,510.5,symbol,13,'white',700,'middle')
        txt(x+28,511,label,14)
    v.append('<g id="results"><rect width="395" x="533" height="538" rx="14" fill="#112a40"/>')
    txt(556,38,title,20,'#ffffff',700)
    for x,label in [(556,tr('序号','No.')),(608,tr('扫完时刻','Elapsed')),(703,tr('房间','Room')),(774,tr('最终读牌','Final reading'))]:
        txt(x,74,label,14,'#9dd8e7',600)
    v.append('<path d="M556 85H906 M556 403H906" stroke="#395269"/>')
    for i,n in enumerate(order):
        room=r['rooms'][n];y=111+39*i
        txt(556,y,f'{i+1:02}',15,'#9dd8e7')
        txt(608,y,tm((scanned[n][0]-t0)/1e9),16,'white')
        txt(703,y,n,17,'white',700)
        label=(str(room['id'])+'  '+fruit[room['id']]) if 'id' in room else (tr('无牌','No sign') if r['state']=='parked' else tr('未确认','Unconfirmed'))
        txt(774,y,label,16,'#80edc5' if 'id' in room else '#c7dbe7')
    for y,c,label in [(434,'#8dcaff',tr('巡查路径','Survey route')),
                      (466,'#ffaf83',tr('目标房间进场路径','Approach to target room') if park else tr('本轮未进入停车阶段','Parking phase not reached'))]:
        v.append(f'<path d="M558 {y-5}h24" stroke="{c}" stroke-linecap="round" stroke-width="4"/>')
        txt(596,y,label,16,c,600)
    txt(556,508,tr('终图叠加轨迹 · TF 中断处不连线','Final map overlay · Gaps in TF are left open'),14,'#c7dbe7')
    out=fig/'EN' if en else fig
    out.mkdir(exist_ok=True)
    (out/(k+'.svg')).write_text('\n'.join(v+['</g>','</svg>']),encoding='utf-8')
runs=[];stops=[];waits=[];views=[];catalog={};checks=[]
def process(k,d,kind,aid=''):
    f=d.parent
    run=read(d/'survey.json');evs=items(d/'motion-events.jsonl');obs=items(d/'observations.jsonl')
    sim=kind!='REAL'
    sc=read(f/'scenario.json') if sim else {}
    acc=read(f/'acceptance.json' if (f/'acceptance.json').exists() else f/'failure.json') if sim else {}
    start=next(x['stamp_ns'] for x in evs if x['state']=='surveying' and x['stamp_ns']>0)
    end=evs[-1]['stamp_ns']
    park=next((x['stamp_ns'] for x in evs if x['state']=='survey_complete'),None)
    first={};labels={};delay=0;path_wait=0
    for e in evs:
        for n,v in e['rooms'].items():
            first.setdefault(n,(e['stamp_ns'],v['xy']))
            if v['fruit']:labels.setdefault(n,e['stamp_ns'])
    for e,nxt in zip(evs,evs[1:]):
        if not e['state'].startswith('waiting_'):continue
        t=e['stamp_ns'];t2=nxt['stamp_ns'];secs=(t2-t)/1e9
        if t>=start:
            delay+=secs
            path_wait+=secs if e['state']=='waiting_for_path' else 0
        waits.append(dict(run=k,phase='启动' if t<start else '巡查或停车',state=e['state'],reason=e.get('reason'),start_ns=t,end_ns=t2,seconds=round(secs,4) if t>0 else '',next_state=nxt['state']))
    logs=(f/'survey.log').read_text(errors='replace') if sim else ''
    wall0=re.search(r'\[(\d{10}\.\d+)\]',logs)
    wall1=re.search(r'\[(\d{10}\.\d+)\].*PARKED ',logs)
    wall=round(float(wall1[1])-float(wall0[1]),2) if wall0 and wall1 else None
    with (d/'motion.csv').open() as stream:
        motion=[(int(a['stamp_ns']),a['segment'],(float(a['x_m']),float(a['y_m']))) for a in csv.DictReader(stream)]
    idmap={n:room['id'] for n,room in run['rooms'].items() if 'id' in room}
    for o in obs:
        for mid in o.get('stable_ids',[]):
            z=o['stats'];ns=o.get('walls',{}).get(str(mid),{}).get('stamps_ns',[])
            views.append(dict(run=k,room=o['room'],ID=mid,phase=o['phase'],map_x=o['xy'][0],map_y=o['xy'][1],yaw_rad=o['yaw'],first_ns=z['first_ns'],last_ns=z['last_ns'],frames=z['frames'],margin=z.get('min_edge_fraction'),stable_source_ns=' '.join(map(str,ns))))
    for i,(n,(t,p)) in enumerate(first.items(),1):
        room=run['rooms'][n];mid=idmap.get(n)
        stops.append(dict(run=k,order=i,room=n,scan_end_s=round((t-start)/1e9,3),map_x=p[0],map_y=p[1],marker=mid,fruit=room.get('fruit'),confirmed_s=round((labels[n]-start)/1e9,3) if n in labels else '',method=room.get('confirmation',''),frames=room.get('frames'),wall=sc.get('expected',{}).get(n,{}).get('wall',''),world_xy=co(acc.get('visits',{}).get(n))))
    target=run['target'];goal=sc.get('target_room',run.get('target_room',''))
    ok=run['state']=='parked' and len(first)==8 and len(idmap)==3 and run.get('target_room')==goal and run['rooms'][goal].get('fruit')==target
    if sim:
        truth={n:v['id'] for n,v in sc['expected'].items()}
        assert all(truth.get(n)==m for n,m in idmap.items())
        ok=ok and truth==idmap and all(t<=park for t in labels.values()) and all(t<=park for t,p in first.values())
        assert all(any(o['room']==n and m in o['stable_ids'] and not o['phase'].startswith('door') for o in obs) for n,m in idmap.items())
    verified=bool(ok and acc.get('passed') and inside(goal,acc['final_xy']) and inside(goal,acc['rest_xy']) and math.dist(acc['final_xy'],acc['rest_xy'])<.015)
    if kind=='SIM':
        assert ok and all(inside(n,p) for n,p in acc['visits'].items()) and len(acc['visits'])==8
        assert verified==(k!='S4')
    if sim and k.startswith('S') and k!='S4R':
        for file in ['scenario.json','scene-task.yaml']:
            assert (f/file).read_bytes()==(ev/'Baseline'/f.name/file).read_bytes()
    status=aid or ('通过' if verified else '停车通过，首次入房越界' if ok and 'rest_xy' in acc and any(not inside(n,p) for n,p in acc['visits'].items()) else '已报停车，采样不全' if ok else '未完成')
    summary=dict(run=k,group=kind,start=sc.get('spawn_room',''),target=target,goal=goal,rooms=len(first),signs=len(idmap),sequence=' → '.join(first),markers=' / '.join(n+' '+str(m) for n,m in sorted(idmap.items())),state=run['state'],outcome=status,independent=verified,elapsed_s=round((end-start)/1e9,3),approach_s=round((end-park)/1e9,3) if park else '',wall_log_s=wall or '',wait_s=round(delay,3),path_wait_s=round(path_wait,3),first_survey_ns=start,last_event_ns=end,final_map_xy=co(run.get('final_xy')),final_gazebo_xy=co(acc.get('final_xy')),delta_mm=round(acc['displacement']*1000,4) if 'displacement' in acc else '',evidence=rel(d))
    runs.append(summary);catalog[k]=summary
    if kind!='Baseline':
        for lang in ('zh-CN','en'):
            plot(k,d,run,list(first),motion,park,start,first,sc.get('spawn_room'),goal,lang)
for batch,prefix in [('SIM','S'),('Baseline','B')]:
    for trial in sorted((ev/batch).glob('*/20*/survey.json')):
        k=prefix+trial.parents[1].name[-1]+('R' if trial.parents[1].name.startswith('repeat') else '')
        process(k,trial.parent,batch)
for i,d in enumerate(sorted((ev/'REAL').glob('20*'))):
    process('H'+str(i+1),d,'REAL',['人工协助到达','中断'][i])
for name,rows in [('runs.csv',runs),('rooms.csv',stops),('waits.csv',waits),('readings.csv',views)]:save(name,rows)
(data/'runs.json').write_text(json.dumps(catalog,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
for row in runs:
    print(*[row[n] for n in ('run','rooms','signs','elapsed_s','approach_s','wall_log_s','wait_s','path_wait_s','independent')])
