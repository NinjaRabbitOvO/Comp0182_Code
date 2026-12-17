"""Build figures and audit tables from the copied evidence. Python standard library."""
from pathlib import Path
import csv,math,statistics as st,hashlib,json,html,itertools,re
D=Path(__file__).resolve().parents[1]
E=D/'Evidence'; M=D/'Metrics'; G=D/'Charts'
L=E/'Lab8'; R=E/'REAL/readonly-rviz-20261211T123927Z'; T=E/'SIM/Star2'; S=T/'stability-01'
def read(p):return json.loads(p.read_text(encoding='utf-8-sig'))
def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f: return list(csv.DictReader(f))
def write(name,values):
    with (M/name).open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=values[0]);w.writeheader();w.writerows(values)
def rel(p):return p.relative_to(D).as_posix()
series=rows(S/'trials.csv')
real=read(R/'retry-1324/measured-results.json')
assert len(series)==10
for r in series:
    f=S/r['run']; a=read(f/'audit.json')
    assert a['passed'] and all(a['checks'].values()) and a['arrivals']==82
    assert abs(float(r['min_center_mm'])-a['min_truth_centres_m']*1000)<1e-5
    for path,sha in read(f/'recording.json')['sha256'].items():
        with (f/path).open('rb') as h:assert hashlib.file_digest(h,'sha256').hexdigest()==sha
for leg in real['legs']:
    a=read(R/leg['folder']/'audit.json')
    assert abs(a['bag_duration_s']-leg['bag_duration_s'])<1e-6
assert abs(sum(l['bag_duration_s'] for l in real['legs'])-real['execution_bag_seconds'])<1e-6
assert abs(min(read(R/l['folder']/'audit.json')['min_centres_m'] for l in real['legs'])-real['min_centres_m'])<1e-6
m7=read(E/'M7/02_scalability_results.json')
single=read(M/'one-robot.json')
sc=[]
for n in range(1,9):
    rr=single['samples'] if n==1 else [a for a in m7 if a['robots']==n]
    assert len(rr)==10 and all(a['safe'] and a['status']=='SOLVED' and a['paths']==rr[0]['paths'] for a in rr)
    a=rr[0]
    sc.append(dict(robots=n,source='added control' if n==1 else 'original M7.2',solved=10,runs=10,
       mean_ms=st.mean(x['planning_ms'] for x in rr),sd_ms=st.stdev(x['planning_ms'] for x in rr),
       soc=a['soc'],makespan=a['makespan'],waits=a['total_waits'],astar_calls=a['astar_calls'],
       min_center_m=a['minimum_separation_m']))
write('scaling.csv',sc)
out=[]
def add(version,run,success,clock,t,gap,evidence,notes=''):
    out.append(dict(version=version,run=run,autonomous=success,clock=clock,seconds=t,minimum_center_mm=gap,
                    source=rel(evidence),notes=notes))
for p in [L/'gazebo-normal-final.log',L/'gazebo-delayed.log',*sorted((L/'hold-series-1796827467').glob('*/execution.log'))]:
    m=re.search(r'GAZEBO PASS:.*separation ([\d.]+) m; wall time ([\d.]+) s',p.read_text())
    if m:add('Lab8 serial',p.parent.name if p.name=='execution.log' else p.stem,True,'executor wall',m[2],round(float(m[1])*1000,2),p)
for p in sorted(L.glob('gazebo-concurrent-*/analysis.json')):
    a=read(p);add('Lab8 concurrent',p.parent.name,a['passed'],'executor wall',a.get('executor_wall_s'),round(a['min_observed_gap_m']*1000,3) if a.get('min_observed_gap_m') else None,p)
for p in sorted(L.glob('field-course-*/summary.json')):
    a=read(p);ok=all(a[k] for k in ('tf_authority_ok','exchange_completed_by_executor','both_ends_within_peer_true_start_tolerance','truth_guard_met')) and a['executor_exit']==0
    add('Field SIM',p.parent.name,ok,'recorded simulation',a.get('recorded_execution_sim_s'),1000*a['truth_min_centre_m'],p,'check TF, exit, endpoints and clearance')
for p in sorted((E/'SIM/Star1').glob('full*_r13/verification.json')):
    a=read(p);add('Star1',p.parent.name,a['all_releases_completed'],'executor wall',a['executor_elapsed_wall_s'],a['min_truth_centres_m']*1000,p)
for f in [T/'serial-01',T/'serial-02',T/'parallel-01',*[S/r['run'] for r in series]]:
    a=read(f/'audit.json');add('Star2 repeat' if f.parent==S else 'Star2 pilot',f.name,a['passed'],'simulation',a['elapsed_sim_s'],a['min_truth_centres_m']*1000,f/'audit.json',a['failure'] or '')
p=R/'swap-execute-20261211T131945Z/audit.json'
add('REAL prior','131945',False,'bag',read(p)['bag_duration_s'],1000*read(p)['min_centres_m'],p,'aborted after 8 grants')
add('REAL assisted','133004 onward',False,'four bags',real['execution_bag_seconds'],1000*real['min_centres_m'],R/'retry-1324/measured-results.json','completed with two manual heading corrections')
write('versions.csv',out)
def truth(f):
    with (f/'truth.csv').open() as h:
        for t,group in itertools.groupby(csv.DictReader(h),key=lambda r:r['sim_ns']):
            p={v['robot']:(float(v['x']),float(v['y'])) for v in group}
            if len(p)==2:yield int(t),p
def timed(f):
    a=read(f/'audit.json');t0=a['sim_start_ns']
    pp=[((ns-t0)/1e9,math.dist(p['A'],p['B'])*1000) for ns,p in truth(f) if t0<=ns<=a['sim_end_ns']]
    assert abs(min(v for t,v in pp)-a['min_truth_centres_m']*1000)<.001
    return pp
ink='#152e3b'; muted='#536c76';teal='#008178';orange='#c45223';gray='#d5e0e3';blue='#3862af'
def txt(x,y,t,size=17,fill=ink,weight=400,anchor='start'):
    buf.append(f'<text x="{x}" y="{y}" fill="{fill}" font-size="{size}" font-weight="{weight}" text-anchor="{anchor}">{html.escape(str(t))}</text>')
def rect(x,y,w,h,c):
    buf.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{c}"/>')
def path(ps,c,width=2,dash='',opacity=1):
    coords=' '.join(f'{x:.2f},{y:.2f}' for x,y in ps)
    buf.append(f'<polyline points="{coords}" stroke="{c}" stroke-width="{width}" opacity="{opacity}" stroke-linejoin="round" stroke-linecap="round" stroke-dasharray="{dash or "none"}" fill="none"/>')
def dot(x,y,c,r=5):
    buf.append(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{c}" stroke="#fff" stroke-width="1.4"/>')
def start(title,height):
    global buf
    buf=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1120 {height}" font-family="Microsoft YaHei,Arial,sans-serif"><title>{title}</title>']
    rect(0,0,1120,height,'white');txt(34,44,title,26,ink,700)
def end(name):
    (G/name).write_text('\n'.join(buf+['</svg>']),encoding='utf8')
start('从 R8 到 R1 · 计划路径与记录轨迹',688)
for x,c,t in [(38,teal,'116   R8 → R1'),(247,orange,'111   R1 → R8'),(470,ink,'分段计划'),(658,'#9c4274','实机记录断点')]:
    path([(x,80),(x+42,80)],c,3,'5 4' if c==ink else '')
    txt(x+51,86,t,16,c,600)
for side in range(2):
    x=35+side*548;Y=139;scale=151
    def pt(q):return (x+scale*q[0],Y+scale*(3-q[1]))
    folders=[S/'parallel-5'] if not side else [R/l['folder'] for l in real['legs']]
    p=read(folders[0]/'plan.json')
    txt(x,123,'SIM   /   二号并行 · 偏差组 5' if not side else 'REAL   /   早期串行 · 4 段录包',19,ink,700)
    rect(x,Y,3.2*scale,3*scale,'#f2f6f7')
    for u,v,w,z in p['walls']:rect(*pt((u,z)),(w-u)*scale,(z-v)*scale,'#394f58')
    for tag,q in [('R1',(.38,2.52)),('R8',(2.61,.48)),('R2',(1.53,2.42)),('R7',(1.53,.55)),('R5',(2.67,1.45)),('R4',(.26,1.81))]:
        txt(*pt(q),tag,16,muted,600)
    breaks=[]
    for j,f in enumerate(folders):
        p=read(f/'plan.json')
        if side:
            rr=rows(f/'trajectory.csv')
            trails={k:[(float(v['x']),float(v['y'])) for v in rr if v['robot']==p['robot_ids'][k]] for k in 'AB'}
        else:
            rr=list(truth(f));trails={k:[q[k] for _,q in rr] for k in 'AB'}
        for k,c in zip('AB',(teal,orange)):
            ids=[v for v in p['releases'] if v['move']==k]
            if side and j<len(folders)-1 and j!=2:breaks.append(pt(trails[k][-1]))
            if side and j==2:breaks.append(pt(trails[k][-1]))
            if not ids:continue
            route=[ids[0]['start']]+[v['end'] for v in ids]
            track=trails[k];jump=max(1,len(track)//1100)
            path([pt(q) for q in track[::jump]+[track[-1]]],c,5.5,'4 6' if not side and k=='B' else '',.92)
            path([pt(q) for q in route],ink,1.7,'6 5')
            if j==0:dot(*pt(track[0]),c,7)
    for u,v in breaks:dot(u,v,'#9c4274',4.8)
    txt(x,625,'Gazebo 真值 · 两车在中央上下分流' if not side else 'AMCL 地图位姿 · 手动扶正两次，分段绘制',16,ink,600)
    txt(x,654,'共线路段两色交替，虚线为执行版计划。' if not side else '每段叠加当时计划，未执行的尾段也可能可见。',15,muted)
end('routes.svg')
start('中央会车 · 两车车心间距随仿真时间变化',510)
txt(35,79,'同一组初始偏差（组 5）  ·  同时刻 Gazebo 真值  ·  时间从首次放行批次开始',16,muted)
X=lambda t:94+945*t/680
Y=lambda g:410-(g-400)*295/1700
for g in [500,1000,1500,2000]:
    path([(94,Y(g)),(1040,Y(g))],gray,1);txt(82,Y(g)+5,str(g),15,muted,400,'end')
for t in range(0,651,100):txt(X(t),439,str(t),15,muted,400,'middle')
txt(35,111,'mm',14,muted);txt(1030,439,'秒',15,muted)
path([(94,Y(454.264)),(1040,Y(454.264))],orange,1.5,'4 5')
for mode,c,x,label in [('serial',blue,697,'串行'),('parallel',teal,898,'并行')]:
    f=S/(mode+'-5');pp=timed(f);t,g=min(pp,key=lambda p:p[1])
    path([(X(t),Y(g)) for t,g in pp[::12]+[pp[-1]]],c,3)
    dot(X(t),Y(g),c,6)
    txt(x,112,label+f"  {read(f/'audit.json')['elapsed_sim_s']:.1f} s",17,c,700)
    path([(X(t),Y(g)-8),(X(t),Y(g)-76)],c,1.3,'3 4')
    txt(X(t),Y(g)-84,f'{g:.1f} mm',16,c,700,'middle')
    write(mode+'-5-distance.csv',[dict(sim_s=round(t,4),center_mm=round(g,4)) for t,g in pp])
txt(37,482,'橙色虚线为 454.3 mm 执行保护线。曲线抽点绘制，极小值从完整采样计算。',16,muted)
end('distance.svg')
start('相同偏差下，并行每轮平均节省 186.6 秒',452)
txt(34,84,'5 组重复实验   /   单位为仿真秒   /   串行和并行各有 5 轮完整记录',16,muted)
for j in range(1,6):
    y=125+(j-1)*58
    txt(36,y+6,'组 '+str(j),17,ink,700)
    for mode,c,dy in [('serial',blue,-11),('parallel',teal,10)]:
        r=next(v for v in series if v['run']==mode+'-'+str(j))
        t=float(r['sim_s']);w=t*1.14
        rect(113,y+dy-7,w,14,c);txt(123+w,y+dy+5,f'{t:.1f}',15,c,600)
    txt(1000,y+5,'−%.1f s'%(float(series[2*j-2]['sim_s'])-float(series[2*j-1]['sim_s'])),16,ink,600,'middle')
txt(36,423,'串行  663.7 s',17,blue,700);txt(242,423,'并行  477.0 s',17,teal,700)
txt(485,423,'两车各自到点误差均小于 8 mm，10 轮全部通过。',16,muted)
end('paired.svg')
start('从 1 台到 8 台 · CBS 求解开销',480)
txt(34,80,'纵轴为平均求解时间（毫秒，对数刻度）    /    每种规模重复 10 次    /    不含车辆行驶',16,muted)
xx=lambda n:112+(n-1)*131
yy=lambda ms:375-(1+math.log10(ms))*54
for n in range(-1,5):
    y=yy(10**n);path([(96,y),(1054,y)],gray,1);txt(85,y+5,str(10**n),14,muted,400,'end')
path([(xx(a['robots']),yy(a['mean_ms'])) for a in sc[1:]],teal,3)
for d in sc:
    i=d['robots'];c=teal if i>1 else orange
    x=xx(i);y=yy(d['mean_ms']);dot(x,y,c,7)
    txt(x,y-14,f"{d['mean_ms']:.2f}",16,c,700,'middle')
    txt(x,408,f'{i} 台',16,ink,600,'middle')
txt(35,455,'橙色为本次单车补测，测试环境与历史 M7 不同。绿色仅连接原有 2–8 台结果。',16,muted)
end('scaling.svg')
start('单车补测 · A 在第 8 步到达目标',238)
for i,(x,y) in enumerate(single['samples'][0]['paths']['A']):
    u=50+x*114
    rect(u,79,110,62,('#d8eae8' if i<8 else '#ffd9c5'))
    txt(u+55,118,f'({x}, {y})',20,ink,600,'middle');txt(u+55,166,'t='+str(i),16,muted,400,'middle')
txt(41,209,'9 × 9 开放网格的第 4 行 · 每格 0.5 m · 8 次移动 · 0 次等待 · 无第二台车，不定义车间距。',17,muted)
end('single.svg')
print(len(out),'runs',len(sc),'scales',sc[0])

