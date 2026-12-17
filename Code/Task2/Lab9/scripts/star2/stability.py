"""Compare the ten fixed seed runs without discarding failed attempts."""
import argparse,csv,hashlib,json,math,re,statistics
from audit import OUT,read,audit,truth
from scan_audit import scan_audit

MODES={'serial':'串行','parallel':'并行'}
CARS={'B':111,'A':116}
def names(root):
    return [root/f'{mode}-{i}' for i in range(1,6) for mode in MODES]

def verify_initial(f):
    seeds=read(f/'seeds.json')
    actual=read(f/'bias.json')
    manifest=read(f.parent/'manifest.json')
    mode,index=f.name.split('-')
    assert actual==manifest['cases'][int(index)-1]
    ref=OUT/('serial-02' if mode=='serial' else 'parallel-01')
    assert read(ref/'seeds.json')['spawn']==seeds['spawn']
    assert read(ref/'input.json')==read(f/'input.json')
    assert hashlib.sha256((f/'exchange.py').read_bytes()).hexdigest()==manifest['controller']
    assert hashlib.sha256((f/'setup.sh').read_bytes()).hexdigest()==manifest['setup']
    log=(f/'amcl.log').read_text(errors='replace')
    delta={}
    for k,car in CARS.items():
        node='tb_lab8_'+k.lower()
        start,seed=[next(r for r in seeds[group] if r['robot_name']==node) for group in ('spawn','amcl')]
        diff=[(seed[j]-start[j])*scale for j,scale in zip(('x','y','yaw'),(1000,1000,180/math.pi))]
        assert max(abs(u-v) for u,v in zip(diff,actual[k]))<1e-6
        first=re.search(r'\['+node+r'\.amcl\]: Setting pose \([^)]+\): ([^\n]+)',log)
        assert first, node
        values=list(map(float,first[1].split()))
        assert len(values)==3 and all(abs(v-seed[key])<.00051 for key,v in zip(('x','y','yaw'),values))
        delta[car]=actual[k]
    return delta

def initial_corrections(f):
    events=read(f/'alignment.json')
    pairs=list(truth(f))
    output={}
    for k,car in CARS.items():
        for event,phase in [('static lidar fit','before'),('AMCL after static fit','after')]:
            item=next((e for e in events if e['event']==event and e['robot']==k),None)
            if item is None:continue
            ns,poses=min(pairs,key=lambda row:abs(row[0]-item['sim_ns']))
            if abs(ns-item['sim_ns'])>100000000:continue
            pose=item['pose']
            output[f'{phase}{car}_mm']=math.dist(pose[:2],poses[k][:2])*1000
            output[f'{phase}{car}_deg']=abs(math.degrees(math.remainder(pose[2]-poses[k][2],2*math.pi)))
    return output

def summarize(f):
    delta=verify_initial(f)
    v=audit(f)
    good=v['passed']
    mode,i=f.name.split('-')
    result=dict(case=int(i),mode=mode,run=f.name,passed=good,segments=v['arrivals'],
        sim_s=v['elapsed_sim_s'],wall_s=v['elapsed_wall_s'],both_translating_s=v['motion_s']['both'],
        min_center_mm=v['min_truth_centres_m']*1000,closest_at_s=v['min_truth_at_s'],
        min_AMCL_center_mm=v['min_estimated_centres_m']*1000,
        failed_checks=' '.join(k for k,value in v['checks'].items() if not value),stop=v['failure'] or '')
    for k,car in CARS.items():
        for col,val in zip(('x_mm','y_mm','yaw_deg'),delta[car]):
            result[f'seed{car}_{col}']=val
        result[f'error{car}_mm']=v['truth_final_errors_m'][k]*1000 if v['all_releases_completed'] else None
        result[f'laser{car}_mm']=v['R1_padded_scan_min_m'].get(k,0)*1000 or None
    result['centered_offset_mm']=v['alignment_truth'].get('offset_mm')
    result['centered_yaw_deg']=v['alignment_truth'].get('angle_deg')
    result['turn65_laser116_mm']=None
    if v['arrivals']>=65:
        scan_audit(f,'A','65')
        result['turn65_laser116_mm']=read(f/'scan-65-A.json')['min_sample']['padded_gap_mm']
    result.update(initial_corrections(f))
    return result

def stats(group):
    passed=[r for r in group if r['passed']]
    data=dict(trials=len(group),passed=len(passed),success_percent=100*len(passed)/len(group))
    for field in ('sim_s','wall_s','min_center_mm','error111_mm','error116_mm','both_translating_s','laser111_mm','laser116_mm','turn65_laser116_mm'):
        values=[r[field] for r in passed if r[field] is not None]
        if values:
            data[field]=dict(mean=statistics.mean(values),min=min(values),max=max(values),sd=statistics.stdev(values) if len(values)>1 else None)
    return data

def num(value):
    return '—' if value is None else f'{value:.1f}'

def report(root):
    trials=[summarize(f) for f in names(root)]
    with (root/'trials.csv').open('w',encoding='utf-8-sig',newline='') as file:
        w=csv.DictWriter(file,fieldnames=list(dict.fromkeys(k for r in trials for k in r)))
        w.writeheader()
        w.writerows(trials)
    s={mode:stats([r for r in trials if r['mode']==mode]) for mode in MODES}
    pairs=[(a,b) for a,b in zip(trials[::2],trials[1::2]) if a['passed'] and b['passed']]
    paired=dict(n=len(pairs))
    if pairs:
        saved=[a['sim_s']-b['sim_s'] for a,b in pairs]
        paired.update(saved_sim_s=statistics.mean(saved),percent=100*sum(saved)/sum(a['sim_s'] for a,b in pairs))
    s['paired']=paired
    (root/'summary.json').write_text(json.dumps(s,indent=2))
    lines=['# 双星二号 · AMCL 初始偏差复测','',
        '五组配对场景，每组各启动一次串行与并行仿真。111 从 R1 出发，116 从 R8 出发。每轮从同一出生位姿重新启动断网 Gazebo。所有轮次均纳入成功率。','',
        '[逐轮 CSV](trials.csv) · [统计 JSON](summary.json) · [预设偏差与代码指纹](manifest.json)','',
        '| 指标 | 串行 | 并行 |','|---|---:|---:|']
    def row(title,fn):
        lines.append('| '+title+' | '+' | '.join(fn(s[m]) for m in MODES)+' |')
    row('无人干预且核验通过',lambda d:f"{d['passed']}/{d['trials']}（{d['success_percent']:.0f}%）")
    for field,label in [('sim_s','仿真耗时 s'),('wall_s','控制机计时 s'),('both_translating_s','同时平移 s'),
                        ('min_center_mm','最近车心距 mm'),('error111_mm','111 到点误差 mm'),('error116_mm','116 到点误差 mm'),
                        ('laser111_mm','111 门区激光余量 mm'),('laser116_mm','116 门区激光余量 mm'),
                        ('turn65_laser116_mm','116 第 65 段转弯最小激光余量 mm')]:
        row(label,lambda d:f"{d[field]['mean']:.1f}（{d[field]['min']:.1f}–{d[field]['max']:.1f}）" if field in d else '—')
    lines+=['','表中连续指标仅统计成功轮，显示均值和最小至最大范围。失败轮的时间与最小间距只覆盖实际运行部分，见下表。']
    if pairs:
        lines+=['',f"共 {len(pairs)} 组两种模式均通过。按这些配对轮的仿真耗时，平均每轮节省 {paired['saved_sim_s']:.1f} 秒，较串行缩短 {paired['percent']:.1f}%。"]
    lines+=['','## 逐轮回放','',
        '偏差为 AMCL 初值减去 Gazebo 出生位姿，依次是地图 x、y（mm）和航向角（°）。每轮均已用 AMCL 启动日志复核实际加载的初值。点击模式名可打开 4 倍速真值回放。','',
        '| 组 | 模式 | 111 偏差 | 116 偏差 | 通过 | 进度 | 耗时 s | 最近 mm | 111 误差 mm | 116 误差 mm | 记录 |',
        '|---:|---|---|---|---|---:|---:|---:|---:|---:|---|']
    for r in trials:
        n=r['run']
        bias=lambda car:' / '.join(f"{r[f'seed{car}_{axis}']:+d}" for axis in ('x_mm','y_mm','yaw_deg'))
        video=f"[{MODES[r['mode']]}]({n}/recording.mp4)"
        link=f"[核验]({n}/audit.json) · [录包]({n}/bag/) · [真值]({n}/truth.csv)"
        if r['turn65_laser116_mm'] is not None:link+=f" · [转弯]({n}/scan-65-A.json)"
        lines.append(f"| {r['case']} | {video} | {bias(111)} | {bias(116)} | {'是' if r['passed'] else '否'} | {r['segments']}/82 | {r['sim_s']:.1f} | {r['min_center_mm']:.1f} | {num(r['error111_mm'])} | {num(r['error116_mm'])} | {link} |")
    for r in trials:
        if not r['passed']:
            lines+=['',f"**{r['run']}** {r['stop']}。未通过的检查为 {r['failed_checks']}。"]
    lines+=['','## 起步定位校正','',
        '按每台车首次静止激光拟合前、AMCL 更新后的记录时间，分别匹配最近的 Gazebo 真值帧，时间差不超过 100 ms。下表为每组四次观测（两车 × 两模式）的最大绝对误差，各列独立取最大值。','',
        '| 组 | 样本数 | 校正前位置 mm | 校正后位置 mm | 校正前航向 ° | 校正后航向 ° |','|---|---:|---:|---:|---:|---:|']
    for i in range(1,6):
        items=[(r,car) for r in trials if r['case']==i for car in (111,116) if f'after{car}_mm' in r and f'before{car}_mm' in r]
        peaks=[max((r[f'{phase}{car}_{units}'] for r,car in items),default=None) for units in ('mm','deg') for phase in ('before','after')]
        lines.append(f"| {i} | {len(items)} | "+' | '.join(f'{x:.2f}' if x is not None else '—' for x in peaks)+' |')
    lines+=['','## 复核口径','',
        '- 两种模式均使用双星二号修订后的 R4 转弯点（x = 0.990 m）和同一个执行器。串行依次放行，并行每个 CBS 步共同放行，等两车到位再进入下一步。',
        '- 放行前自动执行静止激光拟合和 AMCL 校正。仅在初始化时施加偏差，未模拟持续漂移、实际出生点偏移或实机通信干扰。Gazebo 真值只用于事后核验与视频重绘。',
        '- 耗时从首次放行批次开始至末段停车确认，包含中途对中、等待、定位复核。最近距离为同一仿真时间戳的两车车心距离，到点误差为停稳后的车心到计划目标的二维距离。',
        '- 全部 82 段完成、两车停稳、动作重叠与调度一致、车心距不低于 454.3 mm、终点误差各不超过 35 mm、R1 过门激光与地图余量至少 8 mm 等检查均须通过。每轮还检验 SQLite 录包完整性和消息计数。',
        '- 五组偏差用于覆盖不同方向和大小，每种组合只测一次。本轮结果仅代表已测试的离线情形，不能据此保证实机或所有随机误差下都能成功。']
    (root/'report.md').write_text('\n'.join(lines)+'\n',encoding='utf8')
    print('\n'.join(lines[6:21]))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--series',type=int,default=1)
    parser.add_argument('--initial',action='store_true')
    args=parser.parse_args()
    root=OUT/f'stability-{args.series:02}'
    if args.initial:
        for f in names(root):print(f.name,verify_initial(f))
    else:report(root)
