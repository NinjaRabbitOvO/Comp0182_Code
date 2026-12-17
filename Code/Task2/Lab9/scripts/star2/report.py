"""Summarize verified paired trials without combining partial executions."""
from audit import audit,read,OUT
import csv, json, sys

def phases(folder):
    with (folder/'events.csv').open() as f:
        events=list(csv.DictReader(f))
    times={name:0. for name in ('begin','orient','centering','follow')}
    for a,b in zip(events,events[1:]):
        if a['event'] in times:times[a['event']]+=(int(b['sim_ns'])-int(a['sim_ns']))/1e9
    return times

def report(serial,parallel):
    folders=[OUT/serial,OUT/parallel]
    results=[audit(f) for f in folders]
    a,b=results
    assert a['mode']=='serial' and b['mode']=='parallel'
    assert a['controller_sha256']==b['controller_sha256']
    for name in ('seeds.json','plan.json'):
        s,p=[read(f/name) for f in folders]
        if name=='plan.json':
            s.pop('mode')
            p.pop('mode')
        assert s==p
    lines=['# 双星二号 · Gazebo 双车交换','',
           '116 从 R8 出发去 R1，111 从 R1 出发去 R8。两次独立启动断网 Gazebo，使用同一份出生位姿、AMCL 初值、控制器和路线。按串行、并行顺序运行。','',
           '[并排视频](comparison.mp4) · [串行录像]('+serial+'/recording.mp4) · [并行录像]('+parallel+'/recording.mp4) · [对照数据](comparison.csv)','',
           '视频根据录制的 Gazebo 真值重绘，4 倍速。两侧从首次放行批次开始同步，先结束的一侧停在终点。无 GUI 录屏。','',
           '| 指标 | 串行 | 并行 |','|---|---:|---:|']
    def row(label,fn):
        lines.append('| '+label+' | '+' | '.join(fn(v) for v in results)+' |')
    row('执行与事后核验',lambda v:'通过' if v['passed'] else '未通过')
    row('完成的单车段数',lambda v:str(v['arrivals'])+'/82')
    row('仿真耗时（秒）',lambda v:f"{v['elapsed_sim_s']:.1f}")
    row('实际计时（秒）',lambda v:f"{v['elapsed_wall_s']:.1f}")
    row('同时平移（秒）',lambda v:f"{v['motion_s']['both']:.1f}")
    row('最近车心距（毫米）',lambda v:f"{v['min_truth_centres_m']*1000:.1f}")
    row('最近时刻（仿真秒）',lambda v:f"{v['min_truth_at_s']:.1f}")
    row('AMCL 估计最近车心距（毫米）',lambda v:f"{v['min_estimated_centres_m']*1000:.1f}")
    for k,car in (('B','111'),('A','116')):
        row(car+' 最终位置误差（毫米）',lambda v:f"{v['truth_final_errors_m'][k]*1000:.1f}")
        row(car+' 过 R1 最小激光余量（毫米）',lambda v:f"{v['door'][k]['min_padded_laser_m']*1000:.1f}" if k in v['door'] else '未到达')
    row('原始记录',lambda v:f"[核验]({v['folder']}/audit.json) · [录包]({v['folder']}/bag/) · [真值]({v['folder']}/truth.csv) · [事件]({v['folder']}/events.csv)")
    for f,v in zip(folders,results):
        v['phase_times']=phases(f)
    if a['passed'] and b['passed']:
        delta=a['elapsed_sim_s']-b['elapsed_sim_s']
        lines+=['',f"两轮都在无人工接管的情况下完成。并行比串行节省 {delta:.1f} 仿真秒（{delta/a['elapsed_sim_s']*100:.1f}%）。每种模式各一轮，尚不能估算重复成功率或推断实车表现。"]
    for key,title in [('begin','放行前定位核对'),('orient','转向与分段复核'),('centering','门外自动对中'),('follow','路径跟踪与停车确认')]:
        if key=='begin':lines+=['','| 分段耗时（仿真秒） | 串行 | 并行 |','|---|---:|---:|']
        row(title,lambda v:f"{v['phase_times'][key]:.1f}")
    lines+=['','## 复核口径','',
        '- 41 个 CBS 步。串行按 116、111 依次放行，并行每步一起放行，两车均停稳才推进。两版沿用同一条共线路线。R4 转弯点相对原 HTML 预览向右平移约 75 mm 到 x = 0.990 m，向北接回门中线。重新检查的规划最近车心距为 479.9 mm。',
        '- 从首次放行批次开始到末段停车确认。包括停稳复核、转向、等车与自动对中，排除容器启动与录包收尾。仿真时间来自 ROS 仿真时钟，实际计时来自控制机。约每 0.1 仿真秒计算真值位移，两车平移速度均超过 5 mm/s 的时间计入同时平移。',
        '- 运动使用 AMCL、里程计和静止激光拟合校正，直线路段经 Nav2 FollowPath 和碰撞监控执行。接近目标时主动取消前视路径并核验停车。Gazebo 真值单独记录，只用于回放和事后核验。',
        '- 最近距离取同一仿真时间戳的两车车心欧氏距离。最终误差取停稳后车心到对方计划起点的二维距离。执行保护线为 454.3 mm，规划下限 470 mm，最终误差上限 35 mm。R1 激光余量按 30 cm 加宽正方形外廓计算，下限 8 mm。',
        '- 两车指令归零、终点停稳、R1 自动对中、门区姿态与净空均参与核验。完整判据和每轮数据见 audit.json。']
    lines+=['','## 试跑记录','',
        '首轮串行使用 x = 0.947 m 的转弯点。116 在第 65 次放行于 R4 墙角转向时，[激光帧复核](serial-01/stop-scan.json) 显示加宽外廓余量降至 7.78 mm，触发 8 mm 保护，两车停车。保留[首轮回放](serial-01/recording.mp4)。后续调整两车共用转弯点并重新开始，未调低保护阈值。首轮不计入完成用时对比。']
    for f in sorted(OUT.glob('*-*/result.json')):
        if f.parent not in folders:
            result=read(f)
            lines+=['',f"另存轮次 [{f.parent.name}]({f.parent.name}/result.json) 完成 {len(result['arrivals'])} 段。{result['failure'] or ''}"]
    (OUT/'comparison.md').write_text('\n'.join(lines)+'\n',encoding='utf8')
    with (OUT/'comparison.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.writer(f)
        w.writerow('run,passed,sim_s,wall_s,both_translating_s,min_center_mm,err111_mm,err116_mm'.split(','))
        for v in results:
            w.writerow([v['folder'],v['passed'],v['elapsed_sim_s'],v['elapsed_wall_s'],v['motion_s']['both'],
                        v['min_truth_centres_m']*1000,*[v['truth_final_errors_m'][k]*1000 for k in ('B','A')]])

if __name__=='__main__':report(*sys.argv[1:])
