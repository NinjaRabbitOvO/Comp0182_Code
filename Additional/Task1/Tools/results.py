"""Build the Chinese report from archived event and acceptance data."""
from pathlib import Path
import csv, json, statistics
base=Path(__file__).resolve().parents[1]
def read(p): return json.loads((base/p).read_text(encoding='utf-8'))
def csvdata(p):
    with (base/p).open(encoding='utf-8-sig') as f: return list(csv.DictReader(f))
runs=read('Metrics/runs.json')
rooms=csvdata('Metrics/rooms.csv')
sim=['S'+str(i) for i in range(1,7)]
real=['H1','H2']
assert len(csvdata('Metrics/video-check.csv'))==30 and all(r['passed']=='True' for r in csvdata('Metrics/video-check.csv'))
assert sum(runs[i]['independent'] for i in sim)==5 and runs['S4R']['independent']
assert sum(r['method']=='indoor' and r['run'] in sim for r in rooms)==18
out=[]
def line(t=''):out.append(t)
def link(t,p):
    assert (base/p).exists(), p
    p=(base/p).resolve().relative_to(base).as_posix()
    return f'[{t}]({p})'
fruit={'strawberry':'草莓','apple':'苹果','banana':'香蕉'}
walls={'N':'北','E':'东','S':'南','W':'西','':''}
line('# 04　运行结果和证据')
line("""
## 六组不同场景的仿真

六组同时运行，每组独立建图。六组选了不同出生房和停车房，每种目标水果出现两次。表中的“苹果在 R3 东”表示苹果牌在 R3 的东墙。墙向按场地坐标给出。""")
line()
line('| 轮次 | 起点 | 香蕉 7 | 苹果 23 | 草莓 42 | 目标 → 停车房 | 巡查总秒 | 进场秒 | 日志墙钟秒 | 独立验收 |')
line('|---|---|---|---|---|---|---:|---:|---:|---|')
for k in sim+['S4R']:
    a=runs[k];b={r['marker']:r['room']+walls[r['wall']] for r in rooms if r['run']==k and r['marker']}
    line(f"| {k} | {a['start']} | {b['7']} | {b['23']} | {b['42']} | {fruit[a['target']]} → {a['goal']} | {a['elapsed_s']:.1f} | {a['approach_s']:.1f} | {a['wall_log_s']:.2f} | {'通过' if a['independent'] else '停车采样不全'} |")
line()
line(f"**首轮 S1–S6。** 48 个首次扫完位置都落在预期房间，18 块牌的 ID 和归属全部正确，均有室内确认。每轮都在八房与三牌齐全后进入停车阶段。六轮均无途中路径等待，报告停车 6/6，通过独立验收 5/6。总时长平均 {statistics.mean(runs[k]['elapsed_s'] for k in sim):.1f} 仿真秒，范围 681.5–718.6 秒。")
line("""
**S4 的证据缺口。** [巡查日志](Evidence/SIM/case-4/survey.log)写入 R6 已停车，但[外部采样](Evidence/SIM/case-4/failure.json)执行时发生 SIGABRT，无法据此验证停车后的位移。S4R 保留相同场景和巡查逻辑，测量工具增加重试，重新跑完全程后通过。[补测复核](Evidence/SIM/repeat-4-audit.json)显示目标确为 R6。计入补测后，6 种场景各有一次完整通过记录。补测不加入首轮均值，也不额外算作第七种场景。

总秒和进场秒使用仿真时钟，前者从首次有效 surveying 到结束，后者从首次 survey_complete 到结束。日志墙钟秒从 survey.log 首条带时戳的记录到 PARKED，含启动等待，不含视频导出。部分仿真启动事件为 0，原汇总从 0 计时，因此和本表有差异。并行运行的用时不能直接相加推算实验耗时。

[原汇总](Evidence/SIM/results.json) · [逐轮数据](Metrics/runs.csv) · [逐房扫描与读牌时间](Metrics/rooms.csv) · [各视角帧记录](Metrics/readings.csv) · [全部等待区间](Metrics/waits.csv)

## 两次历史实机运行

两轮均使用 tb_111，目标是草莓。现场布置为 R1 香蕉、R2 苹果、R3 草莓。两轮都早于本次待测代码快照，不能用作新版实机验收。

| 轮次 | 日期与记录起点 | 覆盖 | 已确认标牌 | 巡查总秒 | 其中异常等待秒 | 最终结果 |
|---|---|---|---|---:|---:|---|
| H1 | 12 月 11 日 11:02:49 | 8/8 | 3/3 | 990.185 | 37.281 | 人工推车脱困后到 R3 |
| H2 | 12 月 11 日 16:07:25 | 7/8 | 2/3 | 1411.842 | 9.751 | R1 漏牌，R4 未扫，人工中断 |

**H1 的关键时刻。** 第 121.706 秒确认 R2 苹果，430.755 秒确认 R3 草莓，801.008 秒在 R1 确认香蕉。829.442 秒进入停车阶段，余下 160.743 秒内，进场受阻触发 17 次显式路径等待，共 35.772 秒。其余时间还包括转向、移动和重新规划。最终地图坐标约为 (1.995, −0.828) m。人员推车由现场反馈确认，日志本身不能判别外力。目标选择正确，不能计为全自主完成。

**H2 的关键时刻。** 第 353.902 秒确认苹果，444.137 秒确认草莓。582.433 秒扫完 R1 时仍缺香蕉的有效证据。门槛附近 8 帧中有 7 帧检出 ID 7，均因太靠边缘被拒，最小边距只有 0.4%，低于 3.5% 下限。最长帧间隔 999 ms，不能只凭这个间隔把漏牌归因于网络。最终只有七个房间完成扫描，程序未进入停车阶段。路线中多余的行驶和补扫不属于显式等待，因而等待数值很小也可能耗时很久。[原实机复盘](Evidence/REAL/20261211-160725-746520/run-review/巡查复盘.md) · [现场时间线](Evidence/REAL/20261211-160725-746520/run-review/timeline.csv) · [后续离线回放](Evidence/SIM/field-log-replay.json)

## 逐轮路线和视频

图中每个数字对应首次扫完该房的顺序。蓝线为巡查，橙线为目标进场，S 为首个有效采样，P 为报告停车，X 为任务中断。右列显示最终读牌结果。地图坐标系随每轮 SLAM 初始化变化，不能直接跨轮比较。仿真另给出 Gazebo 世界坐标，单位为米。
""")
for k in real+sim+['S4R']:
    a=runs[k];d=Path(a['evidence']);f=d.parent
    label='实机' if k in real else a['start']+' 出发'
    line(f"### {k}　{label} · {fruit[a['target']]} · {a['outcome']}")
    line()
    line('首次扫完顺序为 '+a['sequence']+'。'+('随后返回 '+a['goal']+'。' if a['state']=='parked' else '未进入停车。'))
    line()
    line(f"![{k} 路线及各房读牌时刻](Routes/{k}.svg)")
    line()
    line(f"[中文路线图](Routes/{k}.svg) · [English route map](Routes/EN/{k}.svg)")
    line()
    if a['independent']:
        line(f"外部验收记录的停车坐标为 ({a['final_gazebo_xy'].replace(' / ', ', ')})，间隔约 1 秒位移 {a['delta_mm']:g} mm，两次均在 {a['goal']} 内。")
        line()
    line(' · '.join(link(n,d/p) for n,p in [('建图 6×','mapping-6x.mp4'),('轨迹 6×','motion-6x.mp4'),('终图','rooms.png'),('事件日志','motion-events.jsonl'),('位姿','motion.csv'),('观测','observations.jsonl'),('房间结论','survey.json')]))
    line()
    if k not in real:
        line(' · '.join(link(n,f/p) for n,p in [('预设布局','scenario.json'),('任务日志','survey.log'),('导航日志','nav.log'),('相机日志','camera.log'),('外部采样','failure.json' if k=='S4' else 'acceptance.json')]))
        line()
line("""## 相同场景的前一版

测试前后逐个比对了 scenario.json 和 scene-task.yaml。B1–B6 对应 S1–S6。前一版 4/6 报告停车，其中 3/6 通过包括首次入房在内的全部外部检查。B1、B2 超过约 20 分钟后被中断，时间表示观察到中断为止。""")
line()
line('| 基线 | 房 / 牌 | 总秒 | 等待秒 | 结果 | 原始记录 |')
line('|---|---|---:|---:|---|---|')
for i in range(1,7):
    k=f'B{i}';a=runs[k];d=Path(a['evidence'])
    urls=' · '.join(link(n,d/p) for n,p in [('建图','mapping-6x.mp4'),('路径','motion-6x.mp4'),('事件','motion-events.jsonl'),('日志','../survey.log')])
    line(f"| {k} | {a['rooms']} / {a['signs']} | {a['elapsed_s']:.1f} | {a['wait_s']:.1f} | {a['outcome']} | {urls} |")
line("""
B3 首次 R3 采样的 y 坐标为 2.22328 m，离验收下界 2.225 m 差 1.72 mm。最终停车位置通过，首次进房仍按原边界记为未通过。[原始采样](Evidence/Baseline/case-3/acceptance.json)

## 早期课程任务

| 测试 | 核验内容 | 墙钟秒 | 原始记录 |
|---|---|---:|---|
| 已知地图换牌，A 点复测 | 先后读到苹果、香蕉、草莓，回第二间停香蕉 | 117.87 | [日志](Evidence/Lab7/Task2/original-a-repeat/mission.log) · [位姿与帧](Evidence/Lab7/Task2/original-a-repeat/verified.json) |
| 已知地图换牌，右下起点 | 同一顺序读齐，回第二间，停车位置误差 0.089 m，朝向误差 0.148 rad | 137.60 | [日志](Evidence/Lab7/Task2/lower-right/mission.log) · [位姿与帧](Evidence/Lab7/Task2/lower-right/verified.json) |
| 换侧墙和新水果 | 读到香蕉、苹果和梨，回第三间停梨 | 120.91 | [日志](Evidence/Lab7/SideWall/mission.log) · [验证](Evidence/Lab7/SideWall/verified.json) |
| 盲搜草莓 | 起步只见苹果，最终确认 ID 42，记录观察位姿 (0.647, −1.250, −0.480) | 94.10 | [搜索日志](Evidence/Lab7/Blind/task3-fixed-strawberry.log) · [超时对照](Evidence/Lab7/Blind/task3-fixed-timeout.log) |

三房用时从 MISSION START 到 PASS，盲搜从搜索开始到 FOUND。盲搜只要求确认目标，不计入八房停车成绩。三房的房号属于早期布局，不能与后来八房的 R 编号互换。

## 可复查性

最新六组中四组的导航日志出现过 TF 请求时刻超出最新可用变换的告警，合计 348 次，最大差值 21 ms。六组都没有记录停车路径等待，但不能由此推断运行中没有告警。[逐轮统计](Evidence/SIM/results.json)

[视频校验](Metrics/video-check.csv)覆盖 15 轮、每轮两种回放，30 个文件均可逐帧解码，帧数与声明一致。视频完整性仅说明文件可读。运行判定另取任务事件、房间报告、预设牌位和外部验收。每个新场景只做一轮主测，不能据此推断长期成功率。
""")
(base/'04_运行结果.md').write_text('\n'.join(out),encoding='utf-8')

