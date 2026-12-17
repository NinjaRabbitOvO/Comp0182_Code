# R1 自动对中离线复测

left / right 分别为左偏 24 mm 朝左 18°、右偏 24 mm 朝右 18°，从第 35 次放行开始，共 8 段。full 从原始 R8/R1 起点开始，共 42 段。误差为 116 的 AMCL 初值减 Gazebo 出生位姿，111 在每轮均参与执行。

| 场景 | AMCL 误差 (x mm, y mm, °) | 双车通过 | 最小激光余量 mm | 最小地图余量 mm | 各轮记录 |
|---|---|---:|---:|---:|---|
| full | (-10, 5, -4) | 1/1 | 39.3 | 25.8 | [42 段](full_bias+1_r13/result.json) |
| full | (0, 0, 0) | 1/1 | 35.6 | 24.8 | [42 段](full_bias+0_r13/result.json) |
| left | (-10, 5, -4) | 2/2 | 19.8 | 28.0 | [8 段](left_bias+1_r10/result.json) / [8 段](left_bias+1_r9/result.json) |
| left | (0, 0, 0) | 2/2 | 23.9 | 24.8 | [8 段](left_bias+0_r10/result.json) / [8 段](left_bias+0_r9/result.json) |
| left | (10, -5, 4) | 2/2 | 25.5 | 26.3 | [8 段](left_bias-1_r10/result.json) / [8 段](left_bias-1_r9/result.json) |
| right | (-10, -5, -4) | 2/2 | 26.5 | 31.1 | [8 段](right_bias-1_r10/result.json) / [8 段](right_bias-1_r9/result.json) |
| right | (0, 0, 0) | 2/2 | 26.3 | 31.9 | [8 段](right_bias+0_r10/result.json) / [8 段](right_bias+0_r9/result.json) |
| right | (10, 5, 4) | 2/2 | 27.6 | 30.6 | [8 段](right_bias+1_r10/result.json) / [8 段](right_bias+1_r9/result.json) |

入门场景共 12 轮。116 门外停稳时的真值最大横偏 6.2 mm、最大角偏 1.2°。111、116 的最大真值终点误差分别为 25.1、24.4 mm。

| 整场记录 | 完成段数 | 用时 s | 最小真值车心距 m | 111 真值终点误差 mm | 116 真值终点误差 mm |
|---|---:|---:|---:|---:|---:|
| [full_bias+0_r13](full_bias+0_r13/verification.json) | 42/42 | 417.3 | 0.516 | 21.2 | 25.7 |
| [full_bias+1_r13](full_bias+1_r13/verification.json) | 42/42 | 414.2 | 0.517 | 20.8 | 25.6 |

### 之前的整场试验

| 记录 | 完成段数 | 结果 |
|---|---:|---|
| [full_bias+0_r11](full_bias+0_r11/result.json) | 9/42 | RuntimeError('Exit turn has insufficient setback') |
| [full_bias+0_r12](full_bias+0_r12/result.json) | 9/42 | RuntimeError('tb_lab8_b laser clearance exhausted') |
| [full_bias+0_r2](full_bias+0_r2/result.json) | 42/42 | 未通过事后真值核验 |
| [full_bias+0_r4](full_bias+0_r4/result.json) | 42/42 | 通过真值核验 |
| [full_bias+0_r6](full_bias+0_r6/result.json) | 42/42 | 通过真值核验 |
| [full_bias+0_r8](full_bias+0_r8/result.json) | 34/42 | RuntimeError('tb_lab8_a beyond route tolerance') |
| [full_bias+0_r9](full_bias+0_r9/result.json) | 1/42 | RuntimeError('Rejected path') |
| [full_bias+1_r11](full_bias+1_r11/result.json) | 20/42 | RuntimeError('Start mismatch after stationary R4 approach check') |
| [full_bias+1_r12](full_bias+1_r12/result.json) | 42/42 | 通过真值核验 |
| [full_bias+1_r2](full_bias+1_r2/result.json) | 0/42 | LookupException('"map" passed to lookupTransform argument target_frame does not exist. ') |
| [full_bias+1_r3](full_bias+1_r3/result.json) | 39/42 | RuntimeError('FollowPath result 6') |
| [full_bias+1_r4](full_bias+1_r4/result.json) | 15/42 | RuntimeError('FollowPath result 6') |
| [full_bias+1_r6](full_bias+1_r6/result.json) | 27/42 | RuntimeError('tb_lab8_a laser clearance exhausted') |
| [full_bias+1_r8](full_bias+1_r8/result.json) | 42/42 | 通过真值核验 |
| [full_bias+1_r9](full_bias+1_r9/result.json) | 13/42 | RuntimeError('FollowPath result 6') |

两项余量均指 116 位于门区时的最小值。激光余量相对 30 cm 加宽外廓；地图余量按原 14° 偏航包络计算。两项下限都是 8 mm。初始估计有偏差时先在静止状态进行激光匹配，保持 25 mm 起点验收条件。

第 35 次放行轮到 116 时，111 原地等待。116 在门外转向、朝中心线横移、停稳，再转向 R1。静止时用多帧激光与墙面配准来校正 AMCL。对中指令经过 Nav2 速度平滑器、碰撞监测和串行执行器的速度许可，门内直行继续使用 FollowPath。横偏 ≤10 mm、角偏 ≤4° 才交还路径跟踪。整个对中过程要求定位车心 y < 1.800 m，门区从 1.807 m 开始。

整场执行在每段放行前停稳校核活动车辆的定位，第 35 段由专门的对中流程完成。111 离开 R1，在旧的门外禁转边界外分段转向，转动间歇停车匹配墙面；驶向 R8 时，累计行驶 0.45 m 或转角超过 45° 也触发定位复核。116 在 R4 旁的转弯点向通道中部移约 60 mm。所有米制线段重新验证墙距、车距及 CBS 放行顺序，第 35–42 段的目标与局部试验一致。

静止配准遇到传感器过期时，两车速度持续置零。只有所有原检查恢复通过、双车里程计连续 0.35 s 确认停稳，才继续；3 s 内无法恢复便结束执行。行驶中继续使用原有的立即停车逻辑。

通过要求涵盖全部预定放行、两车无速度指令重叠、最终均零指令、两车真值目标误差均 ≤35 mm、对中时 111 真值移动 ≤25 mm，以及 116 在门外摆正后真值横偏 ≤10 mm、角偏 ≤4°。同时核对真值轨迹的两车中心间距、门内朝向及地图外廓余量。真值只用于事后审核。

从仓库根目录复现入门组：`python -B Lab9/scripts/offline_r1/test_alignment_sim.py --bias 0 -1 1 --rep 101`。整场组使用 `--sides full --bias 0 1 --rep 101`。编号须选择新的轮次，以保留之前的录包。

[逐轮 CSV](trials.csv) 包含初始化失败、早期版本及真值指标。每个目录保留策略快照、出生与定位初值、对中事件、轨迹和录包。
