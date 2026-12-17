# Lab 8 双机器人并发执行记录

同一份 CBS 计划在远端 MscIoT 的 Gazebo 中完成了正常和延迟两组并发运行。两次均确认 20 次移动和两个最终目标，保留了 RViz 运行日志、完整 rosbag、执行器快照和逐时刻反馈。

| 方案 | 场景 | 执行器墙钟耗时 | 最小观测中心距 | 两车同时平移的采样时长 |
|---|---|---:|---:|---:|
| 串行，历史记录 | 正常 | 260.2 s | 0.484 m | — |
| 并发，本次 | 正常 | 172.9 s | 0.483 m | 58.2 仿真秒 |
| 串行，历史记录 | B 在第 6 步延迟 5 仿真秒 | 261.5 s | 0.472 m | — |
| 并发，本次 | 同上 | 179.2 s | 0.477 m | 58.9 仿真秒 |

相对各自的串行记录，正常场景节省 87.3 s（33.6%），延迟场景节省 82.3 s（31.5%）。每格是一轮完成运行。耗时从执行器开始预检算到最后一次到达确认，间距从运行期间的地图 TF 采样取得。两版使用相同的 0.4243 m 规划中心距、约 0.4443 m 执行保护距离，以及 0.03 m 的 Nav2 目标容差。

## 观察通道交接

第 1–4、8–10 步同时派发 A 和 B。两段线段之间的最小距离覆盖任意相对进度，派发还额外预留 0.14 m 给轨迹跟踪偏差。运行时继续检查两车的实测间距和跟踪偏差。第 5、6 步 A 在 (8,7) 等待。第 7 步的两段路径较近，先让 B 前进一步并确认停稳，再放 A 进入 (8,8)。B 到达终点后继续占位。

延迟回放使用 6 倍仿真速度。约在视频的 10.1 s，B 在 (8,8) 开始等待；约 10.9 s，B 获准离开；约 15.1 s，A 获准进入。CSV 记录的注入区间是 5.0 仿真秒，其中 A 的最高线速度小于 0.000001 m/s。两车同时平移的统计只累计同一并发动作组内相邻采样均显示两车线速度大于 0.015 m/s、里程计与仿真时钟差均在 0.15 s 以内、采样间隔不超过 0.15 s 的区间。

| 录制 | 结果 | 本地文件 |
|---|---|---|
| 正常，第一次 | 第 2 步因 B 超过初版固定 7 cm 的跟踪偏差限制而中止。随后改为检查线段间距减去两车合计跟踪偏差是否仍满足保护距离 | [运行日志](gazebo-concurrent-normal-1796830570/execution.log) · [轨迹视频](gazebo-concurrent-normal-1796830570/motion-6x.mp4) · [rosbag](gazebo-concurrent-normal-1796830570/bag) |
| 正常，第二次 | 导航生命周期服务在运动前响应超时，未派发动作 | [运行日志](gazebo-concurrent-normal-1796830677/execution.log) · [rosbag](gazebo-concurrent-normal-1796830677/bag) |
| 正常，第三次 | 两车到达，46,416 条录包消息 | [轨迹视频](gazebo-concurrent-normal-1796830726/motion-6x.mp4) · [rosbag](gazebo-concurrent-normal-1796830726/bag) · [指标](gazebo-concurrent-normal-1796830726/analysis.json) |
| B 延迟 | 两车到达，47,760 条录包消息 | [轨迹视频](gazebo-concurrent-delayed-1796830931/motion-6x.mp4) · [rosbag](gazebo-concurrent-delayed-1796830931/bag) · [指标](gazebo-concurrent-delayed-1796830931/analysis.json) |

视频由录制的地图 TF 和里程计重绘。四份 rosbag 均核对过远端和本地 SHA-256，SQLite 完整性和消息数均通过检查。两次成功运行的执行器快照相同。历史基线见[串行正常日志](gazebo-normal-final.log)和[串行延迟日志](gazebo-delayed.log)。

## 在远端复现

在远端图形桌面打开终端，先结束先前的实验仿真，从课程目录运行以下命令。每次启动独立的仿真、定位、导航和 RViz，录包收到时钟、TF 和双车里程计后才开始执行；结束时会关闭本轮启动的进程。

```bash
cd ~/lab8-extension.X7bPrDFo
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
source .env
python3 -u record_concurrent_comparison.py normal --executor concurrent --record --rviz
python3 -u record_concurrent_comparison.py delayed --executor concurrent --record --rviz
```

每次输出会显示新的 results 目录。远端的 record_concurrent_comparison.py 对应本地的 [run_gazebo_check.py](run_gazebo_check.py)。已手动启动四个仿真终端时，第五个终端可直接运行 [execute_concurrent_schedule.py](../scripts/execute_concurrent_schedule.py)，延迟场景追加 `--delay B 6 5`。原始串行入口仍为 [execute_schedule.py](../scripts/execute_schedule.py)。
