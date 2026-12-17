# Task01 Zenoh 离线验证 · 2026-12-15

在本机 Ubuntu-26.04 WSL 的 [启动目录](../../../../SupportFile/Task01_TargetSearch/Zenoh/README.md) 运行。保留原始 [证据校验清单](../Metrics/checksums.csv)，新入口及以后产生的结果独立于该清单。

| 命令或阶段 | 观察结果 |
|---|---|
| `bash r111-zenoh prepare` | Humble 依赖和编译卷可用，实机任务为 strawberry、8 间，比例 auto，使用 observations 检查，三个 launch 文件可解析 |
| 首次 `bash r111-zenoh offline` | 35 项中 21 项在 setUp 报 `FileNotFoundError: /lab/maps/arena.yaml`。归档缺少测试地图，另 14 项通过 |
| 补挂只读 [Lab7 测试地图](../../../../Lab7/7/maps/arena.yaml) 后复跑 | 归档几何和恢复测试 35/35，解码器模式通过 |
| `bash r111-zenoh offline rviz` | 同样 35/35，旧版 RViz CameraStream 接入成功，720×480 连续三帧，RTAB-Map 记录栅格，Nav2 激活，台架接收 0 条 Twist |
| 入口拒绝测试 | 错误路由身份、非交互发车、附加倒车参数及未配置的目标均被拒绝。独立断网容器验证了 Podman 运行标识和会话标签读取 |
| 工作区根目录 `python -B tools/workspace.py test lab7` | 76 + 7 + 18 项通过，单独统计 |
| 工作区根目录 `python -B tools/workspace.py test evidence` | Task01 561/561，Task02 4864/4864，09 内层 2818/2818 |
| 工作区根目录 `python -B tools/workspace.py check` | 全局检查未通过，报错集中在 Lab9 的 placement-04 缺失文件、浏览器验证和关联链接。单独复核本目录文档链接均有效 |

[验证脚本](../../../../SupportFile/Task01_TargetSearch/Zenoh/verify.sh) 在 `--network=none` 中检查仅有 lo。测试域 211、名称 tb_bench，课程路由经回环 7447 连接 17448，[静态台架](../../../../Lab7/7/blind_real/bench/fixture.py) 提供雷达、里程计、TF、编码视频和 Twist 订阅。两次通过的关键输出如下。

```text
Ready: /tb_bench/scan, /tb_bench/odom, TF and Twist.
PASS: three advancing image stamps; 720x480; frame tb_bench/camera_optical_frame
Managed nodes are active
PASS isolated Zenoh loopback pair, snapshot hardware, RTAB-Map grid, camera observations, Nav2 active, 0 Twist messages
```

断网台架同容器启动所有测试进程。未探测车端端口，未验证现场跨机连接、实际单车身份、运动、停车或全程巡查。现场多终端流程仍须按启动卡逐步核实。
