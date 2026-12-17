# 双星三号正式版 03 · 启动手册

[版本首页](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/README.md) · [本批报告](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Lab9/results/twin-star-3/stability-03/README.md) · [课程 M3](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Lab9/README.md)

每个终端都打开 **Windows PowerShell**，先运行这一行。脚本会调用 Ubuntu-26.04 WSL，无需 SSH 或手动进入 WSL 家目录。

```powershell
Set-Location 'D:\DevCode\UCL_COMP\COMP0182\SupportFile\Task02_CBS\09_TwinStar3_Release'
```

## A　复现正式 Gazebo 版本

**不启动网桥，只需一个终端。** 当前环境为 Windows x64 Python 3.14、WSL Ubuntu-26.04、WSLg 及本机 Podman 镜像 `localhost/comp0182-lab7:humble`。镜像 ID 为 `f87a206d9bc4a5a232ad65b97d887254121ce4fa526641abff7baf32b75e2c14`。镜像本体不在归档中。仿真容器固定 `--network=none`、域 203、仅回环通信。

### 首次检查

```powershell
python -B sim.py check
wsl.exe -d Ubuntu-26.04 --exec podman image inspect localhost/comp0182-lab7:humble --format '{{.Id}}'
```

校验发布文件、计划、控制器和离线测试。若缺文件或哈希不符，请恢复原始文件。现有录包可另用 `python -B QA/verify.py` 核查。校验只查归档清单，后续新结果不会被当作原始证据。

### 单次演示

先运行正常场景。脚本自动启动 Gazebo、地图、AMCL、Nav2、RViz、录包和执行器。无需在 RViz 手动设初始位姿。

```powershell
python -B sim.py normal --rviz
```

结束后运行延迟场景。观察 111 到 C 后多停 5 秒，以及 116 在 W 等待 111 清场。

```powershell
python -B sim.py delay --rviz
```

去掉 `--rviz` 可无界面执行。单次演示使用默认初值。两条命令只移动仿真模型，结束后自动核验，通过时生成 recording.mp4。终端打印新目录，首次通常为 Lab9/results/twin-star-3/normal-02 或 delay5-02。以 audit.json 的 passed 和最终退出码为准。不要再另开 make sim 或第二套导航。

### 重做五组配对测试

```powershell
python -B sim.py batch
```

本命令自动选用未占用的批次号，从 stability-04 起。10 个无界面实例间隔 8 秒启动，包含此前五组定位偏差，每组正常和延迟各一次。机器资源紧张时可改用 `python -B sim.py batch --jobs 2`。保留每次原始尝试，批次完成后自动核验、生成统计、SVG 和 MP4。首次运行已录好的视频可直接从[03 报告](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Lab9/results/twin-star-3/stability-03/README.md)打开。

## B　111 和 116 现场只读联调

**需要先启动网桥。** 使用三条独立的前台网桥进程。WSL 主机运行 Linux 路由端，Windows 分别从 111 和 116 读取数据。控制机域 184 运行本地地图、双 AMCL 和 RViz。程序不会更改机器人、发速度或发送导航目标。不要同时运行旧的控制网桥、旧 AMCL 或历史实车执行器。

以下采用上次设备分配。先核对现场仍是 tb_111、192.168.0.111、域 111 和 tb_116、192.168.0.116、域 116，控制域 184 及端口 18471 可用。分配改变时不要套用旧配置。两台机器人应已在发布激光、里程计和 TF。使用现场允许的机器人网络。脚本自动读取 WSL eth0 IPv4 和 Windows 192.168.0.x 网卡。如果有多个网卡，在 111 和 116 命令末尾分别加 `--local-ip` 和本机连接机器人 Wi-Fi 的 IPv4 地址。

| 终端 | 按顺序执行 | 下一步条件 |
|---|---|---|
| 1 | `python -B field.py router` | 保持打开，等待 WSL 路由端监听 18471 |
| 2 | `python -B field.py 111` | 保持打开，观察 111 网桥连接 |
| 3 | `python -B field.py 116` | 保持打开，观察 116 网桥连接 |
| 4 | `python -B field.py sensors` | 等待两车 scan、odom 和 odom 到激光的 TF 检查通过，再复用这个终端 |
| 4 | `python -B field.py amcl --map '现场批准地图.yaml 的完整路径'` | 替换引号内容。控制机只读挂载该目录，地图图像使用同目录相对路径。等待地图和两个 AMCL 均激活，保持终端打开 |
| 5 | `python -B field.py monitor` | 持续写入 Work/wall-check.json，保持打开 |
| 6 | `python -B field.py rviz111` | 在 SET-POSE-111 窗口给 111 设置实际车心和朝向 |
| 7 | `python -B field.py rviz116` | 在 SET-POSE-116 窗口给 116 设置实际车心和朝向 |
| 8 | `python -B field.py status` | 查看两车在同一 map 下的坐标、TF 年龄、激光帧数和墙面拟合 |
| 9（可选） | `python -B field.py record` | 如需记录初始定位，在设置两车姿态前启动。按 Ctrl+C 正常结束，输出在 Work/static-时间戳 |

如果现场确认使用归档中的等比地图，终端 4 的 AMCL 命令可直接用下行。其他情况须替换为批准的实测地图。

```powershell
python -B field.py amcl --map '.\Lab8\8\maps\field-320x300\field.yaml'
```

- 只检查桥接白名单、不连设备时运行 `python -B field.py check`。Windows 端只读取各自的 scan、odom、/tf 和 /tf_static。地图由控制机发布。速度、导航目标、机器人初始位姿均不跨网桥下发。
- 两个窗口都显示两车。用 **2D Pose Estimate** 从实际车心向车头方向拖动。上次布置为 111 在 S2/R1、116 在 S1/R8，实际位置和朝向以现场为准。若地图可见但 TF 不通，先确认两车初始位姿都已发到对应窗口，再查看 monitor 和 status。
- status 检查有地图、两车各至少 10 帧近期激光和 TF 年龄绝对值小于 2 秒。还要人工检查激光是否贴合墙面、车心与朝向是否正确，尤其是 R1 门口。该结果不构成运动许可。
- Windows 端连不上时先看终端 1 的地址、本机网卡、WSL eth0 和终端 2、3 的日志。不要把旧配置文件直接传给网桥。Linux 版网桥需要 WSL 主机运行库，已确认旧 Humble 镜像内运行会缺少 GLIBC_2.38。
- 收尾时先停止录包，关掉 RViz，再对 monitor、AMCL、两个 Windows 客户端和路由端依次按 Ctrl+C。这里的退出顺序仅适用于只读观察。

## C　待实测范围

按 [Lab 9 M3](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Lab9/README.md) 核对现场分配、地图、实测起终点、允许区域和停车流程。经现场放行后先完成单车 A1 → B1 读牌检查，再准备 Challenge 2。现场两车交换需要按本次共同坐标系和实测位姿重新规划 CBS，核查实际门宽、外廓和放行顺序，适配实车控制、监测与停车链路后再低速验证。

**本包能直接启动仿真和只读联调。尚无经验证的三号实车运动入口。** 不要将三号仿真 schedule、仿真时钟、tb_lab8_a / tb_lab8_b 名称或历史 run_once.py 直接用于实车。
