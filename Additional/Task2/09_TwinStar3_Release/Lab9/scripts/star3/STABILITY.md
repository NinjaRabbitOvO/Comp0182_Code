# 双星三号配对复测

本批复用二号 stability-01 的五组 AMCL 初值偏差。固定 Gazebo 出生位姿和地图。批次启动前对照三号 normal-01 和 delay5-01，核验控制器、执行器、门区策略、调度和完整计划。测试使用 Podman 回环隔离网络和无界面 Gazebo。不同实例不共享 ROS 图或 Gazebo master。不会启动实车链路。

## 02 批次起的启动顺序

1. 同时确认两台仿真车生成成功。在容器的临时目录中关闭五个生命周期管理器的自动启动，保留原有节点和参数。原始 Lab 8 文件只读。
2. 等待仿真钟、双车激光和里程计。先启动地图管理器并核对地图尺寸、坐标系和分辨率，再分别启动双车 AMCL。取得两条 map 到 base_footprint 的 TF 后，依次启动两个 Nav2 管理器。
3. 查询 9 个节点的实际状态。地图服务器和两套 AMCL、控制器、速度平滑器与碰撞监控均须 active。检查两条 TF 时间戳继续推进、传感器消息新鲜且两个 FollowPath 服务端可用。之后才进入原有录包和执行段。
4. 只读状态超时允许再查一次。每次完整预检最多 90 秒。预检失败时只清理本次启动的定位和导航进程组，确认退出后自动重建一次。第二次失败、清理失败或检测到 STOP 都会中止。执行器启动后不再进入任何重试循环。

每轮 startup.json 保存尝试次数和退出状态。gate.log 保存时序、9 个状态和 TF 时间戳。若重建，第二次日志存入 boot-2，第一次日志留在原目录。原始 01 批次的运行脚本和日志仍保留在各轮目录。

## 03 批次起的转弯点

两车共用的 (11,14) 格点在执行地图上从 (1.315,1.750) 调到 (1.315,1.700) m。通往 C 和下方弯点的三处中间点按直线重新分配。转弯仍在原 CBS 格内。batch.py 会用零偏移重建旧计划并和 02 的输入比对，再校验新计划、启动脚本和控制器。新批次在根目录保存 plan.json，manifest.json 记录其校验值。历史基准保留在 twin-star-3/plan.json，当前计划另存为 twin-star-3/plan-setback.json。

## 复现步骤

在 Windows 的 COMP0182 根目录运行。要求见 [三号说明](../../../../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Lab9/scripts/star3/README.md)。以下用新编号 04，已记录的 01–03 均保留。同一编号不覆盖。

```powershell
python -B Lab9/scripts/star3/plan.py
python -B Lab9/scripts/star3/test_star3.py
python -B Lab9/scripts/star3/test_preflight.py
python -B Lab9/scripts/star3/batch.py check
python -B Lab9/scripts/star3/batch.py all --series 4 --jobs 10
```

02 和 03 使用单个批处理，每隔 8 秒启动一个实例，上限 10 个并发。01 使用 first、second 两个进程，每个进程内错开 8 秒。若需核对初始位姿，可以在各 AMCL 日志写出后调用下列命令。

```powershell
python -B Lab9/scripts/star3/series.py --series 4 --seeds-only
```

需要单独验证恢复逻辑时运行以下演练。脚本另建 boot-drill 目录，截断执行段，在双车 TF 建立后注入一次预检超时。演练不会发车，不计入正式批次。正式批次不手动补跑。

```powershell
python -B Lab9/scripts/star3/test_startup.py
```

所有待统计进程结束后再读取录包。视频重建要求有 FFmpeg，支持用环境变量 FFMPEG 指定本机程序。视频由真值与事件时间戳同步生成。对比片段的零点为各轮 W 停稳前 4 个仿真秒。视频内的时间仍相对于各自首批放行。

```powershell
python -B Lab9/scripts/star3/series.py --series 4 --force
python -B Lab9/scripts/star3/series_plot.py --series 4
python -B Lab9/scripts/star3/audit_turn.py --series 4
python -B Lab9/scripts/star3/turn_plot.py --series 4
python -B Lab9/scripts/star3/series_video.py --series 4
```

## 数据与口径

- turn_comparison.csv 将当前批次与 02 的同组、同车、同工况比较。111 读取 20+21、116 读取 43+44 的 begin 到 follow 或中止，含停稳定位间歇。turn_scans.csv 逐帧重算激光点到加宽车体的最小距离，另用真值复算车体到 y = 2.0 m 墙线的纵向余量。原始激光短读数也保留。

- startup.csv 逐轮区分首次预检、自动重建和整场自主通过。gate_s 从启动定位及导航进程算到预检退出。startup_to_dispatch_s 从 Windows 批处理开始该轮算到首批放行，含 Gazebo、预检、录包准备与初始校正。cold_to_end_wall_s 从同一起点算到 end。process_wall_s 还包括录包关闭和容器退出。以上均为实际经过秒数。

- trials.csv 每次启动一行，initial 为原始批次标记，started 表示出现第一条调度 begin，commands_released 表示有 FollowPath 跟踪批次。启动失败没有行驶指标，留空，统计成功率时仍计入启动次数。
- 核验读取 seeds.json、两个 AMCL 节点的首次 Setting pose、控制器哈希、录包、Gazebo 真值和执行器事件。测量两车的初始误差和各自第一次激光校正后的误差。result.json 中的控制器状态与 audit.json 中的独立核验分别保留。
- 完成时间为第一条 begin 到执行器结束的仿真时差，排除冷启动。W 等待为 116 到 W 确认停稳至获准离开，包含 111 的清场过程，截止于放行，之后转向和跟踪另计。车心间距、最终目标误差以 Gazebo 真值计。门区余量取加宽外廓到激光点的最小距离。
- pairs.csv 每组各取第一个已经发车的正常轮和延迟轮。仅在二者都通过时生成配对差值。若发车后中止，不将后续重试当成本轮成功。差值方向均为延迟减正常。机器人 A 对应 116，B 对应 111。
- summary.json 的 all 包含重试，first 仅统计十个预定首轮。时间与误差的均值、样本标准差和极值仅使用通过轮次。配对图 paired.svg 额外保留中止轮已测的等待和间距。两轮交接都完成时生成双屏片段，最终完成与否见整场记录及审核。
- hold_commands.csv 按录包接收时间和执行器事件的墙钟时间，分别提取 116 在 W 等待、111 在 C 额外停留时的底盘速度指令。检查样本数、最大间隔和六个速度分量是否均为零。此项是对里程计与真值核验的补充，独立于原来的通过判定。
- 批次独立于最初的两轮无偏差仿真。持续漂移、轮滑、网络断连和真实场地均未引入。
