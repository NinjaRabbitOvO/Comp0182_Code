# 双星三号 · 实车适配

先读 [最近记录](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/README.md) 与 [工作区交接](../../../../docs/STATE.md)。这里的脚本必需区分运行范围。

| 范围 | 入口 | 核对重点 |
|---|---|---|
| 离线 | `python -B test_static.py` | 不连接机器人。校验来源、缺车、数据过期 |
| 历史回放 | replay.sh、fit.sh、plan.sh | 只读取选定记录，另存派生结果时避免覆盖原件 |
| 实车传感器 | static.sh、survey.sh、joint.sh | 访问现场网桥。joint.sh 在隔离容器启动 AMCL 和 Nav2，传感器走单向管道 |
| 实车指令 | stop_test.sh | 向实际 cmd_vel 发布全零 Twist，不能当作只读或行驶制动验收 |

先查 [来源校验](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/identity.py) 和各脚本实际的域、入口、话题及 TF。单车与双车可能在不同域，不能凭 IP 后缀绑定。对照 [M3](../../../../Lab9/README.md) 及本轮许可。车端不作修改。只读请求不得运行 stop_test.sh。

最新证据按运行目录和文件核对。物理路径的检查在 [plan.py](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/plan.py)，同期观测复核在 [aligned.py](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/aligned.py)。保持原始保护阈值，报告定位分歧和首段余量。没有通过完整实车链路验证时，不把历史计划标为可直接行驶。
