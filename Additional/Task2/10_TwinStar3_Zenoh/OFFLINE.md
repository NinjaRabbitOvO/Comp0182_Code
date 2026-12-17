# CBS 网桥离线验证 · 2026-12-15

本轮只使用禁网容器、临时模拟节点和历史记录。未连接实车，未修改车端，未测现场制动或交换成功率。

## Zenoh 回环

在本目录运行 `bash test_bridge.sh`。WSL 中的 Podman 使用本机 zenoh-humble 镜像和 `--network=none`。脚本在临时副本中将 TCP 目标改为回环地址，模拟节点发布传感器与 TF，只订阅 cmd_vel。临时采样随容器退出丢弃。

| 配置 | 路由 | 发现结果 | Lab7 硬件接口检查 | 双车共同窗口 ≥ 8 s |
|---|---|---|---|---|
| pair | 2 个独立路由 | 111 /tb_111，69 /tb_116 | 两路通过 | 通过 |
| shared | 1 个路由、2 个监听地址 | 116 /tb_111，116 /tb_116 | 两路通过 | 通过 |

## 历史记录复核

用 [assess.py](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/assess.py) 指定对应配置，两批均通过，互换配置均拒绝。将原记录只读挂载给 [replay.py](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/replay.py)，在断网 DDS 域 184 通过 [09 传感器检查](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Field/sensors.py)。下表为实际回放消息数，双车列依次为 111、116。

| 来源 | 共同窗口 | scan | odom | /tf |
|---|---:|---:|---:|---:|
| [双域](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/results/20261215T163217Z-804e/assessment.log) | 9.889 s | 105 / 104 | 197 / 198 | 602 |
| [同域](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/results/20261214T142929Z-afMQ/assessment.log) | 9.544 s | 100 / 99 | 191 / 194 | 598 |

## 回归

从工作区根目录复核。以下各项均通过。

| 命令 | 结果 |
|---|---|
| `python -B tools/workspace.py test zenoh` | 7 项，包括命令分派、错域、跨车混源、重复发布、缺车、过期与采样身份不一致 |
| `python -B Lab9/scripts/star3_site/test_site.py` | 10 项 G1 离线检查 |
| `bash Lab9/scripts/star3_site/test_gate.sh` | 断网模拟双端均检测到指令超时，终停零速反馈通过 |
| `python -B tools/workspace.py test lab8` | 87 项 |
| `python -B tools/workspace.py test lab9` | 86 + 11 + 144 项 |
| `python -B tools/workspace.py test archive` | 09 源码、10 轮记录和 15 段视频校验通过 |
| `python -B tools/workspace.py test evidence` | Task02 4864/4864，09 独立清单 2818/2818 |

## 工作区检查未通过

`python -B tools/workspace.py check` 报告 50 项 Lab9 历史检查失败，涉及 placement-04 的缺失文件、引用及 qa-guarded 浏览器验证，包括 guarded-summary.json、motion.md 等。本轮未更改该目录。单独检查本目录 README.md 与本文的 40 处本地链接，目标均存在。
