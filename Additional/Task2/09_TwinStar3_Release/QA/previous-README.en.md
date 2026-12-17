# Task 02 · Multi-robot planning and two-robot exchange

COMP0182 / Group 36 / 2026-12-12 / [Illustrated offline report](../../../../../SupportFile/Task02_CBS/Task02_CBS.html)

**The latest candidate at this date was Twin Star 2.** Across 5 paired localisation offsets, serial and parallel both passed 5/5. Parallel saved 186.6 simulated seconds on average. The minimum centre distance in ten trials was 478.1 mm. **Star 2 had no hardware validation.** Earlier physical robots 111 and 116 exchanged positions with two manual heading corrections.

| No. | Contents | Starting point |
|---|---|---|
| 01 | [Candidate code and limits](../../../../../SupportFile/Task02_CBS/01_PreTest/README.md) | Star 2 executor, CBS, maps, legacy hardware interfaces and checks |
| 02 | [Task and problem](../../02_任务规划.en.md) | Why independent shortest paths may be incompatible |
| 03 | [Methods and execution](../../03_方法与执行.en.md) | Mapping, localisation, planning, release, waiting and confirmation |
| 04 | [Simulation and hardware](../../04_运行结果.en.md) | Repeated trials, success definitions and individual replays |
| 05 | [Iterations and findings](../../05_迭代记录.en.md) | Rationale, gains and costs |
| 06 | [Planning for 1–8 robots](../../06_多机规划.en.md) | Single-robot supplement, bilingual replays for 2–8, scale and budgets |
| 07 | [Lab 8 and Lab 9 alignment](../../07_任务书对照.en.md) | Core tasks, options, suggestions, additional work and gaps |

**Quick links** [Star 2 synchronised serial and parallel replay](../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/comparison.mp4) · [Historical physical exchange](../../../../Videos/Task2/T2_Assisted_Replay.mp4) · [8-robot planning](../../../../../SupportFile/Task02_CBS/Evidence/M7/replays/m7-08-robots-zh.gif) · [37 cross-version records](../../../../Results/Task2/Metrics/Original/versions.csv) · [Ten paired runs](../../../../Results/Task2/SIM/Star2/stability-01/trials.csv)

Historical videos redraw sampled poses without interpolating between hardware segments. Paths are relative to the original directory. Keep its structure intact when moving. Only CBS material is included.

## File notes

The [source index](../../Evidence/source-index.csv) lists workspace-relative paths, sizes and SHA-256. The [package manifest](../../Metrics/checksums.csv) covers code, evidence, documents and tools except itself and caches. Copies omit .env, process IDs and caches but retain local example settings. Check old logs for device names, LAN addresses and local paths before sharing.

[Extraction and checks](../../Tools/collect.py) depend on the original workspace. [Single-robot retests](../../Tools/single.py) use the copied M7 solver. [Analysis and plotting](../../Tools/analyse.py) regenerate figures from archived CSV, JSON and truth trajectories. [Report generation](../../Tools/build.py) combines chapters into HTML. Runtime environments vary by version as detailed in each section.

## Replay compatibility

Report links favour H.264. Eleven early MP4V files have [compatible copies](../../../../../SupportFile/Task02_CBS/Playback) with originals in Evidence. All 25 original videos passed decoding and copies match frame counts. See [originals and playback versions](../../Metrics/video.csv) and the [transcoding script](../../Tools/video.py).
