# CBS bridge offline validation · 2026-12-15

Only offline containers, temporary mock nodes and historical records were used. No robot connection or modification, field braking test or exchange success measurement took place.

## Zenoh loopback

Run `bash test_bridge.sh` here. Podman in WSL uses the local zenoh-humble image and `--network=none`. The script redirects TCP targets to loopback in a temporary copy. Mock nodes publish sensors and TF and only subscribe to cmd_vel. Temporary samples disappear on container exit.

| Configuration | Routing | Discovery | Lab7 hardware interface | Shared window ≥ 8 s |
|---|---|---|---|---|
| pair | 2 separate routers | 111 /tb_111, 69 /tb_116 | Both passed | Pass |
| shared | 1 router, 2 listening addresses | 116 /tb_111, 116 /tb_116 | Both passed | Pass |

## Historical checks

Both batches passed with matching [assess.py](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/assess.py) configurations and rejected swapped ones. Original records mounted read-only for [replay.py](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/replay.py) passed the [09 sensor check](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Field/sensors.py) on offline DDS domain 184. Actual replay counts below list 111 then 116.

| Source | Shared window | scan | odom | /tf |
|---|---:|---:|---:|---:|
| [Two domains](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/results/20261215T163217Z-804e/assessment.log) | 9.889 s | 105 / 104 | 197 / 198 | 602 |
| [Shared domain](../../../../SupportFile/Task02_CBS/10_TwinStar3_Zenoh/results/20261214T142929Z-afMQ/assessment.log) | 9.544 s | 100 / 99 | 191 / 194 | 598 |

## Regression

Checked from the workspace root. All following items passed.

| Command | Result |
|---|---|
| `python -B tools/workspace.py test zenoh` | 7 tests covering dispatch, wrong domain, mixed robot sources, duplicate publishers, missing robot, stale data and sample identity mismatch |
| `python -B Lab9/scripts/star3_site/test_site.py` | 10 G1 offline checks |
| `bash Lab9/scripts/star3_site/test_gate.sh` | Both offline simulated endpoints detected command timeout and passed final zero-velocity feedback |
| `python -B tools/workspace.py test lab8` | 87 tests |
| `python -B tools/workspace.py test lab9` | 86 + 11 + 144 tests |
| `python -B tools/workspace.py test archive` | 09 source, 10 runs and 15 videos passed |
| `python -B tools/workspace.py test evidence` | Task02 4864/4864, independent 09 manifest 2818/2818 |

## Workspace check failed

`python -B tools/workspace.py check` reported 50 historical Lab9 failures involving missing placement-04 files, references and qa-guarded browser checks, including guarded-summary.json and motion.md. That directory was unchanged. All 40 local links in this document and the directory README.md were checked separately and resolved.
