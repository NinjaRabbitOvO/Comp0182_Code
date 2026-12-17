# Task01 Zenoh offline validation · 2026-12-15

Run locally from the [launch directory](../../../../SupportFile/Task01_TargetSearch/Zenoh/README.md) in Ubuntu-26.04 WSL. The original [evidence manifest](../Metrics/checksums.csv) remains unchanged. The new entry point and subsequent results are separate.

| Command or stage | Observations |
|---|---|
| `bash r111-zenoh prepare` | Humble dependencies and build volume available. Hardware target strawberry, 8 rooms, auto scale and observations checks. All three launch files parsed |
| First `bash r111-zenoh offline` | 21 of 35 failed in setUp with `FileNotFoundError: /lab/maps/arena.yaml`. The test map was absent from the archive. The other 14 passed |
| Rerun with read-only [Lab7 test map](../../../../Lab7/7/maps/arena.yaml) | Archived geometry and recovery tests 35/35, decoder mode passed |
| `bash r111-zenoh offline rviz` | Again 35/35. Legacy RViz CameraStream connected, three consecutive 720×480 frames, RTAB-Map grid recorded, Nav2 active and 0 Twist messages received by the bench |
| Entry rejection tests | Rejected wrong router identity, non-interactive dispatch, extra reverse arguments and unconfigured targets. An isolated offline container verified Podman runtime ID and session label retrieval |
| Workspace root `python -B tools/workspace.py test lab7` | 76 + 7 + 18 passed, counted separately |
| Workspace root `python -B tools/workspace.py test evidence` | Task01 561/561, Task02 4864/4864, inner 09 archive 2818/2818 |
| Workspace root `python -B tools/workspace.py check` | Global check failed mainly on missing Lab9 placement-04 files, browser validation and related links. Separate local document link checks passed |

The [validation script](../../../../SupportFile/Task01_TargetSearch/Zenoh/verify.sh) checked for lo alone under `--network=none`. Test domain 211 used tb_bench. The course router connected 7447 to 17448 over loopback. The [static bench](../../../../Lab7/7/blind_real/bench/fixture.py) supplied LiDAR, odometry, TF, encoded video and a Twist subscription. Key output from both passes follows.

```text
Ready: /tb_bench/scan, /tb_bench/odom, TF and Twist.
PASS: three advancing image stamps; 720x480; frame tb_bench/camera_optical_frame
Managed nodes are active
PASS isolated Zenoh loopback pair, snapshot hardware, RTAB-Map grid, camera observations, Nav2 active, 0 Twist messages
```

The offline bench ran all processes in one container. It did not probe robot ports or verify cross-host connections, physical identity, motion, stopping or full surveys. The on-site multi-terminal procedure still requires stepwise verification against the launch card.
