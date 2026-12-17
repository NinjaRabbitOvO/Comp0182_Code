# Lab 8 concurrent two-robot execution

The same CBS plan completed normal and delayed concurrent runs in Gazebo on remote MscIoT. Both confirmed 20 moves and two final goals. RViz logs, full rosbags, executor snapshots and time-resolved feedback were retained.

| Method | Scenario | Executor wall time | Min observed centre distance | Sampled concurrent translation |
|---|---|---:|---:|---:|
| Serial, historical | Normal | 260.2 s | 0.484 m | — |
| Concurrent, current | Normal | 172.9 s | 0.483 m | 58.2 sim s |
| Serial, historical | B delayed 5 sim seconds at step 6 | 261.5 s | 0.472 m | — |
| Concurrent, current | Same delay | 179.2 s | 0.477 m | 58.9 sim s |

Relative to corresponding serial runs, normal saved 87.3 s (33.6%) and delayed saved 82.3 s (31.5%). Each entry represents one completed run. Time spans executor preflight through final arrival confirmation. Map TF samples supply distance. Both versions used 0.4243 m planned separation, about 0.4443 m execution guard and 0.03 m Nav2 goal tolerance.

## Corridor handover

Steps 1–4 and 8–10 dispatch A and B together. Minimum segment distance covers arbitrary relative progress with another 0.14 m reserved for tracking deviations. Live checks monitor actual separation and tracking errors. A waits at (8,7) on steps 5 and 6. The close segments at step 7 require B to advance and settle before A enters (8,8). B retains goal occupancy.

The delayed replay runs at 6× simulation speed. At about 10.1 s B begins waiting at (8,8), at 10.9 s B may leave and at 15.1 s A may enter. The CSV injection lasts 5.0 simulated seconds with A's peak linear speed below 0.000001 m/s. Concurrent translation counts only adjacent samples in one action group where both speeds exceed 0.015 m/s, both odometry clocks differ from simulation by ≤0.15 s and the sample interval is ≤0.15 s.

| Recording | Result | Local files |
|---|---|---|
| Normal, first | Aborted at step 2 when B exceeded the initial fixed 7 cm tracking bound. The revised check subtracts both tracking errors from segment distance before applying the guard | [Log](gazebo-concurrent-normal-1796830570/execution.log) · [Trajectory video](../../../../../SupportFile/Task02_CBS/Evidence/Lab8/gazebo-concurrent-normal-1796830570/motion-6x.mp4) · [rosbag](gazebo-concurrent-normal-1796830570/bag) |
| Normal, second | Navigation lifecycle service timed out before motion. No dispatch | [Log](gazebo-concurrent-normal-1796830677/execution.log) · [rosbag](gazebo-concurrent-normal-1796830677/bag) |
| Normal, third | Both arrived, 46,416 bag messages | [Trajectory video](../../../../../SupportFile/Task02_CBS/Evidence/Lab8/gazebo-concurrent-normal-1796830726/motion-6x.mp4) · [rosbag](gazebo-concurrent-normal-1796830726/bag) · [Metrics](../../../../Results/Task2/Lab8/gazebo-concurrent-normal-1796830726/analysis.json) |
| B delayed | Both arrived, 47,760 bag messages | [Trajectory video](../../../../../SupportFile/Task02_CBS/Evidence/Lab8/gazebo-concurrent-delayed-1796830931/motion-6x.mp4) · [rosbag](gazebo-concurrent-delayed-1796830931/bag) · [Metrics](../../../../Results/Task2/Lab8/gazebo-concurrent-delayed-1796830931/analysis.json) |

Videos redraw recorded map TF and odometry. All four bags passed remote/local SHA-256, SQLite integrity and message count checks. Successful runs used identical executor snapshots. See [normal serial log](gazebo-normal-final.log) and [delayed serial log](gazebo-delayed.log) for baselines.

## Remote reproduction

Open a terminal on the remote graphical desktop, end earlier experimental simulations and run the following from the course directory. Each launch starts separate simulation, localisation, navigation and RViz. Execution waits for the bag to receive clock, TF and both odometry streams. Processes started for the run close at the end.

```bash
cd ~/lab8-extension.X7bPrDFo
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
source .env
python3 -u record_concurrent_comparison.py normal --executor concurrent --record --rviz
python3 -u record_concurrent_comparison.py delayed --executor concurrent --record --rviz
```

Each invocation displays a new results directory. Remote record_concurrent_comparison.py corresponds to local [run_gazebo_check.py](gazebo-concurrent-delayed-1796830931/inputs/record_concurrent_comparison.py). With four simulation terminals already started manually, use [execute_concurrent_schedule.py](../../../../Code/Task2/Lab8/8/scripts/execute_concurrent_schedule.py) in a fifth, appending `--delay B 6 5` for delay. [execute_schedule.py](../../../../Code/Task2/Lab8/8/scripts/execute_schedule.py) remains the original serial entry point.
