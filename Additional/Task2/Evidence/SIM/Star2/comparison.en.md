# Twin Star 2 · Gazebo exchange

116 goes from R8 to R1 and 111 from R1 to R8. Two independent offline Gazebo launches use identical spawn poses, AMCL initial values, controller and route. Serial ran first, then parallel.

[Side-by-side video](../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/comparison.mp4) · [Serial recording](../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/serial-02/recording.mp4) · [Parallel recording](../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/parallel-01/recording.mp4) · [Comparison data](../../../../../Results/Task2/SIM/Star2/comparison.csv)

Video redraws recorded Gazebo truth at 4×. Both sides start at the first released batch. The earlier finish holds at goal. No GUI footage is included.

| Metric | Serial | Parallel |
|---|---:|---:|
| Execution and post-run check | Pass | Pass |
| Individual robot segments completed | 82/82 | 82/82 |
| Simulation time (s) | 660.4 | 473.0 |
| Wall time (s) | 661.2 | 473.7 |
| Concurrent translation (s) | 0.0 | 105.1 |
| Minimum centre distance (mm) | 480.0 | 480.7 |
| Closest approach (sim s) | 329.5 | 235.6 |
| AMCL minimum centre distance (mm) | 479.5 | 480.8 |
| 111 final position error (mm) | 6.7 | 7.2 |
| 111 minimum R1 laser margin (mm) | 26.8 | 19.2 |
| 116 final position error (mm) | 4.6 | 3.7 |
| 116 minimum R1 laser margin (mm) | 35.7 | 36.2 |
| Raw records | [Audit](serial-02/audit.json) · [Bag](serial-02/bag) · [Truth](../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/serial-02/truth.csv) · [Events](serial-02/events.csv) | [Audit](parallel-01/audit.json) · [Bag](parallel-01/bag) · [Truth](../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/parallel-01/truth.csv) · [Events](parallel-01/events.csv) |

Both finished without manual takeover. Parallel saved 187.4 simulated seconds (28.4%). One run per mode cannot establish repeatability or predict hardware performance.

| Phase (sim s) | Serial | Parallel |
|---|---:|---:|
| Pre-release localisation | 99.8 | 100.2 |
| Turns and segment checks | 286.2 | 223.5 |
| Automatic centring outside door | 9.2 | 9.2 |
| Path tracking and stop confirmation | 265.2 | 140.1 |

## Audit definitions

- Across 41 CBS steps, serial releases 116 then 111. Parallel releases both together each step and waits for both to settle. Both use the same shared route. The R4 turn moves about 75 mm right of the original HTML preview to x = 0.990 m, rejoining the door centreline northwards. Rechecked minimum planned separation is 479.9 mm.
- Time spans first batch release to final stop confirmation, including standstill checks, turns, waits and centring but excluding container startup and bag closure. ROS supplies simulation time and the controller wall time. Truth displacement is sampled about every 0.1 simulated seconds. Count simultaneous translation when both exceed 5 mm/s.
- Movement uses AMCL, odometry and stationary scan corrections. Straight segments use Nav2 FollowPath and collision monitoring. Actively cancel lookahead near goals and verify stopping. Separately recorded Gazebo truth is for replay and subsequent checks only.
- Minimum separation uses Euclidean centre distance at matching simulation timestamps. Final error is planar distance from settled centre to the other's planned start. Execution guard 454.3 mm, planning floor 470 mm and final error ceiling 35 mm. R1 laser margin uses a padded 30 cm square and 8 mm floor.
- Verify zero commands, settled goals, R1 automatic centring, doorway pose and clearance. See audit.json for all criteria and per-run data.

## Development runs

The first serial trial used x = 0.947 m. As 116 turned by R4 on release 65, [laser frame review](../../../../../Results/Task2/SIM/Star2/serial-01/stop-scan.json) showed padded margin dropping to 7.78 mm, triggering the 8 mm guard and stopping both robots. The [first replay](../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/serial-01/recording.mp4) is retained. The shared turn was moved and trials restarted without reducing thresholds. The first trial is excluded from completed-time comparisons.

Separate run [serial-01](serial-01/result.json) completed 64 segments. RuntimeError('tb_lab8_a laser clearance exhausted')
