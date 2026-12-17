# Twin Star 2 · Initial AMCL offset retest

Five paired scenarios each launched one serial and one parallel simulation. 111 starts in R1 and 116 in R8. Every run restarts offline Gazebo with identical spawn poses. All runs contribute to success rates.

[Trial CSV](../../../../../../Results/Task2/SIM/Star2/stability-01/trials.csv) · [Summary JSON](summary.json) · [Preset offsets and code fingerprints](manifest.json)

| Metric | Serial | Parallel |
|---|---:|---:|
| Verified without assistance | 5/5 (100%) | 5/5 (100%) |
| Simulated time s | 663.7 (662.0–665.0) | 477.0 (476.0–478.5) |
| Controller time s | 665.9 (664.2–667.2) | 478.9 (477.9–480.4) |
| Concurrent translation s | 0.0 (0.0–0.0) | 105.5 (105.1–105.7) |
| Closest centres mm | 479.0 (478.1–479.5) | 480.2 (479.2–480.9) |
| 111 goal error mm | 6.5 (5.1–7.4) | 6.5 (5.6–7.8) |
| 116 goal error mm | 4.7 (4.0–6.4) | 3.8 (3.4–4.3) |
| 111 door laser margin mm | 25.2 (14.1–29.5) | 26.4 (24.8–29.9) |
| 116 door laser margin mm | 30.3 (27.5–33.3) | 33.9 (25.7–38.5) |
| 116 segment 65 minimum turn laser margin mm | 59.5 (55.9–61.3) | 54.8 (41.9–61.8) |

Continuous metrics show the mean and minimum–maximum range for passes only. In failed trials time and closest distance cover only executed portions, as shown below.

Both modes passed in all 5 pairs. Mean paired saving was 186.6 simulated seconds, 28.1% relative to serial.

## Individual replays

Offsets equal AMCL initial pose minus Gazebo spawn in map x and y (mm) and heading (°). AMCL startup logs confirmed loaded poses in every run. Open the mode name for a 4× truth replay.

| Pair | Mode | 111 offset | 116 offset | Pass | Progress | Time s | Min mm | 111 error mm | 116 error mm | Records |
|---:|---|---|---|---|---:|---:|---:|---:|---:|---|
| 1 | [Serial](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/serial-1/recording.mp4) | -5 / +5 / -2 | +5 / -5 / +2 | Yes | 82/82 | 663.2 | 478.1 | 7.4 | 6.4 | [Audit](../../../../../../Results/Task2/SIM/Star2/stability-01/serial-1/audit.json) · [Bag](serial-1/bag) · [Truth](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/serial-1/truth.csv) · [Turn](../../../../../../Results/Task2/SIM/Star2/stability-01/serial-1/scan-65-A.json) |
| 1 | [Parallel](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/parallel-1/recording.mp4) | -5 / +5 / -2 | +5 / -5 / +2 | Yes | 82/82 | 477.1 | 480.1 | 5.6 | 3.8 | [Audit](../../../../../../Results/Task2/SIM/Star2/stability-01/parallel-1/audit.json) · [Bag](parallel-1/bag) · [Truth](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/parallel-1/truth.csv) · [Turn](../../../../../../Results/Task2/SIM/Star2/stability-01/parallel-1/scan-65-A.json) |
| 2 | [Serial](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/serial-2/recording.mp4) | +10 / -5 / +4 | -10 / +5 / -4 | Yes | 82/82 | 664.3 | 479.2 | 6.3 | 4.5 | [Audit](../../../../../../Results/Task2/SIM/Star2/stability-01/serial-2/audit.json) · [Bag](serial-2/bag) · [Truth](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/serial-2/truth.csv) · [Turn](../../../../../../Results/Task2/SIM/Star2/stability-01/serial-2/scan-65-A.json) |
| 2 | [Parallel](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/parallel-2/recording.mp4) | +10 / -5 / +4 | -10 / +5 / -4 | Yes | 82/82 | 476.3 | 480.9 | 7.8 | 3.8 | [Audit](../../../../../../Results/Task2/SIM/Star2/stability-01/parallel-2/audit.json) · [Bag](parallel-2/bag) · [Truth](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/parallel-2/truth.csv) · [Turn](../../../../../../Results/Task2/SIM/Star2/stability-01/parallel-2/scan-65-A.json) |
| 3 | [Serial](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/serial-3/recording.mp4) | +12 / +10 / -3 | +12 / +10 / -3 | Yes | 82/82 | 663.8 | 479.4 | 7.3 | 4.2 | [Audit](../../../../../../Results/Task2/SIM/Star2/stability-01/serial-3/audit.json) · [Bag](serial-3/bag) · [Truth](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/serial-3/truth.csv) · [Turn](../../../../../../Results/Task2/SIM/Star2/stability-01/serial-3/scan-65-A.json) |
| 3 | [Parallel](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/parallel-3/recording.mp4) | +12 / +10 / -3 | +12 / +10 / -3 | Yes | 82/82 | 476.0 | 479.2 | 6.7 | 3.4 | [Audit](../../../../../../Results/Task2/SIM/Star2/stability-01/parallel-3/audit.json) · [Bag](parallel-3/bag) · [Truth](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/parallel-3/truth.csv) · [Turn](../../../../../../Results/Task2/SIM/Star2/stability-01/parallel-3/scan-65-A.json) |
| 4 | [Serial](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/serial-4/recording.mp4) | -15 / -10 / +5 | -15 / -10 / +5 | Yes | 82/82 | 665.0 | 479.5 | 5.1 | 4.0 | [Audit](../../../../../../Results/Task2/SIM/Star2/stability-01/serial-4/audit.json) · [Bag](serial-4/bag) · [Truth](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/serial-4/truth.csv) · [Turn](../../../../../../Results/Task2/SIM/Star2/stability-01/serial-4/scan-65-A.json) |
| 4 | [Parallel](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/parallel-4/recording.mp4) | -15 / -10 / +5 | -15 / -10 / +5 | Yes | 82/82 | 478.5 | 480.0 | 5.8 | 4.3 | [Audit](../../../../../../Results/Task2/SIM/Star2/stability-01/parallel-4/audit.json) · [Bag](parallel-4/bag) · [Truth](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/parallel-4/truth.csv) · [Turn](../../../../../../Results/Task2/SIM/Star2/stability-01/parallel-4/scan-65-A.json) |
| 5 | [Serial](../../../../../../Videos/Task2/T2_Sim_Serial_5.mp4) | -20 / +10 / -6 | +20 / -10 / +6 | Yes | 82/82 | 662.0 | 478.8 | 6.4 | 4.4 | [Audit](../../../../../../Results/Task2/SIM/Star2/stability-01/serial-5/audit.json) · [Bag](serial-5/bag) · [Truth](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/serial-5/truth.csv) · [Turn](../../../../../../Results/Task2/SIM/Star2/stability-01/serial-5/scan-65-A.json) |
| 5 | [Parallel](../../../../../../Videos/Task2/T2_Sim_Parallel_5.mp4) | -20 / +10 / -6 | +20 / -10 / +6 | Yes | 82/82 | 477.3 | 480.7 | 6.8 | 3.5 | [Audit](../../../../../../Results/Task2/SIM/Star2/stability-01/parallel-5/audit.json) · [Bag](parallel-5/bag) · [Truth](../../../../../../../SupportFile/Task02_CBS/Evidence/SIM/Star2/stability-01/parallel-5/truth.csv) · [Turn](../../../../../../Results/Task2/SIM/Star2/stability-01/parallel-5/scan-65-A.json) |

## Initial localisation correction

For each robot, match records immediately before first stationary laser fitting and after AMCL update to nearest Gazebo truth within 100 ms. Each column independently gives the largest absolute error among four observations per pair (two robots × two modes).

| Pair | Samples | Position before mm | Position after mm | Heading before ° | Heading after ° |
|---|---:|---:|---:|---:|---:|
| 1 | 4 | 7.11 | 0.81 | 2.00 | 0.04 |
| 2 | 4 | 11.16 | 1.13 | 4.00 | 0.04 |
| 3 | 4 | 15.67 | 1.64 | 3.00 | 0.03 |
| 4 | 4 | 18.07 | 1.26 | 5.00 | 0.04 |
| 5 | 4 | 22.38 | 0.70 | 6.00 | 0.04 |

## Audit definitions

- Both modes use the revised Star 2 R4 turn (x = 0.990 m) and one executor. Serial releases in sequence. Parallel releases both each CBS step and waits for both arrivals before advancing.
- Stationary laser fitting and AMCL correction run automatically before release. Only initial estimates are perturbed. Persistent drift, spawn displacement and hardware communication interference are outside scope. Gazebo truth supports only retrospective checks and video reconstruction.
- Timing covers first release to last confirmed stop, including centring, waits and localisation checks. Minimum distance uses synchronous centres. Goal error uses settled planar distance to planned target.
- Require all 82 segments, both stops, overlap consistent with scheduling, centre separation ≥454.3 mm, each goal error ≤35 mm and R1 laser and map margins ≥8 mm among other checks. Each run also checks SQLite bag integrity and message counts.
- Five offsets cover varying directions and magnitudes with one test per combination. These offline results cannot guarantee hardware success or cover arbitrary errors.
