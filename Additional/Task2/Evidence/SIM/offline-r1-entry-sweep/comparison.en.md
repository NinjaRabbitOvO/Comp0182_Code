# Offline pose comparison for 116 entering R1

Each trial restarts isolated Gazebo, AMCL and Nav2. 116 starts at y = 1.7719 m, 35.1 mm from the door zone. Zero lateral offset means x = 0.91536 m, negative left and positive right on the map. Zero heading points up, positive left and negative right. 111 starts facing south at (2.275, 1.364) m. Passing requires both robots to complete serial releases 35–42, totalling 8 segments.

Laser margin is the shortest door-zone distance from simulated scan points to a padded 30 cm square. Map margin uses the nearer jamb distance from the AMCL centre minus 181.83 mm maximum projected half-width at 14° allowed yaw. Use the narrower of mapped and measured bounds. Both guards require 8 mm. Include triggering samples. A dash indicates no entry. Failure margins cover observed segments only. Initialise AMCL at each configured spawn.

| Lateral mm | Yaw ° | Completed / attempted | Min laser margin per run mm | Min map margin per run mm | Outcomes and records |
|---:|---:|---:|---|---|---|
| -32 | +0 | 0/2 | — / — | — / — | [0/8 start >25 mm from plan, held](x-32_yaw+00_r1/result.json) · [0/8 start >25 mm from plan, held](x-32_yaw+00_r2/result.json) |
| -24 | +0 | 2/2 | 23.1 / 17.4 | 11.4 / 11.3 | [8/8 complete](x-24_yaw+00_r1/result.json) · [8/8 complete](x-24_yaw+00_r3/result.json) |
| -24 | +18 | 0/2 | 63.6 / 63.9 | 6.5 / 6.6 | [0/8 mapped jamb margin below 8 mm](x-24_yaw+18_r1/result.json) · [0/8 mapped jamb margin below 8 mm](x-24_yaw+18_r2/result.json) |
| -16 | -12 | 2/2 | 15.0 / 20.3 | 23.1 / 23.2 | [8/8 complete](x-16_yaw-12_r1/result.json) · [8/8 complete](x-16_yaw-12_r3/result.json) |
| -16 | +0 | 2/2 | 18.5 / 10.7 | 16.0 / 16.1 | [8/8 complete](x-16_yaw+00_r1/result.json) · [8/8 complete](x-16_yaw+00_r2/result.json) |
| -16 | +12 | 2/2 | 25.3 / 23.4 | 9.2 / 9.1 | [8/8 complete](x-16_yaw+12_r1/result.json) · [8/8 complete](x-16_yaw+12_r2/result.json) |
| +0 | -18 | 2/2 | 33.9 / 37.1 | 21.4 / 21.3 | [8/8 complete](x+00_yaw-18_r1/result.json) · [8/8 complete](x+00_yaw-18_r2/result.json) |
| +0 | -12 | 2/2 | 40.6 / 40.0 | 25.0 / 23.6 | [8/8 complete](x+00_yaw-12_r1/result.json) · [8/8 complete](x+00_yaw-12_r2/result.json) |
| +0 | +0 | 2/2 | 34.2 / 21.7 | 31.8 / 32.4 | [8/8 complete](x+00_yaw+00_r1/result.json) · [8/8 complete](x+00_yaw+00_r2/result.json) |
| +0 | +12 | 2/2 | 11.3 / 23.1 | 24.3 / 24.6 | [8/8 complete](x+00_yaw+12_r1/result.json) · [8/8 complete](x+00_yaw+12_r2/result.json) |
| +0 | +18 | 2/2 | 19.4 / 16.8 | 21.0 / 20.9 | [8/8 complete](x+00_yaw+18_r1/result.json) · [8/8 complete](x+00_yaw+18_r2/result.json) |
| +16 | -12 | 2/2 | 24.8 / 36.8 | 8.8 / 9.0 | [8/8 complete](x+16_yaw-12_r1/result.json) · [8/8 complete](x+16_yaw-12_r2/result.json) |
| +16 | +0 | 2/2 | 31.1 / 35.2 | 15.3 / 17.0 | [8/8 complete](x+16_yaw+00_r1/result.json) · [8/8 complete](x+16_yaw+00_r2/result.json) |
| +16 | +12 | 2/2 | 34.6 / 36.0 | 21.0 / 22.6 | [8/8 complete](x+16_yaw+12_r1/result.json) · [8/8 complete](x+16_yaw+12_r3/result.json) |
| +24 | -18 | 0/2 | 69.9 / 78.3 | 6.6 / 7.2 | [0/8 mapped jamb margin below 8 mm](x+24_yaw-18_r1/result.json) · [0/8 mapped jamb margin below 8 mm](x+24_yaw-18_r2/result.json) |
| +24 | +0 | 2/2 | 31.6 / 33.9 | 11.3 / 11.3 | [8/8 complete](x+24_yaw+00_r1/result.json) · [8/8 complete](x+24_yaw+00_r2/result.json) |

[x+16_yaw+12_r2 initialisation log](x+16_yaw+12_r2/execution.log) No valid first pose sample. Excluded from pose trials.

[x-16_yaw-12_r2 initialisation log](x-16_yaw-12_r2/execution.log) No valid first pose sample. Excluded from pose trials.

[x-24_yaw+00_r2 initialisation log](x-16_yaw-12_r2/execution.log) No valid first pose sample. Excluded from pose trials.

[Trial CSV](../../../../../Results/Task2/SIM/offline-r1-entry-sweep/trials.csv). Each trial directory contains initial pose, trajectory, bag, controller log, truth and checks.

Reproduce a group under a new run number from the repository root, for example `python -B Lab9/scripts/offline_r1/sweep_entry.py --case -16 12 --repetitions 3`.
