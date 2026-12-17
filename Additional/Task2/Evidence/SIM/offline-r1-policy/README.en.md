# R1 hardware guard review and offline simulation

Hardware bags come from the S1/S2 exchange on 2026-12-11. A is 116 going R8 to R1 and B is 111 going R1 to R8. Subsequent trials here use Gazebo. Control reads AMCL and odometry. Gazebo model truth is recorded independently for checks.

## Before the two manual corrections

| Physical record | Last complete sample and stop record | Trigger |
|---|---|---|
| 111 leaving R1, release 10 | Right turn began at map centre (0.917, 1.792) m, only 15.5 mm from the y = 1.807 m boundary. Last turning heading −48.5°. After stopping y = 1.808 m and heading −47.5°. | Already facing the corridor, the estimated pose re-entered the zone requiring ±14° alignment. The executor reported `misaligned at R1`. Map pose changed +14.4 and +12.2 mm during rotation versus +0.1 and −0.9 mm in wheel odometry transformed to initial map axes. The estimates disagree and the bag lacks independent physical centre truth. |
| 116 entering R1, release 31 | Intermediate waypoint 18.1 mm away, yaw 13.2°, padded laser margin 42.9 mm and peer distance 1.73 m. Post-collision-check commands showed zero linear speed and about −0.10 rad/s angular speed. | Reported `turning in place at R1`. Chassis commands then fell to zero, blocking in-door rotation. Earlier logic awaited FollowPath completion for each short segment before checking arrival and stop. |
| 116 resumed after manual alignment, release 2 | Still moving 30.4 mm from goal at 13.7° heading error, estimated about 14.2° after stopping. | Again `misaligned at R1`. Through the last complete sample the centre stayed outside the 25 mm braking circle. Braking a few millimetres earlier alone cannot resolve this tracking issue. |

Alignment uses bag reception time and the last complete CSV sample. The exception cycle left the CSV incomplete. Post-stop pose comes from the execution summary. [Three hardware segments and command sequences](bag-events.json)

## Candidate execution logic

- 111 follows the door axis to y = 1.680 m. Allow eastward rotation only after measured y ≤ 1.720 m and enforce that bound throughout the turn. The previous turn was y = 1.772 m.
- Short axial door segments use a reference 18 cm ahead. On entry, 116 drives straight at its current lateral position if measured offset is ≤20 mm and the true waypoint braking circle remains reachable.
- Within 25 mm of the original waypoint revoke segment velocity permission and request FollowPath cancellation. Release the next segment only after both odometry streams meet stopping limits for ≥0.35 s and the centre is within 35 mm of the true waypoint. Short collinear corridor segments may look ahead into the next segment. Authorise only the current one.
- Retain door limits of 14° heading and 30 mm lateral offset, 8 mm minimum padded laser clearance, in-door rotation guard, inter-robot separation and hold monitoring. The padded footprint is the course model's 30 cm square.

## Offline results

The retained route reaches y = 1.680 m along the door axis on release 8, turns east on 10 and rejoins the corridor progressively on 12. All 42 releases retain original order, waiting robots and goals. Segment geometry replay gives minimum centre separation 0.544 m against 0.504 m required. [Route geometry check](geometry-check.json)

| Test | Releases completed | Result |
|---|---:|---|
| [Full exchange](full-05/verification.json) | 42/42 | About 252 s, minimum Gazebo centre separation 0.556 m. Nonzero commands never overlapped. Truth goal errors for 111 and 116 were 31.3 and 10.0 mm. |
| [Independent repeat with same policy](full-05-repeat/verification.json) | 42/42 | 248 s, minimum true separation 0.544 m. Truth errors 33.0 and 6.8 mm for 111 and 116. Minimum padded door laser margins 28.2 and 37.1 mm. 111 stayed at least 100 mm from the boundary while turning. No overlapping nonzero commands. |
| [116 measured state before first trigger](entry-before-stop-01/verification.json) | 4/4 | From original resumed release 31, maximum 116 yaw inside the door 1.06°. |
| [116 measured state with lateral offset](entry-offset-02/verification.json) | 3/3 | Maximum door yaw 0.25°, 116 true goal error 23.8 mm and minimum padded laser margin 11.0 mm. |
| [Reproduction command check with same offset](entry-offset-4b3b7694/verification.json) | 3/3 | 116 true goal error 23.8 mm. |

In the full pass, minimum padded door laser margins for 111 and 116 were 30.2 and 32.4 mm and maximum door yaw 3.0° and 4.5°. 111 stayed at least 107 mm from the guard boundary when turning. [Full simulation at 4×](../../../../../../SupportFile/Task02_CBS/Evidence/SIM/offline-r1-policy/full-05/sim-swap.mp4)

Earlier candidates remain available. First entry trial `entry-offset-01` triggered protection on segment 2. In `full-03` and `full-04`, Nav2 stopped for predicted collision after 28 and 13 segments. Gentler merge `full-06` completed 39 before the laser footprint guard triggered on 111's return to R8. The candidate uses the successful route and executor from `full-05/policy`. [Alternative route stop](full-06/verification.json)

## Reproduction

Run the commands below in PowerShell at the repository root with Ubuntu-26.04 WSL and local image `localhost/comp0182-lab7:humble`. Each trial creates its own result directory and loopback-only container. The executor checks container interfaces, isolated domain and simulation namespace together.

```powershell
python Lab9/scripts/offline_r1/analyze_bags.py
$env:PYTHONPATH=(Resolve-Path Lab8/8/results/.offline-deps).Path
python Lab9/scripts/offline_r1/check_geometry.py
& ./Lab9/scripts/offline_r1/run_wsl.ps1 -Case entry-before-stop
& ./Lab9/scripts/offline_r1/run_wsl.ps1 -Case entry-offset
& ./Lab9/scripts/offline_r1/run_wsl.ps1 -Case full
```

Each trial retains `plan.json`, `trajectory.csv`, Gazebo `truth.csv`, velocity and TF bags, Nav2 logs and executor results. Truth separation in `verification.json` uses paired samples at identical simulation timestamps only. Laser-based padded margins include model and scan noise. Physical map errors, reflections and wheel slip still require separate field tests.
