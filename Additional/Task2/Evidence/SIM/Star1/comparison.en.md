# Offline retest of automatic centring at R1

left / right mean 24 mm left with 18° left yaw and 24 mm right with 18° right yaw respectively, covering 8 segments from release 35. full covers 42 segments from the original R8/R1 starts. Error is 116's AMCL initial pose minus Gazebo spawn. 111 participates every time.

| Scenario | AMCL error (x mm, y mm, °) | Pair passes | Min laser margin mm | Min map margin mm | Records |
|---|---|---:|---:|---:|---|
| full | (-10, 5, -4) | 1/1 | 39.3 | 25.8 | [42 segments](full_bias+1_r13/result.json) |
| full | (0, 0, 0) | 1/1 | 35.6 | 24.8 | [42 segments](full_bias+0_r13/result.json) |
| left | (-10, 5, -4) | 2/2 | 19.8 | 28.0 | [8 segments](left_bias+1_r10/result.json) / [8 segments](left_bias+1_r9/result.json) |
| left | (0, 0, 0) | 2/2 | 23.9 | 24.8 | [8 segments](left_bias+0_r10/result.json) / [8 segments](left_bias+0_r9/result.json) |
| left | (10, -5, 4) | 2/2 | 25.5 | 26.3 | [8 segments](left_bias-1_r10/result.json) / [8 segments](left_bias-1_r9/result.json) |
| right | (-10, -5, -4) | 2/2 | 26.5 | 31.1 | [8 segments](right_bias-1_r10/result.json) / [8 segments](right_bias-1_r9/result.json) |
| right | (0, 0, 0) | 2/2 | 26.3 | 31.9 | [8 segments](right_bias+0_r10/result.json) / [8 segments](right_bias+0_r9/result.json) |
| right | (10, 5, 4) | 2/2 | 27.6 | 30.6 | [8 segments](right_bias+1_r10/result.json) / [8 segments](right_bias+1_r9/result.json) |

In 12 entry trials, 116's maximum true offset at rest outside was 6.2 mm laterally and 1.2° angularly. Maximum true goal errors for 111 and 116 were 25.1 and 24.4 mm.

| Full run | Segments completed | Time s | Min true separation m | 111 true goal error mm | 116 true goal error mm |
|---|---:|---:|---:|---:|---:|
| [full_bias+0_r13](full_bias+0_r13/verification.json) | 42/42 | 417.3 | 0.516 | 21.2 | 25.7 |
| [full_bias+1_r13](full_bias+1_r13/verification.json) | 42/42 | 414.2 | 0.517 | 20.8 | 25.6 |

### Earlier full trials

| Record | Segments completed | Result |
|---|---:|---|
| [full_bias+0_r11](full_bias+0_r11/result.json) | 9/42 | RuntimeError('Exit turn has insufficient setback') |
| [full_bias+0_r12](full_bias+0_r12/result.json) | 9/42 | RuntimeError('tb_lab8_b laser clearance exhausted') |
| [full_bias+0_r2](full_bias+0_r2/result.json) | 42/42 | Failed post-run truth check |
| [full_bias+0_r4](full_bias+0_r4/result.json) | 42/42 | Passed truth check |
| [full_bias+0_r6](full_bias+0_r6/result.json) | 42/42 | Passed truth check |
| [full_bias+0_r8](full_bias+0_r8/result.json) | 34/42 | RuntimeError('tb_lab8_a beyond route tolerance') |
| [full_bias+0_r9](full_bias+0_r9/result.json) | 1/42 | RuntimeError('Rejected path') |
| [full_bias+1_r11](full_bias+1_r11/result.json) | 20/42 | RuntimeError('Start mismatch after stationary R4 approach check') |
| [full_bias+1_r12](full_bias+1_r12/result.json) | 42/42 | Passed truth check |
| [full_bias+1_r2](full_bias+1_r2/result.json) | 0/42 | LookupException('"map" passed to lookupTransform argument target_frame does not exist. ') |
| [full_bias+1_r3](full_bias+1_r3/result.json) | 39/42 | RuntimeError('FollowPath result 6') |
| [full_bias+1_r4](full_bias+1_r4/result.json) | 15/42 | RuntimeError('FollowPath result 6') |
| [full_bias+1_r6](full_bias+1_r6/result.json) | 27/42 | RuntimeError('tb_lab8_a laser clearance exhausted') |
| [full_bias+1_r8](full_bias+1_r8/result.json) | 42/42 | Passed truth check |
| [full_bias+1_r9](full_bias+1_r9/result.json) | 13/42 | RuntimeError('FollowPath result 6') |

Both margins are minima for 116 in the door zone. Laser margin uses the padded 30 cm footprint and map margin the original 14° yaw envelope. Both require 8 mm. With initial bias, match stationary scans first and retain 25 mm start acceptance.

At release 35, 111 holds while 116 turns outside, shifts towards the centreline, settles and turns towards R1. Stationary multi-scan wall registration corrects AMCL. Centring commands pass through Nav2 velocity smoothing, collision monitoring and serial velocity permission. FollowPath handles straight entry. Return to tracking requires lateral offset ≤10 mm and yaw ≤4°. Estimated centre y must stay below 1.800 m throughout centring. The door zone begins at 1.807 m.

Full execution checks the active robot's stationary localisation before each release with dedicated centring at 35. Leaving R1, 111 turns in stages outside the old no-turn boundary and stops between turns for wall matching. Travel of 0.45 m or rotation over 45° towards R8 also triggers rechecks. The 116 turn near R4 shifts about 60 mm towards mid-corridor. All metric segments are rechecked for wall and robot distances and CBS order. Goals 35–42 match local tests.

On stale sensors during stationary registration keep both speeds zero. Resume only after all original checks recover and both odometry streams confirm continuous rest for 0.35 s. Terminate after 3 s without recovery. Motion retains immediate stopping logic.

Passing requires all releases, no command overlap, final zero commands, true goal errors ≤35 mm each, 111 true motion ≤25 mm during centring and 116 true lateral error ≤10 mm and heading error ≤4° after alignment. Also check truth trajectory separation, door heading and mapped footprint margin. Truth is for post-run audit only.

From the repository root reproduce entry tests with `python -B Lab9/scripts/offline_r1/test_alignment_sim.py --bias 0 -1 1 --rep 101`. For full trials use `--sides full --bias 0 1 --rep 101`. Choose a new run number to preserve earlier bags.

[Trial CSV](../../../../../Results/Task2/SIM/Star1/trials.csv) includes initialisation failures, earlier versions and truth metrics. Each directory retains policy snapshot, spawn and initial pose estimates, centring events, trajectories and bags.
