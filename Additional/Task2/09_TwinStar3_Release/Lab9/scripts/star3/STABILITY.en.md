# Twin Star 3 paired retests

This batch reuses the five AMCL offset pairs from Star 2 stability-01 with fixed Gazebo spawn poses and map. Before launch, compare the controller, executor, doorway policy, schedule and complete plan with Star 3 normal-01 and delay5-01. Headless Gazebo uses isolated Podman loopback. Instances have separate ROS graphs and Gazebo masters. No hardware links start.

## Startup sequence from batch 02

1. Confirm both simulated robots spawned. Disable autostart on five lifecycle managers in the container's temporary directory, retaining nodes and parameters. Original Lab 8 files remain read-only.
2. Wait for simulation clock, both lasers and odometry. Start the map manager and verify dimensions, frame and resolution, then start each AMCL. Once both map to base_footprint transforms are available, start the two Nav2 managers in sequence.
3. Query actual states of 9 nodes. Require the map server and both sets of AMCL, controllers, velocity smoothers and collision monitors to be active. Check advancing TF timestamps, fresh sensors and both FollowPath servers before the original recording and execution stages.
4. Retry a timed-out read-only status query once. Allow up to 90 seconds per full preflight. On failure clean up only the localisation and navigation process groups started here, confirm exit and rebuild once. Abort on second failure, cleanup failure or STOP. No retry loop runs after executor startup.

Each startup.json saves attempt counts and exit status. gate.log records timing, 9 states and TF timestamps. Rebuild logs go in boot-2 while first logs remain in place. Original batch 01 scripts and logs remain in each run directory.

## Turning point from batch 03

Shared cell (11,14) moves from (1.315,1.750) to (1.315,1.700) m on the execution map. Redistribute three intermediate points linearly towards C and the lower bend. The turn remains inside its CBS cell. batch.py reconstructs the old plan at zero offset, compares with 02 input and checks the new plan, launch script and controller. New batches save plan.json at the batch root and its checksum in manifest.json. twin-star-3/plan.json retains the baseline and twin-star-3/plan-setback.json the current plan.

## Reproduction

Run from the Windows COMP0182 root. See [Star 3 notes](../../../../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Lab9/scripts/star3/README.md) for requirements. The example uses new number 04 and retains 01–03. Existing numbers are never overwritten.

```powershell
python -B Lab9/scripts/star3/plan.py
python -B Lab9/scripts/star3/test_star3.py
python -B Lab9/scripts/star3/test_preflight.py
python -B Lab9/scripts/star3/batch.py check
python -B Lab9/scripts/star3/batch.py all --series 4 --jobs 10
```

02 and 03 used one batch launching instances 8 seconds apart with at most 10 concurrent. 01 used first and second processes, each staggered by 8 seconds. To check initial poses, run the following after AMCL logs appear.

```powershell
python -B Lab9/scripts/star3/series.py --series 4 --seeds-only
```

For a separate recovery drill use the following. The script creates boot-drill, cuts off execution and injects one preflight timeout after both TF chains appear. The drill never dispatches and is excluded from the formal batch. Formal batches have no manual reruns.

```powershell
python -B Lab9/scripts/star3/test_startup.py
```

Read bags only after all included processes exit. Video reconstruction needs FFmpeg, optionally specified via FFMPEG. Truth and event timestamps synchronise video. Comparison clips start 4 simulated seconds before each W stop. In-video clocks remain relative to each first release.

```powershell
python -B Lab9/scripts/star3/series.py --series 4 --force
python -B Lab9/scripts/star3/series_plot.py --series 4
python -B Lab9/scripts/star3/audit_turn.py --series 4
python -B Lab9/scripts/star3/turn_plot.py --series 4
python -B Lab9/scripts/star3/series_video.py --series 4
```

## Data and definitions

- turn_comparison.csv compares matching groups, robots and conditions against 02. For 111 use 20+21 and for 116 use 43+44 from begin to follow or abort, including stationary localisation gaps. turn_scans.csv recomputes minimum laser-to-padded-body distance per frame and longitudinal margin to the y = 2.0 m wall from truth. Short raw laser returns are retained.

- startup.csv separates first preflight, automatic rebuild and autonomous completion. gate_s spans localisation/navigation launch to preflight exit. startup_to_dispatch_s runs from Windows batch initiation of the trial to first release including Gazebo, preflight, recording setup and initial correction. cold_to_end_wall_s ends at end from the same start. process_wall_s includes bag closure and container exit too. All use elapsed wall seconds.

- trials.csv has one row per launch. initial marks the original batch, started requires the first schedule begin and commands_released indicates a FollowPath tracking batch. Failed launches have blank travel metrics and remain in launch denominators.
- Checks read seeds.json, both initial AMCL Setting pose entries, controller hash, bags, Gazebo truth and executor events. Measure initial errors and errors after each first laser correction. Preserve controller status in result.json separately from independent verification in audit.json.
- Completion uses simulation time from first begin to executor end, excluding cold start. W waiting runs from confirmed 116 standstill to release, including the time for 111 to clear. Subsequent turning and tracking are separate. Centre distance and final errors use Gazebo truth. Door margin is minimum distance from padded footprint to laser points.
- pairs.csv takes the first dispatched normal and delayed trials per group. Calculate delayed minus normal only if both pass. A later retry cannot replace an abort after dispatch. A is 116 and B is 111.
- In summary.json, all includes retries and first covers the ten scheduled first runs. Time and error means, sample standard deviations and extremes use passes only. paired.svg retains measured wait and separation for aborted trials. Generate split-screen clips when both handovers complete. Check full-run records and audits for final completion.
- hold_commands.csv matches bag reception and executor wall times to extract chassis commands for 116 waiting at W and 111 dwelling at C. Check sample count, maximum gap and all six velocity components for zero. This supplements odometry and truth checks independently of the original pass criterion.
- This batch is separate from the first two zero-offset simulations. Persistent drift, slip, network disconnection and the physical arena were excluded.
