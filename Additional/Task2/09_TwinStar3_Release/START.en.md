# Twin Star 3 release 03 · Startup manual

[Release home](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/README.md) · [Batch report](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Lab9/results/twin-star-3/stability-03/README.md) · [Course M3](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Lab9/README.md)

Open **Windows PowerShell** in each terminal and run this line first. Scripts call Ubuntu-26.04 WSL without SSH or manually entering the WSL home directory.

```powershell
Set-Location 'D:\DevCode\UCL_COMP\COMP0182\SupportFile\Task02_CBS\09_TwinStar3_Release'
```

## A Reproduce the Gazebo release

**One terminal only. Leave bridges off.** This environment uses Windows x64 Python 3.14, WSL Ubuntu-26.04, WSLg and local Podman image `localhost/comp0182-lab7:humble`, ID `f87a206d9bc4a5a232ad65b97d887254121ce4fa526641abff7baf32b75e2c14`. The image itself is outside the archive. Simulation containers use fixed `--network=none`, domain 203 and loopback only.

### Initial checks

```powershell
python -B sim.py check
wsl.exe -d Ubuntu-26.04 --exec podman image inspect localhost/comp0182-lab7:humble --format '{{.Id}}'
```

Verify release files, plan, controller and offline tests. Restore original files if missing or hashes differ. Existing bags can be checked separately with `python -B QA/verify.py`. Verification uses the archive manifest only. Later results remain distinct from original evidence.

### Single demonstration

Run the normal case first. The script starts Gazebo, map, AMCL, Nav2, RViz, recording and execution automatically. No manual initial pose in RViz is needed.

```powershell
python -B sim.py normal --rviz
```

After completion run the delayed case. Observe 111 holding an extra 5 seconds at C while 116 waits at W for clearance.

```powershell
python -B sim.py delay --rviz
```

Omit `--rviz` for headless use. Single demos use default initial values. Both commands move simulated models only, verify automatically and produce recording.mp4 on success. The terminal prints the new directory, usually Lab9/results/twin-star-3/normal-02 or delay5-02 first. Check passed in audit.json and the final exit code. Do not start a separate make sim or second navigation stack.

### Repeat five paired tests

```powershell
python -B sim.py batch
```

This command selects a free batch number from stability-04. It starts 10 headless instances 8 seconds apart, normal and delayed for each of five previous localisation offsets. With limited resources use `python -B sim.py batch --jobs 2`. Retain every attempt. Verification, statistics, SVG and MP4 follow automatically. Original videos open from the [03 report](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Lab9/results/twin-star-3/stability-03/README.md).

## B Read-only field integration for 111 and 116

**Start the bridges first.** Three separate foreground processes run the Linux router on the WSL host and Windows readers for 111 and 116. Controller domain 184 hosts a local map, two AMCL instances and RViz. The program leaves robots unchanged and sends no velocity or navigation goals. Do not run legacy control bridges, AMCL or hardware executors concurrently.

The following uses the previous allocation. Reconfirm tb_111 at 192.168.0.111 on domain 111 and tb_116 at 192.168.0.116 on domain 116, with controller domain 184 and port 18471 available. Discard old settings if assignments change. Both robots should already publish laser, odometry and TF. Use the permitted site network. Scripts detect WSL eth0 IPv4 and the Windows 192.168.0.x adapter. For multiple adapters append `--local-ip` and the computer's robot Wi-Fi IPv4 to both 111 and 116 commands.

| Terminal | In sequence | Proceed when |
|---|---|---|
| 1 | `python -B field.py router` | Keep open and wait for WSL router listening on 18471 |
| 2 | `python -B field.py 111` | Keep open and observe 111 bridge connection |
| 3 | `python -B field.py 116` | Keep open and observe 116 bridge connection |
| 4 | `python -B field.py sensors` | Reuse this terminal after scan, odom and odom-to-laser TF pass on both robots |
| 4 | `python -B field.py amcl --map 'full path to approved site map.yaml'` | Replace quoted text. The controller mounts the directory read-only. Use a relative image path in that directory. Wait for map and both AMCL instances to activate and keep open |
| 5 | `python -B field.py monitor` | Keep open to write Work/wall-check.json continuously |
| 6 | `python -B field.py rviz111` | Set 111's actual centre and heading in SET-POSE-111 |
| 7 | `python -B field.py rviz116` | Set 116's actual centre and heading in SET-POSE-116 |
| 8 | `python -B field.py status` | Inspect common map coordinates, TF age, laser frame counts and wall fit |
| 9 (optional) | `python -B field.py record` | For initial localisation recording start before setting either pose. End normally with Ctrl+C. Output goes under Work/static-timestamp |

Use the following terminal 4 AMCL command only if the archived scale map is confirmed on site. Otherwise substitute the approved measured map.

```powershell
python -B field.py amcl --map '.\Lab8\8\maps\field-320x300\field.yaml'
```

- For a bridge allowlist check without connecting devices run `python -B field.py check`. Windows reads only each robot's scan, odom, /tf and /tf_static. The controller publishes the map. Velocity, navigation goals and robot initial poses never travel outbound across the bridge.
- Both windows show both robots. Drag **2D Pose Estimate** from the physical centre towards the front. Previously 111 was at S2/R1 and 116 at S1/R8. Use actual current locations and headings. If the map appears without TF, first confirm both initial poses went to their respective windows, then inspect monitor and status.
- status requires a map, at least 10 recent laser frames per robot and absolute TF age under 2 seconds. Manually verify scan alignment, centres and headings, particularly at R1. The result provides no motion authorisation.
- For Windows connection failures inspect terminal 1's address, local adapter, WSL eth0 and logs in terminals 2 and 3. Never pass old configurations directly to the bridge. The Linux bridge needs WSL host libraries. The old Humble image lacks GLIBC_2.38.
- To finish, stop recording, close RViz and press Ctrl+C in turn for monitor, AMCL, both Windows clients and router. This order applies only to read-only observation.

## C Pending physical validation

Follow [Lab 9 M3](../../../../SupportFile/Task02_CBS/09_TwinStar3_Release/Lab9/README.md) to verify allocation, map, measured starts and goals, permitted area and stop procedure. After site clearance complete single-robot A1 → B1 marker reading before preparing Challenge 2. Recompute CBS from current shared coordinates and measured poses, check actual doorway width, footprint and release order and adapt hardware control, monitoring and stopping before low-speed validation.

**This package supports simulation and read-only integration. It has no verified Star 3 hardware motion entry point.** Never apply the Star 3 simulation schedule, simulation clock, tb_lab8_a / tb_lab8_b names or historical run_once.py directly to physical robots.
