"""Run one Gazebo trial and optionally record its sensors, commands and decisions."""
import argparse
import os
from pathlib import Path
import re
import json
import shutil
import signal
import sqlite3
import subprocess
import sys
import tempfile
import time

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("scenario", choices=("normal", "delayed"))
parser.add_argument("--record", action="store_true")
parser.add_argument("--executor", choices=("serial", "concurrent"), default="serial")
parser.add_argument("--rviz", action="store_true", help="open RViz on the current desktop")
args = parser.parse_args()
scenario = args.scenario
variant = "concurrent-" if args.executor == "concurrent" else ""
executor = ("scripts/execute_concurrent_schedule.py" if variant else "scripts/execute_schedule.py")
out = Path("results") / f"gazebo-{variant}{scenario}-{int(time.time())}"
out.mkdir()
print(out, flush=True)
tasks = []

def start(label, args):
    with (out / f"{label}.log").open("w") as log:
        proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    tasks.append(proc)
    return proc

def stage(label, markers, timeout):
    if label == "nav":
        os.environ["LAB8_GOAL_TOLERANCE_M"] = "0.03"
    proc = start(label, ["make", label, "ROBOTS=config/extension_robots.yaml", "GUI=false", "CAMERA=false"])
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        content = re.sub(r"\x1b\[[0-9;]*m", "", (out / f"{label}.log").read_text(errors="replace"))
        if all(marker in content for marker in markers):
            return
        if proc.poll() is not None or "process has died" in content:
            raise RuntimeError(f"{label} stopped: {content[-1200:]}")
        time.sleep(1)
    raise RuntimeError(f"{label} readiness timeout: {content[-1200:]}")

def record():
    topics = ["/clock", "/tf", "/tf_static", "/rosout"]
    names = ["tb_lab8_a", "tb_lab8_b"]
    for name in names:
        topics.extend(f"/{name}/{topic}" for topic in (
            "odom", "cmd_vel_nav", "cmd_vel_smoothed", "cmd_vel", "amcl_pose",
            "follow_path/_action/status"))
    published = subprocess.check_output(["ros2", "topic", "list"], text=True).splitlines()
    if "/gazebo/model_states" in published:
        topics.append("/gazebo/model_states")
    snapshots = out / "inputs"
    for src in ("results/schedule.json", "config/extension_robots.yaml", "config/endpoints.yaml",
                "config/nav_tuning.yaml", executor, "scripts/schedule_motion.py",
                "scripts/dispatch.py", "launch/nav.launch.py", __file__):
        src = Path(src)
        dest = snapshots / src.name
        snapshots.mkdir(exist_ok=True)
        shutil.copyfile(src, dest)
    (out / "settings.json").write_text(json.dumps({
        "scenario": scenario, "executor": args.executor, "rviz": args.rviz, "topics": topics,
        "environment": {key: os.environ.get(key) for key in (
            "ROS_DISTRO", "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY",
            "USE_SIM_TIME", "LAB8_GOAL_TOLERANCE_M")},
    }, indent=2))
    bag = out / "bag"
    proc = start("recorder", ["ros2", "bag", "record", "-s", "sqlite3", "--max-cache-size", "0",
                              "-o", str(bag), *topics])
    required_inputs = {"/clock", "/tf", "/tf_static", *(f"/{n}/odom" for n in names)}
    # Query a disposable copy: even a read transaction on the recording can
    # take a lock while rosbag2 is writing. Retry an incomplete snapshot.
    with tempfile.TemporaryDirectory() as tmp:
        snapshot = Path(tmp) / "bag.db3"
        for _ in range(100):
            if proc.poll() is not None:
                raise RuntimeError("Recorder exited before motion")
            files = list(bag.glob("*.db3"))
            if files:
                shutil.copyfile(files[0], snapshot)
                try:
                    db = sqlite3.connect(f"file:{snapshot}?mode=ro", uri=True)
                    try:
                        present = {row[0] for row in db.execute(
                            "SELECT name FROM topics WHERE EXISTS "
                            "(SELECT 1 FROM messages WHERE topic_id=topics.id)")}
                    finally:
                        db.close()
                except sqlite3.DatabaseError:
                    present = set()
                if required_inputs <= present and proc.poll() is None:
                    print("Bag contains clock, TF, static TF and odometry for both robots.", flush=True)
                    return
            time.sleep(0.2)
    raise RuntimeError("Recorder did not receive required topics before motion")

try:
    stage("sim", ["Successfully spawned entity [tb_lab8_a]", "Successfully spawned entity [tb_lab8_b]"], 100)
    stage("localise", ["[lifecycle_manager_map]: Managed nodes are active",
                       "tb_lab8_a.lifecycle_manager_localisation]: Managed nodes are active",
                       "tb_lab8_b.lifecycle_manager_localisation]: Managed nodes are active"], 100)
    stage("nav", ["tb_lab8_a.lifecycle_manager_navigation]: Managed nodes are active",
                  "tb_lab8_b.lifecycle_manager_navigation]: Managed nodes are active"], 100)
    if args.rviz:
        start("rviz", ["make", "rviz", "ROBOTS=config/extension_robots.yaml", "CAMERA=false"])
    if args.record:
        record()
    delay = ["--delay", "B", "6", "5"] if scenario == "delayed" else []
    trace_file = "motion.csv" if variant else "hold_checks.csv"
    trace = ["--trace", str(out / trace_file)] if args.record else []
    proc = start("execution", ["python3", "-u", executor, *delay, *trace])
    code = proc.wait(timeout=700)
    if args.record:
        time.sleep(2)
    print((out / "execution.log").read_text(errors="replace")[-1800:], flush=True)
    sys.exit(code)
finally:
    for proc in reversed(tasks):
        for sig, seconds in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 1)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                proc.poll()
                try:
                    os.killpg(proc.pid, 0)
                except ProcessLookupError:
                    break
                time.sleep(0.2)
