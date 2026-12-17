"""Summarize a completed offline run using recorded poses and delivered twists."""
import csv
import itertools
import json
import math
import sqlite3
import struct
import sys
from pathlib import Path


def evaluate(folder):
    result = json.loads((folder/"result.json").read_text())
    plan = json.loads((folder/"plan.json").read_text())
    by_ns = {n:k for k,n in plan["robot_ids"].items()}
    # Only compare simultaneous Gazebo model observations.
    closest = math.inf
    positions = {}
    paired = 0
    with (folder/"truth.csv").open() as f:
        for stamp, samples in itertools.groupby(csv.DictReader(f),key=lambda r:r["sim_ns"]):
            at_time = {r["robot"]:(float(r["x"]),float(r["y"])) for r in samples}
            if len(at_time)==2:
                closest = min(closest, math.dist(at_time["A"],at_time["B"]))
                positions = at_time
                paired += 1
    if not paired:
        raise ValueError("No simultaneous Gazebo observations")
    goals = plan["goals"]
    errors = lambda poses: {k:math.dist(v[:2],goals[k]) for k,v in poses.items()}
    clearance = {}
    tilt = {}
    exit_ys = []
    first = last = None
    with (folder/"trajectory.csv").open() as f:
        for r in csv.DictReader(f):
            if first is None:
                first = float(r["time_s"])
            last = float(r["time_s"])
            k = by_ns[r["robot"]]
            if r["R1_padded_scan_gap_m"]:
                clearance[k] = min(clearance.get(k,math.inf),float(r["R1_padded_scan_gap_m"]))
                off_axis = abs(math.degrees(math.remainder(float(r["yaw_rad"])-math.pi/2,math.pi)))
                tilt[k] = max(tilt.get(k,0),off_axis)
            if int(r["release"])==plan["exit_turn_release"] and r["enabled"]==k and k=="B":
                exit_ys.append(float(r["y"]))
    nonzero = {k:False for k in goals}
    overlap = vmax = wmax = 0
    db = next((folder/"bag").glob("*.db3"))
    with sqlite3.connect(db.resolve().as_uri()+"?mode=ro",uri=True) as conn:
        for topic,data in conn.execute("""SELECT name,data FROM messages JOIN topics ON topic_id=topics.id
                WHERE name LIKE '%/cmd_vel' ORDER BY timestamp,messages.id"""):
            assert data[:2]==b"\x00\x01"
            v,_,_,_,_,w = struct.unpack_from("<6d",data,4)
            vmax,wmax = max(vmax,abs(v)),max(wmax,abs(w))
            nonzero[by_ns[topic.split("/")[1]]] = abs(v)>1e-6 or abs(w)>1e-6
            overlap += all(nonzero.values())
    ids = [a["release"] for a in result["arrivals"]]
    complete = ids==[r["index"] for r in plan["releases"]] and result["failure"] is None
    return dict(all_releases_completed=complete,failure=result["failure"],arrivals=len(ids),
                required_releases=len(plan["releases"]), executor_elapsed_wall_s=last-first,
                min_truth_centres_m=closest, truth_paired_samples=paired,
                min_estimated_centres_m=result["min_estimated_centres_m"],
                truth_final_errors_m=errors(positions),estimated_final_errors_m=errors(result["final_estimated"]),
                R1_padded_scan_min_m=clearance,R1_peak_map_heading_deviation_deg=tilt,
                exit_turn_min_distance_to_guard_m=1.807-max(exit_ys) if exit_ys else None,
                command_topic_overlap_count=overlap,command_topics_ended_stopped=not any(nonzero.values()),
                max_abs_forward_mps=vmax,max_abs_angular_radps=wmax)


if __name__=="__main__":
    for arg in sys.argv[1:]:
        folder=Path(arg)
        (folder/"verification.json").write_text(json.dumps(evaluate(folder),indent=2))
