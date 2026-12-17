"""Verify the SIM diagonal swap and timestamped waiting evidence after both trials."""
import argparse
import csv
import json
import math
import re
from pathlib import Path

from scripts.schedule_motion import clearance


def read(path, name):
    return json.loads((path / name).read_text(encoding="utf-8"))


def verify(path):
    plan = read(path, "plan.json")
    summary = read(path, "summary.json")
    log = (path / "execution.log").read_text()
    confirmed = [(int(i), k) for i, k in re.findall(r"step (\d+): ([AB]) arrival confirmed", log)]
    assert confirmed == [(r["index"], r["move"]) for r in plan["releases"]]
    assert all(summary[k] for k in ("exchange_completed_by_executor", "truth_guard_met",
                                    "tf_authority_ok", "both_ends_within_peer_true_start_tolerance"))
    assert not summary["hold_violation"]
    return plan, summary, log


def compare(normal, delayed):
    baseline, first, _ = verify(normal)
    plan, second, log = verify(delayed)
    assert baseline["cells"] == plan["cells"]
    for a,b in zip(baseline["releases"], plan["releases"], strict=True):
        assert a["move"] == b["move"] and math.dist(a["end"], b["end"]) < .001
    gate = plan["gate"]
    step = gate["delay_release"]
    entry = gate["entry_release"]
    def stamp(pattern):
        return int(re.search(pattern + r" sim_ns=(\d+)", log).group(1))
    begin = stamp("Delay begin")
    end = stamp("Delay end")
    clear = stamp(f"step {step}: B arrival confirmed")
    enter = stamp(f"step {entry}: release A to [^\n]+?")
    assert end-begin >= 5_000_000_000 and begin < end < clear < enter
    with (delayed/"hold.csv").open() as stream:
        held = {int(r["odom_ns"]):r for r in csv.DictReader(stream)
                if r["held"]=="A" and begin <= int(r["odom_ns"]) <= enter}
    stamps = sorted(held)
    assert len(stamps)>2 and max(b-a for a,b in zip([begin]+stamps,stamps+[enter])) < 250_000_000
    max_speed = max(float(r["speed_mps"]) for r in held.values())
    assert max_speed <= .015 and all(r["violation"]=="0" for r in held.values())
    with (delayed/"amcl-trajectory.csv").open() as stream:
        trajectory = list(csv.DictReader(stream))
    def predicted_gap(ns):
        sample = min(trajectory,key=lambda r:abs(float(r["sim_s"])-ns/1e9))
        assert abs(float(sample["sim_s"])-ns/1e9) < .25
        return clearance((float(sample["ax"]), float(sample["ay"])), plan["releases"][entry-1]["end"],
                         (float(sample["bx"]),float(sample["by"])))
    blocked, freed = predicted_gap(begin), predicted_gap(enter)
    assert blocked < plan["guard_m"] < freed
    return dict(baseline=normal.name, delayed=delayed.name, same_cbs_cells=True,
                delay_begin_sim_s=begin/1e9, delay_end_sim_s=end/1e9,
                b_clear_confirmed_sim_s=clear/1e9, a_released_sim_s=enter/1e9,
                delay_s=(end-begin)/1e9, total_a_wait_from_delay_s=(enter-begin)/1e9,
                held_a_odom_samples=len(held), max_held_a_speed_mps=max_speed,
                blocked_swept_gap_m=blocked, cleared_swept_gap_m=freed,
                centre_guard_m=plan["guard_m"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("normal", type=Path)
    parser.add_argument("delayed", type=Path)
    args = parser.parse_args()
    result = compare(args.normal, args.delayed)
    data = json.dumps(result, indent=2)
    (args.delayed/"wait-verification.json").write_text(data+"\n")
    print(data)
