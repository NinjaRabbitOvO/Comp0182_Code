"""Compare each A hold failure against the matching phase of the recorded passing run."""
import bisect
import csv
import json
import re
import sqlite3
from decimal import Decimal
from pathlib import Path

batch = Path(__file__).resolve().parent
baseline = batch.parent / "gazebo-delayed-1796826925"
limits = {"speed_mps": 0.015, "turn_radps": 0.05, "error_m": 0.115}


def checks(run):
    log = (run / "execution.log").read_text(encoding="utf8")
    events = [(int(Decimal(t)*10**9), int(step), text) for t, step, text in re.findall(
        r"\[([\d.]+)\] \[lab8_schedule_executor\]: step (\d+): ([^\n]+)", log)]
    times = [e[0] for e in events]
    with (run / "hold_checks.csv").open() as stream:
        for row in csv.DictReader(stream):
            if row["held"] != "A":
                continue
            stamp = int(row["wall_ns"])
            i = bisect.bisect_right(times, stamp)-1
            start, step, text = events[i] if i >= 0 else (stamp, 0, "initialisation")
            # Coordinates printed in release messages can use different last digits.
            phase = text.split(" to (", 1)[0]
            yield dict(row, step=step, phase=phase, offset_s=(stamp-start)/1e9)


def compare(run, fault):
    def match(row):
        return all(row[k] == fault[k] for k in
                   ("step", "phase", "active", "target_x", "target_y"))
    reference = [r for r in checks(baseline) if match(r)]
    nearest = min(reference, key=lambda r:abs(r["offset_s"]-fault["offset_s"])) if reference else None
    peaks = {k:max(float(r[k]) for r in reference) for k in limits} if reference else {}
    feedback = list(csv.DictReader((run/"handoff_feedback.csv").open()))
    odom = [r for r in feedback if r["topic"].endswith("/odom") and r["odom_ns"]==fault["odom_ns"]]
    commands = [r for r in feedback if r["topic"].endswith("/cmd_vel") and float(r["seconds_from_event"])<=0]
    return {"fault": fault, "exceeded": {k:float(fault[k])/v for k,v in limits.items() if float(fault[k])>v},
            "reference_samples":len(reference), "reference_nearest_offset_sample":nearest,
            "reference_phase_peak":peaks, "bag_odom_same_stamp":odom,
            "last_bag_command_before_fault_in_2s":commands[-1] if commands else None}


report = {"baseline":baseline.name, "limits":limits, "attempts":[]}
for attempt in json.loads((batch/"index.json").read_text()):
    run = batch/Path(attempt["run"]).name
    if not run.is_dir():
        run = batch.parent/run.name
    item = dict(attempt)
    report["attempts"].append(item)
    if not (run/"analysis.json").is_file():
        continue
    analysis = json.loads((run/"analysis.json").read_text())
    item.update(final=analysis["final_log_line"], arrivals=analysis["arrivals"],
                step4_peak=analysis["step4_peak"], step4_order=analysis["step4_order"])
    dbfile, = (run/"bag").glob("*.db3")
    with sqlite3.connect(dbfile.resolve().as_uri()+"?mode=ro", uri=True) as db:
        assert db.execute("pragma quick_check").fetchone() == ("ok",)
        counts = dict(db.execute("SELECT name, count(messages.id) FROM topics LEFT JOIN messages "
                                 "ON topic_id=topics.id GROUP BY topics.id"))
    assert counts == analysis["bag_counts"]
    for key in ("/clock", "/tf","/tf_static","/tb_lab8_a/odom","/tb_lab8_a/cmd_vel",
                "/tb_lab8_b/odom","/tb_lab8_b/cmd_vel"):
        assert counts.get(key,0)>0, key
    item["bag_messages"] = sum(counts.values())
    maxima = dict.fromkeys(limits, 0.0)
    closest = None
    largest_ratio = -1
    for r in checks(run):
        for key in limits:
            maxima[key] = max(maxima[key], float(r[key]))
            ratio = float(r[key])/limits[key]
            if ratio > largest_ratio:
                largest_ratio = ratio
                closest = dict(metric=key, value=float(r[key]), limit=limits[key],
                               ratio=ratio, step=r["step"], phase=r["phase"],
                               active=r["active"], offset_s=r["offset_s"], odom_ns=r["odom_ns"])
        if r["violation"] == "1" and "comparison" not in item:
            item["comparison"] = compare(run, r)
    item["all_A_hold_peak"] = maxima
    item["highest_A_threshold_fraction"] = closest
(batch/"comparison.json").write_text(json.dumps(report, indent=2)+"\n")
print(json.dumps(report, indent=2))
