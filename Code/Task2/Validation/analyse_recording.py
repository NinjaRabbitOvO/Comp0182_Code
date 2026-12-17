"""Extract the original step-4 handoff and any hold violation without replaying commands."""
import bisect
import csv
import json
import math
import re
import sqlite3
import sys
from decimal import Decimal
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def analyse(run):
    log = (run / "execution.log").read_text()
    events = [
        (int(Decimal(stamp) * 10**9), int(step), message)
        for stamp, step, message in re.findall(
            r"\[([\d.]+)\] \[lab8_schedule_executor\]: step (\d+): ([^\n]+)", log
        )
    ]
    starts = [entry[0] for entry in events]
    selected, failures = [], []
    peaks = {key: 0.0 for key in ("speed_mps", "turn_radps", "error_m")}
    with (run / "hold_checks.csv").open() as stream:
        for row in csv.DictReader(stream):
            idx = bisect.bisect_right(starts, int(row["wall_ns"])) - 1
            if idx < 0:
                continue
            _, step, event = events[idx]
            row.update(step=step, event=event)
            if row["violation"] == "1":
                failures.append(row)
            if step == 4 and event.startswith("release B ") and row["held"] == "A" and row["active"] == "B":
                selected.append(row)
                for key in peaks:
                    peaks[key] = max(peaks[key], float(row[key]))
    if selected:
        with (run / "step4_A_holding.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(selected[0]))
            writer.writeheader()
            writer.writerows(selected)
    # The bag uses reception wall time. Odom header stamps and trace sim_ns use /clock.
    center = int(failures[0]["wall_ns"]) if failures else next(
        (t for t, s, m in events if s == 4 and m.startswith("release B ")), None)
    dbfile, = (run / "bag").glob("*.db3")
    with sqlite3.connect(f"file:{dbfile}?mode=ro", uri=True) as db:
        counts = dict(db.execute("SELECT name,count(messages.id) FROM topics LEFT JOIN messages "
                                 "ON topics.id=messages.topic_id GROUP BY topics.id"))
        if center is not None:
            agent = failures[0]["held"].lower() if failures else "a"
            query = ("SELECT timestamp,name,type,data FROM messages JOIN topics ON topic_id=topics.id "
                     "WHERE timestamp BETWEEN ? AND ? AND name IN (?,?,?,?) ORDER BY timestamp")
            topics = [f"/tb_lab8_{agent}/{tail}" for tail in ("cmd_vel_nav","cmd_vel_smoothed","cmd_vel","odom")]
            with (run / "handoff_feedback.csv").open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("seconds_from_event", "topic", "wall_ns", "odom_ns", "vx", "vy",
                                 "angular_z", "linear_speed_mps"))
                for t, name, typ, data in db.execute(query, (center-2*10**9,center+2*10**9,*topics)):
                    msg = deserialize_message(data, get_message(typ))
                    stamp = ""
                    twist = msg
                    if name.endswith("/odom"):
                        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                        twist = msg.twist.twist
                    writer.writerow(((t-center)/1e9, name, t, stamp, twist.linear.x, twist.linear.y,
                                     twist.angular.z, math.hypot(twist.linear.x, twist.linear.y)))
    report = {"final_log_line": log.strip().splitlines()[-1], "arrivals": log.count("arrival confirmed"),
              "step4_order": [m for _,s,m in events if s==4], "step4_held_samples":len(selected),
              "step4_unique_odometry_stamps": len({r["odom_ns"] for r in selected}),
              "step4_peak":peaks if selected else None, "hold_violations":failures,
              "window_center_wall_ns":center, "bag_counts": counts}
    (run / "analysis.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    analyse(Path(sys.argv[1]))
