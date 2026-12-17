"""Summarise a recorded concurrent trial; optionally render sampled map TF at 6x speed."""

import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import re
import sqlite3

import yaml


def read_trace(run):
    with (run / "motion.csv").open(newline="") as stream:
        return [{key: (value if key in ("mode", "active", "held") else
                       int(value) if key == "step" or key.endswith("_ns") else float(value))
                 for key, value in row.items()} for row in csv.DictReader(stream)]


def both_moving(row):
    return (row["active"] == "A+B" and row["mode"] == "move"
            and all(row[f"{n}_mps"] > 0.015
                    and abs(row["sim_ns"] - row[f"{n}_odom_ns"]) <= 150_000_000
                    for n in ("a", "b")))


def summary(run, rows):
    bag = run / "bag"
    info = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    db_path, = info["relative_file_paths"]
    with sqlite3.connect((bag / db_path).resolve().as_uri() + "?mode=ro", uri=True) as db:
        if db.execute("PRAGMA quick_check").fetchone() != ("ok",):
            raise ValueError("Bag failed SQLite integrity check")
        counts = dict(db.execute("SELECT name,count(messages.id) FROM topics LEFT JOIN messages "
                                 "ON topics.id=messages.topic_id GROUP BY topics.id"))
    required = ["/clock", "/tf", "/tf_static", "/tb_lab8_a/odom", "/tb_lab8_b/odom"]
    if sum(counts.values()) != info["message_count"] or not all(counts.get(t) for t in required):
        raise ValueError("Incomplete bag")
    log = (run / "execution.log").read_text(encoding="utf-8")
    match = re.search(r"GAZEBO PASS: both goals confirmed; (\d+) moves; (\d+) paired steps; "
                      r"minimum observed separation ([\d.]+) m; wall time ([\d.]+) s", log)
    overlap = {}
    for first, second in zip(rows, rows[1:]):
        dt = (second["sim_ns"] - first["sim_ns"]) / 1e9
        if (both_moving(first) and both_moving(second) and first["step"] == second["step"]
                and 0 < dt <= 0.15):
            step = first["step"]
            overlap[step] = overlap.get(step, 0.0) + dt
    result = dict(bag_messages=info["message_count"], bag_topic_counts=counts,
                  passed=bool(match), log_result=log.strip().splitlines()[-1],
                  overlap_sim_s_by_step={step: round(dt, 3) for step, dt in overlap.items()},
                  overlap_sim_s=round(sum(overlap.values()), 3))
    if match:
        result.update(moves=int(match[1]), paired_steps=int(match[2]),
                      min_observed_gap_m=float(match[3]), executor_wall_s=float(match[4]))
    hold = [r for r in rows if r["mode"] == "delay" and "A" in r["held"]]
    if hold:
        end = next(r for r in rows if r["sim_ns"] >= hold[-1]["sim_ns"] and r["mode"] != "delay")
        result.update(delay_observed_sim_s=(end["sim_ns"] - hold[0]["sim_ns"]) / 1e9,
                      a_delay_peak_speed_mps=max(r["a_mps"] for r in hold),
                      a_delay_max_displacement_m=max(math.hypot(r["ax"] - hold[0]["ax"],
                                                               r["ay"] - hold[0]["ay"]) for r in hold))
    return result


def render(run, rows, lab):
    import cv2
    import numpy as np

    meta = yaml.safe_load((lab / "maps/arena.yaml").read_text())
    gray = cv2.imread(str(lab / "maps" / meta["image"]), cv2.IMREAD_GRAYSCALE)
    height, width = gray.shape
    origin_x, origin_y = meta["origin"][:2]
    def map_pixel(row, name):
        return ((row[f"{name}x"] - origin_x) / meta["resolution"],
                height - (row[f"{name}y"] - origin_y) / meta["resolution"])

    # Keep enough of the surrounding rooms to see the approach and handoff.
    coords = [map_pixel(row, n) for row in rows for n in ("a", "b")]
    pad = math.ceil(1.25 / meta["resolution"])
    x0 = max(0, math.floor(min(x for x, _ in coords)) - pad)
    y0 = max(0, math.floor(min(y for _, y in coords)) - pad)
    x1 = min(width, math.ceil(max(x for x, _ in coords)) + pad)
    y1 = min(height, math.ceil(max(y for _, y in coords)) + pad)
    gray = gray[y0:y1, x0:x1]
    h, w = gray.shape
    scale, top = min(620 / w, 468 / h), 62
    left = round((656 - w * scale) / 2)
    bitmap = cv2.resize(gray, (round(w * scale), round(h * scale)), interpolation=cv2.INTER_NEAREST)
    bh, bw = bitmap.shape
    base = np.full((560, 960, 3), 30, dtype=np.uint8)
    base[top:top + bh, left:left + bw] = cv2.cvtColor(bitmap, cv2.COLOR_GRAY2BGR)
    def pixel(row, name):
        x, y = map_pixel(row, name)
        return round(left + (x - x0) * scale), round(top + (y - y0) * scale)

    def label(frame, text, x, y, size=0.55, colour=(235, 235, 235)):
        cv2.putText(frame, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, colour, 1, cv2.LINE_AA)

    stamps = [r["sim_ns"] for r in rows]
    colours = {"a": (200, 98, 0), "b": (40, 122, 230)}
    title = json.loads((run / "settings.json").read_text())["scenario"]
    label(base, f"Gazebo   /   {title}   /   recorded map TF", 24, 38, 0.8)
    filename = run / "motion-6x.mp4"
    writer = cv2.VideoWriter(str(filename), cv2.VideoWriter_fourcc(*"mp4v"), 12, (960, 560))
    if not writer.isOpened():
        raise RuntimeError("Could not open video encoder")
    prev = 0
    try:
        for stamp in range(stamps[0], stamps[-1] + 500_000_000, 500_000_000):
            i = bisect.bisect_right(stamps, stamp) - 1
            r = rows[i]
            for n in colours:
                points = [pixel(s, n) for s in rows[prev:i+1]]
                if len(points) > 1:
                    cv2.polylines(base, [np.array(points, dtype=np.int32)], False, colours[n], 2)
            frame = base.copy()
            for n in colours:
                xy = pixel(r, n)
                cv2.circle(frame, xy, 9, colours[n], -1, cv2.LINE_AA)
                label(frame, n.upper(), xy[0] + 12, xy[1] - 8, 0.6, (20, 20, 20))
            x = 672
            label(frame, f"Simulation +{(r['sim_ns']-stamps[0])/1e9:.1f} s", x, 104)
            label(frame, f"Logical step {r['step']}", x, 142)
            label(frame, f"Phase   {r['mode']}", x, 185)
            label(frame, f"Active   {r['active'] or '-'}", x, 221)
            label(frame, f"Holding   {r['held'] or '-'}", x, 257)
            label(frame, f"Centre gap   {r['gap_m']:.3f} m", x, 307)
            for j, n in enumerate(colours):
                label(frame, f"{n.upper()}   {r[n+'_mps']:.3f} m/s", x, 365 + 35*j, colour=colours[n])
            label(frame, "6x simulation time", x, 490)
            writer.write(frame)
            prev = i
    finally:
        writer.release()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--video", action="store_true")
    args = parser.parse_args()
    rows = read_trace(args.run)
    result = summary(args.run, rows)
    (args.run / "analysis.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "bag_topic_counts"}))
    if args.video and rows:
        render(args.run, rows, Path(__file__).resolve().parents[1])
