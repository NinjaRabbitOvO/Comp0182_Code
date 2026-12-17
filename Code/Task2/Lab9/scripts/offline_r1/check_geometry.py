"""Verify serial permissions, metric geometry and recorded R1 guard regressions."""
import csv
import json
import math
from pathlib import Path
import sys

from door_policy import (ARRIVAL_RADIUS, BRAKE_RADIUS, TURN_ENABLE_Y, adjust_releases,
                         check_door_pose, should_brake, tracking_segment)

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/"Lab8/8"))
from scripts.field_swap_plan import SerialReplay

RESULTS = ROOT/"Lab9/results"
ARCHIVE = RESULTS/"readonly-rviz-20261211T123927Z"
OUT = RESULTS/"offline-r1-policy"


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def verify():
    original=load(ARCHIVE/"retry-1324/stack/plan.json")
    plan=adjust_releases(load(ARCHIVE/"retry-1324/stack/plan.json"),SerialReplay)
    assert len(plan["releases"])==42
    for new,old in zip(plan["releases"],original["releases"]):
        assert all(new[key]==old[key] for key in ("phase","move","hold","index"))
    assert plan["goals"]==original["goals"] and plan["starts"]==original["starts"]
    door=load(ARCHIVE/"retry-1324/stack/doorway.json")
    lane,limits=door["axis_lane_x_m"],door["side_limits_m"]
    events=load(OUT/"bag-events.json")
    # Previously the turn started only 1.5 cm outside the doorway. It is now
    # refused until the measured pose is outside the larger setback.
    exit_row=plan["releases"][plan["exit_turn_release"]-1]
    assert events[0]["first_map_xy"][1]>TURN_ENABLE_Y>=exit_row["start"][1]+BRAKE_RADIUS
    for i in (0,2):
        try:
            check_door_pose(*events[i]["settled_pose"],lane,limits,.05)
        except ValueError:
            pass
        else:
            raise AssertionError("Archived misalignment escaped the guard")
    folder=ARCHIVE/events[1]["run"]
    row=next(r for r in load(folder/"plan.json")["releases"] if r["index"]==events[1]["release"])
    assert should_brake(row,events[1]["last_map_xy"])
    segment=ARCHIVE/events[2]["run"]
    leg=next(r for r in load(segment/"plan.json")["releases"] if r["index"]==events[2]["release"])
    with (segment/"trajectory.csv").open() as f:
        first=next(r for r in csv.DictReader(f) if r["enabled"]=="A" and int(r["release"])==leg["index"])
    start,end=tracking_segment(leg,lane,float(first["x"]))
    assert start[0]==end[0] and end[1]>leg["end"][1]
    assert math.dist((start[0],leg["end"][1]),leg["end"])<BRAKE_RADIUS<ARRIVAL_RADIUS
    # Unsafe clearance must still trip even with the robot on the centreline.
    try:
        check_door_pose(lane,2.1,math.pi/2,lane,limits,.0079)
    except ValueError:
        pass
    else:
        raise AssertionError("Laser guard failed")
    return dict(serial_releases=len(plan["releases"]),same_order_and_goals=True,
                min_geometric_wall_centre_m=plan["min_wall_m"],required_wall_centre_m=plan["radius_m"],
                min_geometric_peer_centres_m=plan["min_peer_m"],required_peer_centres_m=plan["planning_gap_m"],
                old_turn_y_m=original["releases"][exit_row["index"]-1]["start"][1],
                new_turn_y_m=exit_row["start"][1],max_y_for_turn_m=TURN_ENABLE_Y,
                original_stops_checked=len(events))


if __name__=="__main__":
    (OUT/"geometry-check.json").write_text(json.dumps(verify(),indent=2))
