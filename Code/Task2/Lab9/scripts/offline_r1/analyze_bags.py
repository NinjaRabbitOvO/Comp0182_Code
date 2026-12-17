"""Extract raw twists and relative odometry around the archived R1 stops."""
import csv
import json
import math
import sqlite3
import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / "results"
ARCHIVE = ROOT / "readonly-rviz-20261211T123927Z"


def messages(db, topic, start, end):
    sql = """SELECT timestamp,data FROM messages JOIN topics ON topics.id=topic_id
             WHERE name=? AND timestamp BETWEEN ? AND ? ORDER BY timestamp"""
    return db.execute(sql, (topic, round(start*1e9), round(end*1e9)))


def odometry(data):
    payload = memoryview(data)[4:]
    assert data[:2] == b"\x00\x01"
    offset = 8
    for _ in range(2):
        length, = struct.unpack_from("<I", payload, offset)
        offset = (offset+4+length+3)//4*4
    x,y,_,qx,qy,qz,qw = struct.unpack_from("<7d", payload, (offset+7)//8*8)
    return x,y,math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))


def nearest_odom(db, name, instant):
    records = list(messages(db, "/"+name+"/odom", instant-.16, instant+.16))
    timestamp,data = min(records, key=lambda item: abs(item[0]*1e-9-instant))
    return odometry(data), timestamp*1e-9-instant


def study(stamp, key):
    folder = ARCHIVE / ("swap-execute-20261211T"+stamp+"Z")
    plan = json.loads((folder/"plan.json").read_text())
    summary = json.loads((folder/"summary.json").read_text())
    index = summary["completed_releases"]+1
    leg = next(r for r in plan["releases"] if r["index"] == index)
    name = plan["robot_ids"][key]
    with (folder/"trajectory.csv").open() as f:
        rows = [r for r in csv.DictReader(f) if r["robot"]==name and
                int(r["release"])==index and r["enabled"]==key]
    first,last = rows[0],rows[-1]
    t0,t1 = (float(r["time_s"]) for r in (first,last))
    def xy(r):
        return float(r["x"]), float(r["y"])
    out = dict(run=folder.name, release=index, robot=name, stop=summary["error"],
               target=leg["end"], first_map_xy=xy(first), last_map_xy=xy(last),
               last_yaw_deg=math.degrees(float(last["yaw_rad"])),
               settled_pose=summary["last_pose"][key], last_peer_m=float(last["peer_m"]),
               last_range_gap_m=float(last["R1_padded_scan_gap_m"]) if last["R1_padded_scan_gap_m"] else None,
               last_waypoint_error_m=math.dist(xy(last),leg["end"]))
    crossed = next((r for r in rows if math.dist(xy(r),leg["end"]) <= .025),None)
    out["first_within_25mm_s_before_last_trace"] = t1-float(crossed["time_s"]) if crossed else None
    path = next((folder/"bag").glob("*.db3"))
    with sqlite3.connect(path.resolve().as_uri()+"?mode=ro",uri=True) as db:
        (ox,oy,oh),d0 = nearest_odom(db,name,t0)
        (ex,ey,_),d1 = nearest_odom(db,name,t1)
        rotation = float(first["yaw_rad"])-oh
        out["odom_displacement_rotated_into_initial_map_axes_m"] = [
            math.cos(rotation)*(ex-ox)-math.sin(rotation)*(ey-oy),
            math.sin(rotation)*(ex-ox)+math.cos(rotation)*(ey-oy)]
        out["odom_pair_receive_time_offsets_s"] = [d0,d1]
        out["map_displacement_m"] = [b-a for a,b in zip(xy(first),xy(last))]
        out["twists_relative_to_last_trace_s"] = {}
        for suffix in ("cmd_vel_nav","cmd_vel_smoothed","collision_checked","cmd_vel"):
            samples = []
            for ts,data in messages(db, "/"+name+"/"+suffix,t1-.12,t1+.16):
                assert data[:2] == b"\x00\x01"
                v,_,_,_,_,w = struct.unpack_from("<6d",data,4)
                samples.append([round(ts*1e-9-t1,4),round(v,5),round(w,5)])
            out["twists_relative_to_last_trace_s"][suffix] = samples
    return out


if __name__ == "__main__":
    output = [study("133004","B"),study("133605","A"),study("134425","A")]
    (ROOT/"offline-r1-policy"/"bag-events.json").write_text(json.dumps(output,indent=2))
