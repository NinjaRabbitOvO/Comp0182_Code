"""Replay the edge detections and late room decisions from the 16:07 field log offline."""
import argparse
import base64
import bisect
from collections import Counter, defaultdict, deque
import csv
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"scripts"))
from survey_geometry import Alignment, Floor, Grid
from survey_rooms import Survey


def replay_edge(record, right):
    # The field log contains counts and minimum margin, but no pixel corners.
    # Exercise both horizontal directions at the observed margin.
    stats = record["stats"]
    count = stats["id_7"]
    assert count == stats["near_image_edge"] and not record["stable_ids"]
    w,h = 854,480
    x = stats["min_edge_fraction"]*(w-1)
    pixels = np.array([[x,180],[x+100,180],[x+100,280],[x,280]])
    if right:
        pixels[:,0] = (w-1)-pixels[:,0]
    pos = np.array(record["xy"])
    yaw = record["yaw"]
    node = SimpleNamespace(current="R1",camera=(math.pi/3,np.zeros(2),0.,.18),phase=record["phase"],
                           rooms={"R1":{"scanned":False}},fruit={},floor=Mock(),grid=Mock(),fit=Mock(),
                           scan_stats=Counter(),angles=set(),tight_walls=[],still=1,edge_offsets=defaultdict(dict),
                           hits=defaultdict(list),edge_tries=Counter(),pending=deque(),get_logger=Mock(),
                           robot=lambda:(pos,yaw),pose=lambda stamp:(pos,yaw))
    node.floor.interior.return_value = True
    node.grid.wall_in_view.return_value = None
    calls = []
    def stationary_view(name,phase,heading):
        calls.append((phase,heading))
        if len(calls)==1:
            for i in range(count):
                node.pending.append(dict(source_stamp_ns=stats["first_ns"]+i,image_width=w,image_height=h,
                                         ids=[7],labels=["banana"],marker_corners=[pixels]))
            Survey.read_camera(node)
        return True
    node.settled_view = stationary_view
    Survey.observe(node,"R1",record["phase"],yaw)
    assert len(calls)==2 and calls[1][0]=="inside_threshold_refocus" and not node.fruit and not node.hits
    correction = calls[1][1]-yaw
    assert (correction<0)==right and 0<abs(correction)<=.48 and node.rooms["R1"]["edge_ids"]==[7]
    return round(math.degrees(correction),2),node.rooms["R1"]["edge_ids"]


def replay(run):
    obs = [json.loads(line) for line in (run/"observations.jsonl").read_text().splitlines()]
    record = next(o for o in obs if o["room"]=="R1" and o["stats"].get("near_image_edge") and o["stats"].get("id_7"))
    left,hints = replay_edge(record,False)
    right,_ = replay_edge(record,True)
    report = json.loads((run/"survey.json").read_text())
    rooms=report["rooms"]
    rooms["R1"]["edge_ids"]=hints
    floor=Floor(ROOT/"config/survey.yaml","auto")
    transform=report["map_from_reference"]
    rot=np.array(transform["rotation"])
    fit=Alignment(math.atan2(rot[1,0],rot[0,0]),np.array(transform["reference_offset"]),report["scale_xy"])
    with (run/"run-review/r4-registration-replay.csv").open() as stream:
        decisions=list(csv.DictReader(stream))
    grids={}
    for line in (run/"map-history.jsonl").read_text().splitlines():
        data=json.loads(line)
        if data["kind"]=="grid":
            grids[data["stamp_ns"]]=data
    with (run/"motion.csv").open() as stream:
        poses=list(csv.DictReader(stream))
    stamps=[int(row["stamp_ns"]) for row in poses]
    node=SimpleNamespace(fit=fit,floor=floor,rooms=rooms,failed=defaultdict(list),rechecks=Counter(),
                         doors={n:r["entrance"] for n,r in rooms.items() if r.get("entrance")},
                         fruit={r["id"]:n for n,r in rooms.items() if "id" in r},
                         get_logger=Mock(),move=Mock(return_value=False),save=Mock(),
                         inspect_room=Mock(return_value=True),visited=[],attempts=0)
    node.has_missing_hint=lambda room:Survey.has_missing_hint(node,room)
    node.room_choices=Survey.room_choices.__get__(node)
    node.probe_entrance=Survey.probe_entrance.__get__(node)
    node.jambs_reference={n:(door,fit.to_floor(door["jambs_map_xy"])) for n,door in node.doors.items()}
    node.footprint_width=.30  # The field registration replay used the padded 30 cm body.
    for n,door in node.doors.items():
        rect=floor.rooms[n].copy()
        rect[door["axis"]+(2 if door["inward"]<0 else 0)]=door["face"]
        floor.measured_rooms[n]=rect
    count=Counter()
    first=None
    stages=[]
    after_third_probes=defaultdict(list)
    class AwaitingMapChange(Exception):
        pass
    for row in decisions:
        data=grids[int(row["map_received_ns"])]
        pix=cv2.imdecode(np.frombuffer(base64.b64decode(data["png"]),np.uint8),0)[::-1]
        node.grid=Grid(np.where(pix==0,100,np.where(pix==254,0,-1)),data["origin"][:2],data["resolution"])
        pose=poses[max(0,bisect.bisect_right(stamps,int(row["alignment_log_ns"]))-1)]
        pos=np.array([float(pose["x_m"]),float(pose["y_m"])])
        node.robot=lambda:(pos,0.)
        floor.register=Mock(return_value=(fit if row["accepted_fit"]=="True" else None,row["live_alignment_log"]))
        node.wait_for_recovery=Mock(side_effect=AwaitingMapChange)
        # Call the real dispatch entry, with motion/vision outcomes withheld.
        with patch("survey_rooms.coverage_goal",side_effect=AssertionError("unexpected full-field exploration")):
            node.door_probes=defaultdict(list)
            node.rechecks.clear()
            node.inspect_room.reset_mock()
            try:
                Survey.survey_next(node)
            except AwaitingMapChange:
                pass
            assert node.room_in_progress=="R1"
            if node.inspect_room.called:
                assert node.inspect_room.call_args.args[0]=="R1"
                count["reachable_R1_revisit"]+=1
                first=first or row["utc"]
            else:
                count["probe_or_wait_for_R1"]+=1
            # Separate counterfactual: a new indoor view already confirmed ID 7.
            node.fruit[7]="R1"; rooms["R1"]["fruit"]="banana"
            node.door_probes=after_third_probes
            node.move.reset_mock()
            node.inspect_room.reset_mock()
            try:
                Survey.survey_next(node)
            except AwaitingMapChange:
                count["wait_instead_of_roaming"]+=1
            assert not node.inspect_room.called and node.room_in_progress=="R4"
            if node.move.called:
                target=node.move.call_args.args[0]
                assert not any(floor.interior(n,fit.to_floor(target)) for n in rooms)
                stages.append(target.round(3).tolist())
            del node.fruit[7],rooms["R1"]["fruit"]
    assert first and 0<len(stages)<=4 and count["wait_instead_of_roaming"] and not rooms["R4"]["scanned"]
    return dict(source=run.name,field_edge_detections=record["stats"]["id_7"],
                field_edge_frames_confirmed=0,modelled_yaw_correction_deg=dict(left=left,right=right),
                late_snapshots=len(decisions),r1_reachable_decisions=count["reachable_R1_revisit"],
                r1_entrance_probe_or_wait=count["probe_or_wait_for_R1"],
                first_reachable_revisit=first,r4_exterior_stages=stages,
                r4_waiting_snapshots=count["wait_instead_of_roaming"],
                r4_remains_unscanned_without_measured_door=True,
                scope="Recorded map snapshots and final alignment; image sides are modelled. No new camera frames exist in the field replay.")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    result=replay(args.run)
    args.output.write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result))
