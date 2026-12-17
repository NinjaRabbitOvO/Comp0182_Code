"""Make an offline CBS replay using the two control-side map-to-base observations."""
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path
import sys
import cv2
import numpy as np
import yaml

here = Path(__file__).resolve().parent
lab = here.parents[3] / "Lab8/8"
sys.path.insert(0, str(lab))
from scripts.field_swap_plan import plan, passage_schedule

def read(path):
    return json.loads(path.read_text(encoding="utf-8"))

def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")

now = datetime.now(timezone.utc)
out = here.parents[1] / ("real-cbs-" + now.strftime("%Y%m%dT%H%M%SZ"))
status = read(here / "wall-check.json")
live = read(here.parent / "latest.json")
field = lab / "maps/field-320x300"
meta = yaml.safe_load((field / "field.yaml").read_text())
pgm = field / meta["image"]
im = cv2.imread(str(pgm), cv2.IMREAD_GRAYSCALE)
occ = 1 - im[::-1].astype(float) / 255
grid = np.where(occ > meta["occupied_thresh"], 100, np.where(occ < meta["free_thresh"], 0, -1)).astype(np.int8)
served = live["map_messages"]["/map"]
assert hashlib.sha256(grid.tobytes()).hexdigest() == served["data_sha256"]
assert np.isclose(meta["resolution"], served["resolution"]) and im.shape == (served["height"], served["width"])
assert yaml.safe_load((here/"field.yaml").read_text()) == meta and (here/"field.pgm").read_bytes() == pgm.read_bytes()
labels = {"A":"tb_116", "B":"tb_111"}
robots = {}
for key, name in labels.items():
    s = status["robots"][name]
    assert s["scan_frames"] >= 10 and abs(s["map_to_base_age_s"]) < 2 and live["robots"][name]["map_to_base"]
    assert abs(now.timestamp() - (here/"wall-check.json").stat().st_mtime) < 10
    robots[key] = {"namespace":name, "map_tf":s["map_to_base_xy_m"]}
snapshot = dict(frame="map", capture_utc=now.isoformat(), robots=robots, start_rooms={"A":"S1/R8","B":"S2/R1"},
                map=dict(width=served["width"],height=served["height"],origin=meta["origin"],resolution_m=meta["resolution"],
                         data_sha256=served["data_sha256"],pgm_sha256=hashlib.sha256(pgm.read_bytes()).hexdigest(),
                         world_sha256=hashlib.sha256((field/"field.world").read_bytes()).hexdigest()))
out.mkdir()
save(out/"snapshot.json",snapshot)
save(out/"localisation.json",status)
save(out/"scan-fit.json",read(here/"scan-fit.json"))
d = plan(snapshot, tracking_margin=.06)
try:
    d = passage_schedule(d)
except ValueError as exc:
    d["section_grouping_skipped"] = str(exc)
d.update(source="Stationary physical robots; control-side AMCL map-to-base TF",robot_ids=labels,executed=False)
save(out/"plan.json",d)
template=(lab/"scripts/field_swap_view.html").read_text(encoding="utf-8")
template=template.replace("起点来自静止仿真的定位读数。","A 为 116，B 为 111。起点取自实机静止时的 AMCL 定位。此回放仅显示计划。")
(out/"replay.html").write_text(template.replace("__PLAN_JSON__",json.dumps(d)),encoding="utf-8")
print(out, d["cbs_steps"],len(d["releases"]),d["min_peer_m"],d["min_wall_m"],d.get("gate"),d.get("section_grouping_skipped"))
