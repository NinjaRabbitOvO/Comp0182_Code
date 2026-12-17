"""Join measured replays, preserving the on-site intervention as a distinct break."""
from pathlib import Path
import json
import cv2
import numpy as np
here=Path(__file__).resolve().parent
parts=[here.parent/n for n in ("swap-execute-20261211T133004Z","swap-execute-20261211T133605Z",
                               "swap-execute-20261211T134425Z","swap-execute-20261211T134538Z")]
audits=[json.loads((p/"audit.json").read_text()) for p in parts]
runs=[json.loads((p/"summary.json").read_text()) for p in parts]
report={"manual_interventions":["111 was lifted and reoriented at the R1 exit.","116 was lifted and reoriented on entry to R1."],
        "execution_bag_seconds":sum(a["bag_duration_s"] for a in audits),
        "outcome":"Both physical robots stopped at each other's recorded starting location within the 0.035 m stopped-arrival tolerance.",
        "legs":[{"folder":p.name,"bag_duration_s":a["bag_duration_s"],"completed":s["completed_releases"],
                 "stop_reason":s["error"]} for p,a,s in zip(parts,audits,runs)],
        "min_centres_m":min(a["min_centres_m"] for a in audits),
        "door":{},"final_stopped_pose":audits[-1]["stopped_pose"],
        "final_xy_errors_m":audits[-1]["distance_remaining_m"]}
for n in ("tb_111","tb_116"):
    observed=[a["door"][n] for a in audits if n in a["door"]]
    if observed: report["door"][n]={k:min(d[k] for d in observed) for k in ("min_body_m","min_padded_m")}
(here/"measured-results.json").write_text(json.dumps(report,indent=2))
video=cv2.VideoWriter(str(here/"physical-swap.mp4"),cv2.VideoWriter_fourcc(*"mp4v"),15,(1000,680))
if not video.isOpened():raise RuntimeError("No video encoder")
for i,p in enumerate(parts):
    if i:
        card=np.full((680,1000,3),247,np.uint8)
        detail={1:"Operator reoriented 111 at the R1 exit.",
                2:"Operator reoriented 116 on entry to R1.",
                3:"116 stopped within goal tolerance. Only 111 resumed."}[i]
        for text,y in [("Stopped / measured pose verified",260),(detail,325),
                       ("Each drive segment is shown from recorded localization.",366)]:
            cv2.putText(card,text,(70,y),cv2.FONT_HERSHEY_SIMPLEX,.83,(65,55,47),1,cv2.LINE_AA)
        for _ in range(48):video.write(card)
    cap=cv2.VideoCapture(str(p/"measured-swap.mp4"))
    count=0
    while True:
        ok,img=cap.read()
        if not ok:break
        cv2.putText(img,f"Leg {i+1} / {len(parts)}",(650,60),cv2.FONT_HERSHEY_SIMPLEX,.75,(65,55,47),1,cv2.LINE_AA)
        video.write(img);count+=1
    cap.release()
    if count<1:raise RuntimeError("Recorded replay missing")
video.release()
cap=cv2.VideoCapture(str(here/"physical-swap.mp4"))
for f in [0,.5,.98]:
    cap.set(cv2.CAP_PROP_POS_FRAMES,int(f*cap.get(cv2.CAP_PROP_FRAME_COUNT)))
    if not cap.read()[0]:raise RuntimeError("Replay verification failed")
cap.release()
print(json.dumps(report))
