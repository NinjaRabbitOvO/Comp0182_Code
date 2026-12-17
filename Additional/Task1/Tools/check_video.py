"""Offline sequential decode of the archived MP4 files with OpenCV."""
import csv
from pathlib import Path
import cv2
root=Path(__file__).resolve().parents[1]
rows=[]
for p in sorted((root/'Evidence').rglob('*.mp4')):
    cap=cv2.VideoCapture(str(p))
    n=int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps=cap.get(cv2.CAP_PROP_FPS)
    read=0
    while True:
        ok,frame=cap.read()
        if not ok:break
        assert frame.size>0
        read+=1
    cap.release()
    rows.append([p.relative_to(root).as_posix(),n,read,fps,round(read/fps,2) if fps else 0,read==n and read>0])
with (root/'Metrics/video-check.csv').open('w',newline='',encoding='utf-8-sig') as fo:
    w=csv.writer(fo);w.writerow(['file','declared','decoded','fps','video_seconds','passed']);w.writerows(rows)
print(len(rows),'videos;',sum(r[2] for r in rows),'frames; failures:',[r[0] for r in rows if not r[-1]])
assert rows and all(r[-1] for r in rows)
