"""Make H.264 copies from legacy MP4V and check decoded frame counts. Supply ffmpeg executable as first argument."""
import csv, subprocess, sys
from pathlib import Path
D=Path(__file__).resolve().parents[1]
out=D/'Playback'
out.mkdir(exist_ok=True)
exe=sys.argv[1] if len(sys.argv)>1 else 'ffmpeg'
def convert(src,args):
    run=subprocess.run([exe,'-nostdin','-v','error','-xerror','-progress','pipe:1','-nostats','-i',str(src),*args],capture_output=True,text=True,check=True)
    return int([s.split('=')[1] for s in run.stdout.splitlines() if s.startswith('frame=')][-1])
rows=[]
for src in sorted((D/'Evidence').rglob('*.mp4')):
    legacy=b'mp4v' in src.read_bytes()
    dst=out/(src.parent.name+'-'+src.name) if legacy else src
    if legacy and not dst.exists():
        n=convert(src,['-map','0:v:0','-map','0:a?','-c:a','aac','-c:v','libx264','-threads','4','-preset','veryfast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(dst)])
    else:
        n=convert(src,['-f','null','-'])
    if legacy:assert n==convert(dst,['-f','null','-'])
    assert n>0
    rows.append([src.relative_to(D).as_posix(),dst.relative_to(D).as_posix(),n])
    print(dst.name,n,flush=True)
with (D/'Metrics/video.csv').open('w',encoding='utf-8-sig',newline='') as h:
    w=csv.writer(h);w.writerow(['source','playback','decoded_frames']);w.writerows(rows)
