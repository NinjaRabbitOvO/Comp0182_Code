"""Render 4x true-pose recordings, using one simulated time base."""
import bisect, csv, math, os, subprocess, sys, shutil
import tempfile
from pathlib import Path
from audit import OUT,truth,read

sys.path.insert(0,str(OUT.parents[2]/'Lab8/8/results/.offline-deps'))
import cv2 as cv
import numpy as np

C={'A':(134,126,0),'B':(32,86,202)}
INK=(57,48,28)
SUB=(115,105,85)
BG=(249,248,243)
FPS=15
SPEED=4

def point(x,y):
    return round(32+180*x),round(667-180*y)

def label(im,txt,x,y,scale=.55,c=INK,th=1):
    cv.putText(im,txt,(x,y),cv.FONT_HERSHEY_SIMPLEX,scale,c,th,cv.LINE_AA)

class Clip:
    def __init__(self,folder):
        self.folder=folder
        self.plan=read(folder/'plan.json')
        self.report=read(folder/'audit.json')
        self.mode=self.plan['mode']
        self.t0=self.report['sim_start_ns']
        self.duration=self.report['elapsed_sim_s']
        with (folder/'events.csv').open() as f:
            events=list(csv.DictReader(f))
        self.events=events
        self.marks=[(int(r['sim_ns'])-self.t0)/1e9 for r in events]
        raw=list(truth(folder))
        self.times=[(ns-self.t0)/1e9 for ns,p in raw]
        self.at=[p for ns,p in raw]
        self.minima=np.minimum.accumulate([math.dist(p['A'][:2],p['B'][:2]) for p in self.at])
        self.base=np.full((784,640,3),BG,np.uint8)
        cv.rectangle(self.base,point(0,3),point(3.2,0),(255,255,255),-1)
        for x in range(1,32):
            cv.line(self.base,point(x/10,0),point(x/10,3),(244,241,236),1)
        for y in range(1,30):
            cv.line(self.base,point(0,y/10),point(3.2,y/10),(244,241,236),1)
        for x,y,u,v in self.plan['walls']:
            cv.rectangle(self.base,point(x,y),point(u,v),(77,66,45),-1)
        for k,r in self.plan['routes'].items():
            cv.polylines(self.base,[np.int32([point(*p) for p in r])],False,(196,190,177),3,cv.LINE_AA)
        for tag,x,y in [('R1',.39,2.51),('R8',2.63,.5),('R2',1.51,2.43),('R7',1.51,.5),('R3',2.45,2.43),('R6',.55,.5),('R5',2.72,1.48),('R4',.26,1.8)]:
            label(self.base,tag,*point(x,y),.51,(159,147,129))
        title='TWIN STAR 02    /    GAZEBO     +     CBS'
        if (folder/'bias.json').exists():
            b=read(folder/'bias.json')
            def desc(k):
                return '/'.join(f'{v:+d}' for v in b[k])
            title=f"STAR 02   /   TEST {folder.name.split('-')[-1]}    AMCL  mm,mm,deg    116 {desc('A')}    111 {desc('B')}"
        label(self.base,title,32,30,.41 if (folder/'bias.json').exists() else .46,SUB)
        label(self.base,self.mode.upper(),32,73,.95,INK,2)
        label(self.base,'116   R8 > R1',32,108,.53,C['A'],2)
        label(self.base,'111   R1 > R8',197,108,.53,C['B'],2)
        label(self.base,'TRUE POSES     /    4x',420,108,.47,SUB)
        self.hist={k:[] for k in C}
        self.cursor=bisect.bisect_left(self.times,0)
    def frame(self,t):
        im=self.base.copy()
        i=max(0,bisect.bisect_right(self.times,t)-1)
        e=self.events[max(0,bisect.bisect_right(self.marks,t)-1)]
        s=self.at[i]
        done=t>=self.duration
        state={'orient':'Turn','begin':'Check','follow':'Track','centering':'Align R1','arrived':'Arrive'}.get(e['event'],'Ready')
        if done:state='Complete' if self.report['passed'] else 'Stopped'
        step=e['batch']
        label(im,('' if done else step+'  /  ')+state,262,71,.58,INK)
        label(im,f'{min(t,self.duration):.1f} s',505,71,.62,INK,2)
        for k in C:
            for p in self.at[self.cursor:i+1]:
                u=point(*p[k][:2])
                if not self.hist[k] or self.hist[k][-1]!=u:self.hist[k].append(u)
            if len(self.hist[k])>1:
                cv.polylines(im,[np.int32(self.hist[k])],False,C[k],3,cv.LINE_AA)
        self.cursor=i+1
        a,b=[point(*s[k][:2]) for k in C]
        for z in np.arange(0,1,.05):
            p=lambda v:tuple(round(x+v*(y-x)) for x,y in zip(a,b))
            cv.line(im,p(z),p(z+.023),SUB,1,cv.LINE_AA)
        for k in C:
            x,y,h=s[k]
            def proj(u,v):return point(x+u*math.cos(h)-v*math.sin(h),y+v*math.cos(h)+u*math.sin(h))
            poly=np.int32([proj(.13,.13),proj(.13,-.13),proj(-.13,-.13),proj(-.13,.13)])
            cv.fillConvexPoly(im,poly,C[k],cv.LINE_AA)
            cv.arrowedLine(im,proj(-.07,0),proj(.092,0),(255,255,255),3,cv.LINE_AA,tipLength=.36)
        gap=math.dist(s['A'][:2],s['B'][:2])
        label(im,'Centre distance',32,702,.47,SUB)
        label(im,'Minimum',238,702,.47,SUB)
        label(im,'Goal error  116 / 111',399,702,.47,SUB)
        label(im,f'{gap:.3f} m',32,735,.75,INK,2)
        label(im,f'{self.minima[i]:.3f} m',238,735,.75,INK,2)
        errors=[1000*math.dist(s[k][:2],self.plan['goals'][k]) for k in C]
        label(im,f'{errors[0]:.1f} / {errors[1]:.1f} mm',399,735,.54,INK,1)
        cv.line(im,(32,761),(608,761),(216,213,204),4)
        cv.line(im,(32,761),(32+round(576*min(t/self.duration,1)),761),C['A'],4)
        return im

def write(folders):
    clips=[Clip(f) for f in folders]
    duration=max(c.duration for c in clips)
    count=math.ceil(duration*FPS/SPEED)+FPS
    out=folders[0]/'recording.mp4' if len(clips)==1 else OUT/'comparison.mp4'
    size=(640*len(clips),784)
    encoder=os.environ.get('FFMPEG') or shutil.which('ffmpeg')
    if encoder:
        codec=['-c:v','h264_nvenc','-cq','18','-b:v','0'] if os.environ.get('STAR2_NVENC')=='1' else ['-c:v','libx264','-crf','18']
        tmp=tempfile.TemporaryDirectory(dir=OUT)
    else:
        video=cv.VideoWriter(str(out),cv.VideoWriter_fourcc(*'mp4v'),FPS,size)
        assert video.isOpened()
    for i in range(count):
        t=i*SPEED/FPS
        im=np.hstack([clip.frame(t) for clip in clips])
        if encoder:
            if not cv.imwrite(str(Path(tmp.name)/f'{i:05}.png'),im):raise IOError('Frame write failed')
        else:video.write(im)
        if i==count-1:cv.imwrite(str(out.with_suffix('.png')),im)
    if encoder:
        subprocess.run([encoder,'-v','error','-y','-framerate',str(FPS),'-i',str(Path(tmp.name)/'%05d.png'),
            '-an',*codec,'-pix_fmt','yuv420p','-movflags','+faststart',str(out)],check=True)
        tmp.cleanup()
    else:video.release()
    verify=cv.VideoCapture(str(out))
    for i in [0,count//2,count-1]:
        verify.set(cv.CAP_PROP_POS_FRAMES,i)
        ok,img=verify.read()
        assert ok and img.shape[:2]==(size[1],size[0])
    assert int(verify.get(cv.CAP_PROP_FRAME_COUNT))==count
    verify.release()
    print(out,count,round(count/FPS,2),'s',flush=True)

if __name__=='__main__':write([OUT/n for n in sys.argv[1:]])
