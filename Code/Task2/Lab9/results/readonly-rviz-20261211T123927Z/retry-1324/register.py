"""Register independent stationary scans to the previous verified field survey."""
import json,math
from pathlib import Path
import cv2,numpy as np
root=Path(__file__).resolve().parent
def load(p):return json.loads(p.read_text())
def cloud(fr):
    r=np.asarray(fr["r"],float);ids=np.flatnonzero(np.isfinite(r))
    a=fr["angle"]+ids*fr["inc"]
    return np.column_stack((np.cos(a),np.sin(a)))*r[ids,None]
def rotation(y):
    c,s=math.cos(y),math.sin(y)
    return np.array([[c,-s],[s,c]])
orig=load(root.parent/"localisation/cbs-survey.json")
orig_fit=load(root.parent/"localisation/scan-fit.json")
p=root/"clearance/localisation"
new=load(p/"cbs-survey.json");new_fit=load(p/"scan-fit.json")
result={}
for n in new:
    f=orig_fit[n][0]
    train=np.vstack([cloud(i) for i in orig[n]["frames"][::10]])
    target=(train@rotation(math.radians(f["laser_yaw_deg"])).T+f["laser_xy_m"]).astype(np.float32)
    tree=cv2.flann_Index(target,dict(algorithm=1,trees=4))
    def errors(a,x,y,h):
        q=a@rotation(h).T+[x,y]
        ix,d=tree.knnSearch(q.astype(np.float32),1,params={"checks":48})
        return q,target[ix[:,0]],np.sqrt(d[:,0])
    result[n]=[]
    for frame in new[n]["frames"][::20]:
        a=cloud(frame)
        x,y=new_fit[n][0]["laser_xy_m"]; h=math.radians(new_fit[n][0]["laser_yaw_deg"])
        for _ in range(90):
            q,b,d=errors(a,x,y,h)
            keep=d<=np.percentile(d,83)
            aa,bb=a[keep],b[keep];ac,bc=aa.mean(0),bb.mean(0)
            u,_,vt=np.linalg.svd((aa-ac).T@(bb-bc))
            R=vt.T@u.T
            if np.linalg.det(R)<0:raise ValueError("Reflected scan match")
            nx,ny=bc-R@ac;nh=math.atan2(R[1,0],R[0,0])
            done=abs(nx-x)+abs(ny-y)+abs(math.remainder(nh-h,2*math.pi))<1e-6
            h,x,y=nh,float(nx),float(ny)
            if done:break
        _,_,d=errors(a,x,y,h)
        result[n].append([x,y,math.degrees(h),float(np.median(d)),float(np.mean(d<.035))])
    print(n,np.round(result[n],3).tolist())
(root/"scan-registration.json").write_text(json.dumps(result,indent=2))
