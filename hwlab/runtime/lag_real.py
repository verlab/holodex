"""Delay and gain from the wheel command (after the firmware ramp) to the body velocity seen by OptiTrack, per run.
Usage: lag_real.py, with the holodex_runs folder mounted at /d. Includes the OptiTrack latency and ~1 control step."""
import json,glob,math,sys
import numpy as np
from numpy.linalg import lstsq
for d in sorted(glob.glob("/d/*_s1")+glob.glob("/d/*_sq*")):
    if "_dry" in d: continue
    R=[json.loads(x) for x in open(d+"/steps.jsonl")]
    ok=[r["truth"] is not None and r["truth"]["valid"] for r in R]
    if np.mean(ok)<.98: continue
    tr=np.array([[r["truth"][k] if o else np.nan for k in("x","y","yaw")] for r,o in zip(R,ok)])
    for c in range(3):
        g=~np.isnan(tr[:,c]); tr[:,c]=np.interp(np.arange(len(tr)),np.flatnonzero(g),tr[g,c])
    v=(tr[2:]-tr[:-2])/.04; y=tr[1:-1,2]; vb=np.c_[np.cos(y)*v[:,0]+np.sin(y)*v[:,1],-np.sin(y)*v[:,0]+np.cos(y)*v[:,1],v[:,2]]
    fw=np.array([r["w_fw"] for r in R])[:,[0,2,1,3]][1:-1]           # -> FL FR RL RR
    rr=.0625; TW=lambda w:np.c_[w.sum(1)*rr/4,(-w[:,0]+w[:,1]+w[:,2]-w[:,3])*rr/4,(-w[:,0]+w[:,1]-w[:,2]+w[:,3])*rr/4/.385]
    # firmware ramp on the sent command
    s=np.zeros(4); F=[]
    for w in fw: s=s+np.clip(w-s,-.589,.589); F.append(s.copy())
    c=TW(np.array(F)); out=[]
    for a,n in enumerate(("vx","vy","wz")):
        if c[:,a].std()<1e-3: out.append(n+" -"); continue
        best=max(((np.corrcoef(c[:len(c)-L,a],vb[L:,a])[0,1],L) for L in range(0,16)))
        L=best[1]; k=np.polyfit(c[:len(c)-L,a],vb[L:,a],1)[0]; out.append("%s lag %d ms r %.2f gain %.2f"%(n,20*L,best[0],k))
    print(d.split("/")[-1]," | ".join(out))
