"""Heading error of the GICP during the recorded turns: live node logs against OptiTrack (2026-12-17 sessions).
Usage: gicp_turns.py, with the robot_data folder mounted at /d."""
import re,glob,csv,math,os
import numpy as np
L="/d/2026-12-18/load_test/"; P=re.compile(r"\[(\d+\.\d+)\].*Pose=\[([-\d.]+), ([-\d.]+).*RPY=\[[-\d.]+, [-\d.]+, ([-\d.]+)\]")
INL=re.compile(r"\((\d+)%\)")
def log(f):
    R=[];ev=[]
    for l in open(f,errors="replace"):
        m=P.search(l); t=re.search(r"\[(\d{10}\.\d+)\]",l)
        if m: i=INL.search(l); R.append((float(m[1]),float(m[2]),float(m[3]),float(m[4]),float(i[1]) if i else np.nan,"TRACKING_LOST" in l))
        elif t:
            k="lost" if "TRACKING_LOST" in l else "jump" if "Salto" in l else "reject" if "rejeitado" in l else "noconv" if "convergiu" in l else None
            if k: ev.append((float(t[1]),k))
    return np.array(R,float).reshape(-1,6),ev
def mocap(f):
    M=[r for r in csv.DictReader(open(f)) if r["valid"]=="1"]; t=np.array([float(r["t"]) for r in M]); y=np.array([float(r["yaw"]) for r in M])
    u="rad" if np.abs(y).max()<3.2 else "deg"; return t,np.degrees(np.unwrap(y if u=="rad" else np.radians(y))),u
for run,f in(("quadrado_20261218a","odom_q.log"),("quadrado_20261218b","odom_qb.log")):
    R,ev=log(L+f); t,y,u=mocap(L+"runs/"+run+"_mocap.csv"); g=np.arange(t[0],min(t[-1],R[-1,0]),.25); Y=np.interp(g,t,y)
    w=np.gradient(np.convolve(np.pad(Y,4,"edge"),np.ones(9)/9,"valid"),g); on=np.flatnonzero(np.abs(w)>14); a,b=max(on[0]-4,0),min(on[-1]+8,len(g)-1)
    G=np.interp(g,R[:,0],np.degrees(np.unwrap(np.radians(R[:,3])))); lost=np.interp(g,R[:,0],R[:,5]); inl=np.interp(g,R[:,0],R[:,4])
    print(f"== {run}: mocap in {u}, log every {np.median(np.diff(R[:,0])):.2f} s, turn {g[a]-t[0]:.1f}-{g[b]-t[0]:.1f} s")
    print("   t   truth   GICP   err  inliers% flagged_lost | events in the last second")
    for k in range(a,b+1,4):
        e=[x for tt,x in ev if g[k]-1<tt<=g[k]]; print(" %5.1f %6.1f %6.1f %+6.1f  %3.0f  %d | %s"%(g[k]-g[a],Y[k]-Y[a],G[k]-G[a],G[k]-G[a]-Y[k]+Y[a],inl[k],lost[k]>.5,{x:e.count(x) for x in set(e)} or ""))
print("\n== turns seen by the GICP in every live log (heading runs of more than 45 deg)")
for f in sorted(glob.glob(L+"odom*.log"),key=os.path.getmtime):
    R,ev=log(f)
    if len(R)<5: continue
    t=R[:,0]; y=np.degrees(np.unwrap(np.radians(R[:,3]))); r=np.abs(np.gradient(y,t)); on=r>5; i=0; n=0
    while i<len(t):
        if on[i]:
            j=i
            while j+1<len(t) and (on[j+1] or (j+2<len(t) and on[j+2])) : j+=1
            a,b=max(i-1,0),min(j+1,len(t)-1)
            if abs(y[b]-y[a])>45: 
                s=[x for tt,x in ev if t[a]<=tt<=t[b]]; print(f"  {os.path.basename(f):14s} {t[a]:.0f} dur {t[b]-t[a]:5.1f} s  GICP {y[b]-y[a]:+7.1f} deg  inliers min {np.nanmin(R[a:b+1,4]):.0f}% flagged {100*R[a:b+1,5].mean():.0f}% events { {x:s.count(x) for x in set(s)} }"); n+=1
            i=j
        i+=1
    print(f"  {os.path.basename(f):14s} {len(R)} lines {(t[-1]-t[0])/60:.0f} min, {n} turns")
