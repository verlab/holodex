# dense_merge.py <dir> <res_m> <mode: gicp|ideal|single> <out.ply> [imu_total_deg]
import numpy as np, glob, sys, os, math
d, res, mode, out = sys.argv[1], float(sys.argv[2]), sys.argv[3], sys.argv[4]
K=np.load(f"{d}/K.npy"); Tbc=np.load(f"{d}/T_base_cam.npy"); fx,fy,cx,cy=K[0,0],K[1,1],K[0,2],K[1,2]
F=sorted(glob.glob(f"{d}/f*.npz")); fr=[np.load(f) for f in F]
t=np.array([float(f["t"]) for f in fr]); T=[f["T_odom_base"] for f in fr]
yaw=np.unwrap([math.atan2(x[1,0],x[0,0]) for x in T])
if mode=="ideal":
    tot=math.radians(float(sys.argv[5])); mv=np.where(np.abs(np.diff(yaw))>math.radians(0.3))[0]
    t0,t1=t[mv[0]],t[mv[-1]+1]; print("motion", round(t1-t0,2),"s")
    T=[]
    for ti in t:
        a=tot*np.clip((ti-t0)/(t1-t0),0,1); X=np.eye(4); X[:2,:2]=[[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]]; T.append(X)
if mode=="single": fr, T = fr[:1], T[:1]
v,u=np.mgrid[0:480,0:640]
keys=[]; sums={}
allk=[]; allp=[]
for f,Tw in zip(fr,T):
    z=f["depth"].astype(np.float32)/1000; m=(z>0.4)&(z<5.0)
    p=np.stack([(u[m]-cx)*z[m]/fx,(v[m]-cy)*z[m]/fy,z[m],np.ones(m.sum())],0)
    w=(Tw@Tbc@p)[:3].T
    if res>0:
        k=np.floor(w/res).astype(np.int64); kk=(k[:,0]+100000)*10**10+(k[:,1]+100000)*10**5+(k[:,2]+50000)
        uk,inv=np.unique(kk,return_inverse=True); acc=np.zeros((len(uk),3)); np.add.at(acc,inv,w); cnt=np.bincount(inv)
        allk.append(uk); allp.append(np.c_[acc,cnt])
    else: allp.append(w)
if res>0:
    K_=np.concatenate(allk); P=np.concatenate(allp); uk,inv=np.unique(K_,return_inverse=True)
    acc=np.zeros((len(uk),4)); np.add.at(acc,inv,P); pts=acc[:,:3]/acc[:,3:]
else: pts=np.concatenate(allp)
h=pts[:,2]; lo,hi=np.percentile(h,[2,98]); c=np.clip((h-lo)/(hi-lo),0,1)
rgb=(np.c_[c, 1-abs(2*c-1), 1-c]*255).astype(np.uint8)
yup=np.c_[pts[:,0],pts[:,2],-pts[:,1]]
with open(out,"w") as o:
    o.write(f"ply\nformat ascii 1.0\ncomment HoloDex dense map ({mode}, res {res} m), Y=up, color=height\nelement vertex {len(pts)}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
    np.savetxt(o,np.c_[yup,rgb],fmt="%.4f %.4f %.4f %d %d %d")
print(out,len(pts),"pts, frames",len(fr))
