"""Read-only recovery of depth frames from the truncated rosbag quadrado_20261218b: walks the SQLite leaf pages and
rebuilds each record from its overflow chain. Usage: robot_data mounted at /d, output folder at /o (contact sheet, PGM)."""
# read-only: walk the table leaf pages of the damaged rosbag, rebuild the records from their overflow chains
import mmap,struct,collections
import numpy as np
F="/d/2026-12-18/load_test/runs/quadrado_20261218b/quadrado_20261218b_0.db3"; t0=1797553396.071802
fh=open(F,"rb"); m=mmap.mmap(fh.fileno(),0,access=mmap.ACCESS_READ); U=struct.unpack(">H",m[16:18])[0]; U=65536 if U==1 else U; np_=len(m)//U
print("header",m[:15],"page",U,"pages in file",np_,"pages in header",struct.unpack(">I",m[28:32])[0])
def vi(b,o):
    v=0
    for k in range(9):
        c=b[o+k]
        if k==8: return (v<<8)|c,o+9
        v=(v<<7)|(c&127)
        if c<128: return v,o+k+1
rec=[];bad=0
for p in range(1,np_):
    b=p*U
    if m[b]!=0x0d: continue
    pg=m[b:b+U]; n=struct.unpack(">H",pg[3:5])[0]
    if n==0 or n>200: continue
    for k in range(n):
        try:
            o,=struct.unpack(">H",pg[8+2*k:10+2*k]); P,o=vi(pg,o); rid,o=vi(pg,o)
            X=U-35; loc=P
            if P>X: M=(U-12)*32//255-23; K=M+(P-M)%(U-4); loc=K if K<=X else M
            h,q=vi(pg,o); ty=[]; 
            while q<o+h: s,q=vi(pg,q); ty.append(s)
            if len(ty)!=4 or ty[3]<12 or ty[3]%2: continue
            q=o+h; col=[]
            for s in ty[:3]:
                L={0:0,1:1,2:2,3:3,4:4,5:6,6:8,8:0,9:0}[s]; col.append(int.from_bytes(pg[q:q+L],"big",signed=True) if L else (1 if s==9 else 0)); q+=L
            rec.append((rid,col[1],col[2]*1e-9-t0,P,loc,o,q,p,(ty[3]-12)//2))
        except Exception: bad+=1
print("records",len(rec),"unparsed cells",bad,"sizes",collections.Counter((r[1],r[8]) for r in rec).most_common(8))
def blob(r):
    _,_,_,P,loc,o,q,p,L=r; b=p*U; d=m[b+q:b+o+loc]; nx,=struct.unpack(">I",m[b+o+loc:b+o+loc+4]) if P>loc else (0,); out=[d]; n=len(d)
    while nx and n<L:
        if nx>np_: return None
        a=(nx-1)*U; out.append(m[a+4:a+U]); n+=U-4; nx,=struct.unpack(">I",m[a:a+4])
    d=b"".join(out); return d[:L] if len(d)>=L else None
def img(d):
    n,=struct.unpack_from("<I",d,12); o=16+n; o=4+((o-4+3)//4)*4; h,w,n=struct.unpack_from("<III",d,o); o+=12+n
    o=4+((o+1-4+3)//4)*4; step,n=struct.unpack_from("<II",d,o); return np.frombuffer(d,"<u2",count=n//2,offset=o+8).reshape(h,step//2)[:,:w]
I=sorted((r for r in rec if r[8]>600000),key=lambda r:r[2]); print("depth frames",len(I),"t %.1f .. %.1f"%(I[0][2],I[-1][2]) if I else "")
want=[20,31,32.5,33.5,34,34.5,35,35.5,36,37,39,40,41,42,43,45,47,49,51,54]; keep=[];lost=0
for q in want:
    c=[r for r in I if r[2]>=q][:6]; a=None
    for r in c:
        d=blob(r)
        try: a=img(d) if d else None
        except Exception: a=None
        if a is not None and a.shape==(480,640): break
        a=None
    ok=a is not None; print(q,"ok" if ok else "unreadable", "t %.2f median %d mm, nearer than 1.2 m %.2f of image"%(r[2],np.median(a[a>0]),((a>0)&(a<1200)).mean()) if ok else ""); keep.append(a[::3,::3] if ok else np.zeros((160,214),"u2"))
H,W=keep[0].shape; R=5; S=np.zeros((4*(H+4),R*(W+4)),np.uint8)
for k,a in enumerate(keep):
    a=a[:H,:W].astype(float); g=np.where(a>0,255-np.clip(a/6500,0,1)*215,0).astype(np.uint8); r,c=divmod(k,R); S[r*(H+4):r*(H+4)+H,c*(W+4):c*(W+4)+W]=g
open("/o/depth_b.pgm","wb").write(b"P5 %d %d 255\n"%S.shape[::-1]+S.tobytes())
