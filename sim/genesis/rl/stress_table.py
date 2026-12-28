"""Means of odom_stress / ceiling_probe text outputs: J, square path [cm] and yaw oscillation [deg] per condition.  usage: stress_table.py FILE [FILE ...]"""
import re,sys,collections as C
D=C.defaultdict(list);lv=[];ct=[]
for f in sys.argv[1:]:
    for l in open(f):
        m=re.match(r"(RES|PATH|OSC) (\S+)\s+(\S+)\s+lab_square:([\d.]+)",l)
        if not m: continue
        k,L,c=m[1],m[2],m[3]
        lv.append(L) if L not in lv else 0; ct.append(c) if c not in ct else 0
        D[k,L,c].append(float(re.search(r" J ([\d.]+)",l)[1]) if k=="RES" else float(m[4]))
a=lambda x:sum(x)/len(x) if x else float('nan')
for k,n in(("RES","J"),("PATH","path sq"),("OSC","osc sq")):
    print(n.ljust(12)+"".join(c.rjust(9) for c in ct))
    for L in lv: print(L.ljust(12)+"".join(f"{a(D[k,L,c]):9.2f}" for c in ct))
    print("mean".ljust(12)+"".join(f"{a([a(D[k,L,c]) for L in lv if D[k,L,c]]):9.2f}" for c in ct))
