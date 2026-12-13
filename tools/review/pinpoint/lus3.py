import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, collections
from pplib import *
day=collections.defaultdict(lambda:[0,0,0,0])
ses=collections.OrderedDict()
for f in logs(("auto","teleop")):
    L=Log(f)
    if not L.rows or not L.has("pp_loop_us_max"): continue
    lu=L.col("pp_loop_us_max"); s=L.col("pp_status",str); t=L.col("t"); x=L.col("x"); y=L.col("y")
    d=short(f)[:5]; hh=short(f)[6:8]
    key=d+" "+hh+"h"
    b=ses.setdefault(key,[0,0,0,0,0])
    b[4]+=sum(1 for te,e in L.events if e.startswith("PINPOINT fault"))
    for i in range(1,len(lu)):
        if s[i]!="READY": continue
        dt=t[i]-t[i-1]
        if dt<=0 or dt>0.5: continue
        sp=math.hypot(x[i]-x[i-1],y[i]-y[i-1])/dt
        fast = sp>=30
        b[0 if fast else 2]+=1
        if 1500<lu[i]<20000: b[1 if fast else 3]+=1
print("session (day hour) | fast rows (>=30 in/s) | long loops in them | per 1000 | slow rows | long | per 1000 | bad-read events")
for k,b in ses.items():
    if b[0]+b[2]<300: continue
    print("%s | %d | %d | %.1f | %d | %d | %.2f | %d"%(k,b[0],b[1],1000*b[1]/max(1,b[0]),b[2],b[3],1000*b[3]/max(1,b[2]),b[4]))
