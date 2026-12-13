import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, collections, statistics as st
from pplib import *
bins=[0,1,10,20,30,40,50,60,80,400]
cnt=collections.Counter(); base=collections.Counter(); cntw=collections.Counter(); basew=collections.Counter()
wb=[0,5,30,60,100,150,250,2000]
perlog=[]
for f in logs(("auto","teleop")):
    L=Log(f)
    if not L.rows or not L.has("pp_loop_us_max"): continue
    lu=L.col("pp_loop_us_max"); vx=L.col("pp_vx"); vy=L.col("pp_vy"); s=L.col("pp_status",str); w=L.col("pp_w_dps"); t=L.col("t")
    x=L.col("x"); y=L.col("y")
    nl=0
    for i in range(1,len(lu)):
        if s[i]!="READY": continue
        dt=t[i]-t[i-1]
        if dt<=0 or dt>0.5: continue
        sp=math.hypot(x[i]-x[i-1],y[i]-y[i-1])/dt   # speed from positions (velocity column glitches at catch-up)
        sp=min(sp,399)
        b=max(k for k in range(len(bins)-1) if sp>=bins[k]); bw=max(k for k in range(len(wb)-1) if abs(w[i])>=wb[k]) if abs(w[i])<2000 else len(wb)-2
        base[b]+=1; basew[bw]+=1
        if 1500<lu[i]<20000: cnt[b]+=1; cntw[bw]+=1; nl+=1
    perlog.append((short(f),nl,(t[-1]-t[0])/60))
print("speed bin (in/s): rows | long-loop rows | per 1000 rows")
for k in range(len(bins)-1): print("%3d-%3d: %6d | %3d | %.2f"%(bins[k],bins[k+1],base[k],cnt[k],1000*cnt[k]/max(1,base[k])))
print("turn rate bin (dps): rows | long-loop rows | per 1000 rows")
for k in range(len(wb)-1): print("%3d-%3d: %6d | %3d | %.2f"%(wb[k],wb[k+1],basew[k],cntw[k],1000*cntw[k]/max(1,basew[k])))
print("logs with most long loops:")
for p in sorted(perlog,key=lambda p:-p[1])[:14]: print("  %s %d in %.1f min"%p)
print("logs >1 min with zero:", sum(1 for p in perlog if p[1]==0 and p[2]>1), "of", sum(1 for p in perlog if p[2]>1))
