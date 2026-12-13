import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, collections, statistics as st
from pplib import *
day=collections.defaultdict(lambda:[0,0,0.0,collections.Counter()])
for f in logs(("auto","teleop")):
    L=Log(f)
    if not L.rows or not L.has("pp_loop_us_max"): continue
    lu=L.col("pp_loop_us_max"); t=L.col("t"); s=L.col("pp_status",str)
    d=day[short(f)[:5]]
    for i,v in enumerate(lu):
        if s[i]!="READY" or math.isnan(v): continue
        d[0]+=1
        if v>1500:
            d[1]+=1; d[3][int(v//500)*500]+=1
    d[2]+=t[-1]-t[0]
for k,d in day.items():
    print(k,"rows",d[0],"rows with device loop >1.5 ms:",d[1],"per min %.2f"%(d[1]/(d[2]/60)),dict(sorted(d[3].items())))
