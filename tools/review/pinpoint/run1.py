import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim import *
PS=imu_logs()
print("logs with hub data:",len(PS))
grp=collections.OrderedDict()
for P in PS:
    S=series(P); key=(session(P),"auto" if P["isauto"] else "teleop")
    g=grp.setdefault(key,[0,0.0,0,0]); g[0]+=1; g[1]+=max(0,P["tend"]-P["trun"]); g[2]+=sum(1 for s in S["steps"] if abs(s[2])>=5); g[3]+=sum(1 for s in S["steps"] if abs(s[2])>=8)
print("group | logs | run minutes | steps>=5 | steps>=8")
for k,g in grp.items(): print("%s %s | %d | %.1f | %d | %d"%(k[0],k[1],g[0],g[1]/60,g[2],g[3]))
print("\nraw steps >=3 deg (lag-compensated, between very quiet reads):")
for P in PS:
    for (ta,tb,d,ts) in series(P)["steps"]:
        if abs(d)>=3: print("  %s %s %.1f-%.1f %+.1f (largest jump at %.1f)"%(P["name"],"A" if P["isauto"] else "T",ta,tb,d,ts))
