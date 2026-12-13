import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math
from simlib import *
tot=0; n=0
for P in imu_logs():
    L=P["L"]; t=L.col("t"); qw=L.col("imu_qw"); qx=L.col("imu_qx"); qy=L.col("imu_qy"); qz=L.col("imu_qz"); ru=L.col("imu_read_us"); v=L.col("volt")
    tt=P["tt"]; n+=len(tt)
    bad=[k for k in range(len(tt)) if P["tilt"][k]>40]
    if bad:
        tot+=len(bad)
        # raw quaternion of the bad reads
        rows=[i for i in range(len(t)) if ru[i]>0 and not math.isnan(qw[i])]
        s=[]
        for k in bad[:4]:
            i=rows[k]; s.append("t=%.1f q=(%.3f,%.3f,%.3f,%.3f) read %d us volt %.1f"%(t[i],qw[i],qx[i],qy[i],qz[i],ru[i],v[i]))
        print(P["name"],"bad hub reads:",len(bad),"of",len(tt),"| run end %.1f | "%P["tend"]," ; ".join(s))
print("total",tot,"of",n)
