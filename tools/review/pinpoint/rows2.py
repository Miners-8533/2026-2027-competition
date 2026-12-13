import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math
from pplib import *
f=ROOT+"/"+sys.argv[1]; t0=float(sys.argv[2]); t1=float(sys.argv[3])
L=Log(f)
names=("t","loop_ms","loop_max_ms","x","y","hdg_deg","pp_w_dps","pp_enc_x","pp_enc_y","pp_loop_us","pp_hz","pp_loop_us_max","pp_notready","pp_updates","imu_read_us","volt","imu_yaw_deg")
c={n:L.col(n) for n in names}; st=L.col("pp_status",str)
print(" ".join(names))
for i in range(len(c["t"])):
    if t0<=c["t"][i]<=t1:
        print(" ".join(("%g"%c[n][i]) if c[n] else "-" for n in names), st[i])
for te,e in L.events:
    if t0<=te<=t1 and (e.startswith(("SLOW LOOP","PINPOINT","WARNING","LOOP PROFILE"))): print("E %.3f %s"%(te,e[:330]))
