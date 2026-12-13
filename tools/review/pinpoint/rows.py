import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math
from pplib import *
# usage: rows.py <date/file> t0 t1 [every]
f=ROOT+"/"+sys.argv[1]; t0=float(sys.argv[2]); t1=float(sys.argv[3]); ev=int(sys.argv[4]) if len(sys.argv)>4 else 1
L=Log(f)
c={n:L.col(n) for n in ("t","x","y","hdg_deg","pp_vx","pp_vy","pp_w_dps","pp_enc_x","pp_enc_y","pp_notready","pp_hz","imu_qw","imu_qx","imu_qy","imu_qz","imu_read_us","volt","cmd_fwd","cmd_left","cmd_turn","a_lf","a_lb","a_rb","a_rf")}
st=L.col("pp_status",str)
t=c["t"]; n=len(t)
q0=None; imu=[float('nan')]*n
for i in range(n):
    if c["imu_qw"] and not math.isnan(c["imu_qw"][i]):
        q=(c["imu_qw"][i],c["imu_qx"][i],c["imu_qy"][i],c["imu_qz"][i])
        if q0 is None: q0=q
        imu[i]=yaw_x(q0,q)
imu=unwrap(imu); pp=unwrap(c["hdg_deg"])
off=None
print("t x y hdg | vx vy w | encx ency | imu pp-imu fresh | volt cmd(f,l,t) amps st")
k=0
for i in range(n):
    if off is None and not math.isnan(imu[i]): off=pp[i]-imu[i]
    if t[i]<t0 or t[i]>t1: continue
    k+=1
    if k%ev: continue
    fresh = c["imu_read_us"] and c["imu_read_us"][i]>0
    am=" ".join("%.1f"%c[a][i] for a in ("a_lf","a_lb","a_rb","a_rf")) if c["a_lb"] else ""
    print("%.2f %7.2f %7.2f %7.1f | %6.1f %6.1f %7.1f | %d %d | %8.1f %+6.1f %s | %.1f %+.2f %+.2f %+.2f | %s %s"%(t[i],c["x"][i],c["y"][i],c["hdg_deg"][i],c["pp_vx"][i],c["pp_vy"][i],c["pp_w_dps"][i],c["pp_enc_x"][i],c["pp_enc_y"][i],imu[i]+(off or 0),pp[i]-imu[i]-(off or 0),"*" if fresh else " ",c["volt"][i],c["cmd_fwd"][i],c["cmd_left"][i],c["cmd_turn"][i],am,st[i] if st else ""))
for te,e in L.events:
    if t0<=te<=t1 and e.startswith(("WALL SNAP","CORNER","PINPOINT","POSE")): print("E %.2f %s"%(te,e[:200]))
