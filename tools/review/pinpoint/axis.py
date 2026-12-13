import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math
from pplib import *
# fit the robot's turn axis in the hub frame from relative rotations
sx=sy=sz=0.0; per=[]
for f in logs(("auto","teleop")):
    L=Log(f)
    if not L.rows or not L.has("imu_qw"): continue
    qw=L.col("imu_qw"); qx=L.col("imu_qx"); qy=L.col("imu_qy"); qz=L.col("imu_qz"); ru=L.col("imu_read_us")
    idx=[i for i in range(len(qw)) if not math.isnan(qw[i]) and ru[i]>0 and not (abs(qw[i]-1)<1e-6)]
    if len(idx)<20: continue
    q0=(qw[idx[0]],qx[idx[0]],qy[idx[0]],qz[idx[0]])
    ax=ay=az=0.0
    for i in idx[1:]:
        q0w,q0x,q0y,q0z=q0; w,x,y,z=qw[i],qx[i],qy[i],qz[i]
        rw=q0w*w+q0x*x+q0y*y+q0z*z
        rx=q0w*x-q0x*w-q0y*z+q0z*y
        ry=q0w*y+q0x*z-q0y*w-q0z*x
        rz=q0w*z-q0x*y+q0y*x-q0z*w
        s=math.sqrt(rx*rx+ry*ry+rz*rz)
        if s<0.26: continue   # under ~30 deg of rotation: axis poorly defined
        sg=1.0 if rx>0 else -1.0
        ax+=sg*rx/s*s; ay+=sg*ry/s*s; az+=sg*rz/s*s
    nrm=math.sqrt(ax*ax+ay*ay+az*az)
    if nrm>5:
        per.append((short(f),ax/nrm,ay/nrm,az/nrm)); sx+=ax; sy+=ay; sz+=az
n=math.sqrt(sx*sx+sy*sy+sz*sz); v=(sx/n,sy/n,sz/n)
print("turn axis in the hub frame: (%.4f, %.4f, %.4f); angle from the hub x axis %.2f deg"%(v[0],v[1],v[2],math.degrees(math.acos(v[0]))))
import statistics as st
dev=[math.degrees(math.acos(min(1,p[1]*v[0]+p[2]*v[1]+p[3]*v[2]))) for p in per]
print("per-log axis deviation from the mean: median %.2f max %.2f deg (n %d)"%(st.median(dev),max(dev),len(dev)))
