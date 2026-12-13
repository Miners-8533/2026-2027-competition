import os, re, math, glob
ROOT = r"C:/Users/mkbla/Documents/FTC/2026-BIOBUZZ-PROD/robot-logs"
def logs(kinds=("auto","teleop","bringup")):
    out=[]
    for d in sorted(glob.glob(ROOT+"/2026-*")):
        for f in sorted(glob.glob(d+"/*.log")):
            k=os.path.basename(f).split("_")[-1][:-4]
            if k in kinds: out.append(f)
    return out
def short(f):
    return os.path.basename(os.path.dirname(f))[5:]+" "+os.path.basename(f)[:-4]
def fl(s):
    try: return float(s)
    except: return float('nan')
class Log:
    def __init__(self,path):
        self.path=path; self.head=[]; self.cols=None; self.rows=[]; self.events=[]
        with open(path,encoding="utf-8",errors="replace") as fh:
            for line in fh:
                line=line.rstrip("\n")
                if line.startswith("#"): self.head.append(line)
                elif line.startswith("H,"):
                    self.cols=line.split(",")[1:]; self.idx={c:i for i,c in enumerate(self.cols)}
                elif line.startswith("S,"):
                    p=line.split(",")[1:]
                    if self.cols and len(p)==len(self.cols): self.rows.append(p)
                    elif self.cols and len(p)==len(self.cols)-1 and 'a_lf' in self.idx:
                        k=self.idx['a_lf']; self.rows.append(p[:k]+['']+p[k:]); self.mismatch=True
                elif line.startswith("E,"):
                    p=line.split(",",2)
                    if len(p)==3: self.events.append((fl(p[1]),p[2]))
        self.opmode=self.head[0][2:].split(", opened")[0] if self.head else "?"
    def col(self,name,conv=fl):
        if not self.cols or name not in self.idx: return None
        i=self.idx[name]; return [conv(r[i]) for r in self.rows]
    def has(self,name): return bool(self.cols) and name in self.idx
def wrap(d): return ((d%360.0)+540.0)%360.0-180.0
def unwrap(a):
    out=[]; off=0.0; prev=None
    for v in a:
        if prev is not None and not math.isnan(v) and not math.isnan(prev):
            d=v-prev
            if d>180: off-=360
            elif d<-180: off+=360
        if not math.isnan(v): prev=v
        out.append(v+off)
    return out
def yaw_x(q0,q):
    q0w,q0x,q0y,q0z=q0; w,x,y,z=q
    rw=q0w*w+q0x*x+q0y*y+q0z*z
    rx=q0w*x-q0x*w-q0y*z+q0z*y
    return math.degrees(2.0*math.atan2(rx,rw))
