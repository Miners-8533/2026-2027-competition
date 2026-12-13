import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from launches import DES, at
from sim import *
PS=[P for P in imu_logs() if not P["isauto"]]
print("operator reports of a sideways miss, against the Pinpoint heading error at that launch (hub as truth; + error = robot really points right of where it thinks)")
agree=dis=small=0
for P in PS:
    R=simulate(P,**DES["A"]); last=None; rem={}
    for te,e in P["L"].events:
        if e.startswith("LAUNCH requested"):
            m=re.search(r"target (\w+) \([-\d., ]+\) ([\d.]+) in",e); n=re.search(r"remembered nudge ([-+\d.]+) deg",e)
            last=(te,m.group(1),float(m.group(2)),float(n.group(1)) if n else 0.0)
        if e.startswith("REPORT landed") and ("LEFT" in e[:22] or "RIGHT" in e[:22]) and last:
            d="RIGHT" if "RIGHT" in e[:22] else "LEFT"
            m=re.search(r"remembered aim for (\w+) ([-+\d.]+) -> ([-+\d.]+) deg",e)
            e0=at(R["Eraw"],P,last[0])
            if e0 is None: continue
            # the remembered aim in use at that launch turns the robot: + = counter-clockwise (left)
            net=e0+last[3]   # pointing error to the right = heading error + ... (remembered aim sign: landed LEFT -> aim right = negative)
            pred="RIGHT" if e0>0 else "LEFT"
            tag="small error" if abs(e0)<2 else ("AGREES" if pred==d else "opposite")
            if abs(e0)<2: small+=1
            elif pred==d: agree+=1
            else: dis+=1
            print("  %s report t=%.1f landed %s at %s (launch t=%.1f, %.0f in, remembered aim then %+.1f) | heading error %+.1f deg = %.1f in to the %s | %s"%(P["name"],te,d,last[1],last[0],last[2],last[3],e0,abs(last[2]*math.sin(math.radians(e0))),pred.lower(),tag))
print("reports with |heading error| >= 2 deg: direction agrees %d, opposite %d; reports with a small heading error (<2 deg): %d"%(agree,dis,small))
