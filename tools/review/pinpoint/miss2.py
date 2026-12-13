import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from missmodel import *
from salvos2 import salvo_list
PS=[P for P in imu_logs() if not P["isauto"]]
RAW=dict(det=set(),T=5,timing="quiet",anchor="hybrid")
DES=collections.OrderedDict([
 ("raw",(RAW,False)),
 ("Q5c heading only",(dict(det={"qq"},T=5,timing="quiet2",anchor="hybrid"),False)),
 ("Q5c heading + position",(dict(det={"qq"},T=5,timing="quiet2",anchor="hybrid"),True)),
 ("Q5 (one read) heading + position",(dict(det={"qq"},T=5,timing="quiet",anchor="hybrid"),True)),
 ("GT5 gate only, heading only",(dict(det=set(),T=5,timing="quiet",anchor="fixed",gate="total",Tg=5.0),False)),
 ("GT5 gate only, heading + position",(dict(det=set(),T=5,timing="quiet",anchor="fixed",gate="total",Tg=5.0),True)),
 ("Q5c+G5+GT6 heading only",(dict(det={"qq"},T=5,timing="quiet2",anchor="hybrid",gate="both",Tg=5.0,T2=6.0),False)),
 ("Q5c+G5+GT6 heading + position",(dict(det={"qq"},T=5,timing="quiet2",anchor="hybrid",gate="both",Tg=5.0,T2=6.0),True)),
 ("Q4c+G4+GT6 heading + position",(dict(det={"qq"},T=4,timing="quiet2",anchor="hybrid",gate="both",Tg=4.0,T2=6.0),True)),
 ("T5c+GT5 heading only",(dict(det={"qq"},T=5,timing="quiet2",anchor="fixed",gate="total",Tg=5.0),False)),
 ("T5c+GT5 heading + position",(dict(det={"qq"},T=5,timing="quiet2",anchor="fixed",gate="total",Tg=5.0),True)),
])
def cellxy(P,tl):
    for te,e in P["L"].events:
        if abs(te-tl)<1e-6 and e.startswith("LAUNCH requested"):
            m=re.search(r"target \w+ \(([-\d.]+), ([-\d.]+)\)",e); return float(m.group(1)),float(m.group(2))
def main():
    store={}
    print("predicted sideways miss at the cell from the pose error (heading + the position error the heading error caused); + = left")
    for name,(kw,rep) in DES.items():
        res={"clean":[], "bad":[]}; 
        for P in PS:
            g="clean" if "clean" in session(P) else ("bad" if "BAD" in session(P) else None)
            if not g: continue
            M=model(P,kw,rep)
            for (tl,cell,dist,tsv) in salvo_list(P):
                te=tsv+0.5 if kw.get("gate") else tl
                idx=[j for j in range(len(M["t"])) if M["t"][j]<=te]
                if not idx: continue
                i=idx[-1]; c=cellxy(P,tl)
                # the design's logged pose = true + its position error; true = logged - raw error
                tx,ty=M["x"][i]-M["e0"][i][0],M["y"][i]-M["e0"][i][1]
                px,py=tx+M["e1"][i][0],ty+M["e1"][i][1]
                d,inch=miss(px,py,M["E1"][i],M["e1"][i],c[0],c[1])
                res[g].append((abs(inch),abs(d),math.hypot(*M["e1"][i])))
                store[(name,P["name"],round(tl,1))]=(d,inch,M["E1"][i],M["e1"][i])
        for g in ("clean","bad"):
            v=sorted(a for a,b,c in res[g]); pe=sorted(c for a,b,c in res[g])
            print("%-36s %s %3d salvos: miss median %.1f p90 %.1f worst %.1f in; over 2 in: %d, over 4 in: %d, over 6 in: %d | position error at the salvo median %.1f p90 %.1f worst %.1f in"%(name,g,len(v),st.median(v),v[int(.9*(len(v)-1))],v[-1],sum(1 for a in v if a>2),sum(1 for a in v if a>4),sum(1 for a in v if a>6),st.median(pe),pe[int(.9*(len(pe)-1))],pe[-1]))
    print("\n== operator sideways reports vs the model's predicted miss (raw)")
    ag=op=sm=0
    for P in PS:
        last=None
        for te,e in P["L"].events:
            if e.startswith("LAUNCH requested"): last=te
            if e.startswith("REPORT landed") and ("LEFT" in e[:22] or "RIGHT" in e[:22]) and last:
                d="RIGHT" if "RIGHT" in e[:22] else "LEFT"
                k=("raw",P["name"],round(last,1))
                if k not in store: 
                    # the launch request may not have led to a salvo entry; skip
                    continue
                dd,inch,E,err=store[k]
                pred="LEFT" if inch>0 else "RIGHT"
                tag="small predicted (<2 in)" if abs(inch)<2 else ("AGREES" if pred==d else "opposite")
                sm+=abs(inch)<2; ag+= (abs(inch)>=2 and pred==d); op+=(abs(inch)>=2 and pred!=d)
                print("  %s report t=%.1f landed %s | model: %.1f in to the %s (heading error %+.1f deg, position error %.1f in) | %s"%(P["name"],te,d,abs(inch),pred.lower(),E,math.hypot(*err),tag))
    print("predicted 2 in or more: agrees %d, opposite %d; small predicted: %d"%(ag,op,sm))

if __name__=='__main__': main()
