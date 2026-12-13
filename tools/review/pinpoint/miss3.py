import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from missmodel import *
from salvos2 import salvo_list
from miss2 import cellxy
PS=[P for P in imu_logs() if not P["isauto"] and "BAD" in session(P)]
RAW=dict(det=set(),T=5,timing="quiet",anchor="hybrid")
D=collections.OrderedDict([("raw",(RAW,False)),
 ("Q5 h",(dict(det={"qq"},T=5,timing="quiet",anchor="hybrid"),False)),
 ("Q5+G5 h",(dict(det={"qq"},T=5,timing="quiet",anchor="hybrid",gate="step",Tg=5.0),False)),
 ("W8 immediate + Q5 h",(dict(det={"qq","win"},T=5,Tw=8.0,timing="mixed",anchor="hybrid"),False)),
 ("W8 immediate + Q5 + G5 h",(dict(det={"qq","win"},T=5,Tw=8.0,timing="mixed",anchor="hybrid",gate="step",Tg=5.0),False)),
 ("Q5+G5 h+safe p",(dict(det={"qq"},T=5,timing="quiet",anchor="hybrid",gate="step",Tg=5.0),"safe")),
 ("W8 immediate + Q5 + G5 h+safe p",(dict(det={"qq","win"},T=5,Tw=8.0,timing="mixed",anchor="hybrid",gate="step",Tg=5.0),"safe"))])
print("per run: salvos | start mode | salvos with a predicted miss over 4 in:", " / ".join(D))
tot=collections.Counter(); big=collections.Counter(); allm={}
for P in PS:
    row=[]; n=0
    for name,(kw,rep) in D.items():
        M=model(P,kw,rep); c=0; n=0
        for (tl,cell,dist,tsv) in salvo_list(P):
            te=tsv+0.5 if kw.get("gate") else tl
            idx=[j for j in range(len(M["t"])) if M["t"][j]<=te]
            if not idx: continue
            i=idx[-1]; cc=cellxy(P,tl); n+=1
            tx,ty=M["x"][i]-M["e0"][i][0],M["y"][i]-M["e0"][i][1]
            d,inch=miss(tx+M["e1"][i][0],ty+M["e1"][i][1],M["E1"][i],M["e1"][i],cc[0],cc[1])
            c+=abs(inch)>4; big[name]+=abs(inch)>6; allm.setdefault(name,[]).append(abs(inch))
        row.append(c); tot[name]+=c
    print("  %s | %2d | %-8s | %s | adoptions Q5: %d"%(P["name"],n,P["start"][:8]," / ".join("%2d"%c for c in row),len(simulate(P,**D["Q5 h"][0])["adopts"])))
print("  total:"," / ".join("%d"%tot[k] for k in D))
print("  over 6 in:"," / ".join("%d"%big[k] for k in D))
for k in D:
    v=sorted(allm[k]); print("  %-34s median %.1f p90 %.1f worst %.1f in"%(k,st.median(v),v[int(.9*(len(v)-1))],v[-1]))
