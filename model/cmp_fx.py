import csv, sys
def load(f): return list(csv.DictReader(open(f)))
base=load(sys.argv[1])
for f in sys.argv[2:]:
    r=load(f); assert len(r)==len(base)
    nf=sum(int(a['fail'])!=int(b['fail']) for a,b in zip(base,r))
    dI=[abs(float(a['maxI'])-float(b['maxI'])) for a,b in zip(base,r)]
    dP=[abs(float(a['p_final'])-float(b['p_final'])) for a,b in zip(base,r)]
    dV=[abs(float(a['vdc_max'])-float(b['vdc_max'])) for a,b in zip(base,r)]
    dI.sort(); dP.sort(); dV.sort(); n=len(dI)
    bf=sum(int(a['fail']) for a in base); rf=sum(int(b['fail']) for b in r)
    print(f"{f}: cases {n}  fail flags differing {nf}  (fails {bf} -> {rf})  |dmaxI| median {dI[n//2]:.2e} p99 {dI[int(.99*n)]:.2e} max {dI[-1]:.2e}  |dp_final| max {dP[-1]:.2e}  |dvdc_max| max {dV[-1]:.2e}")
