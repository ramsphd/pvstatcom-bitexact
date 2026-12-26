"""usage: mkjobs_bin.py cases_20000.bin fields.txt regmap.txt N out_prefix  -> out_prefix_jobs.bin (N x 1024 B), out_prefix_exp.bin (N x 9 int64: 8 results, nper)"""
import sys, struct
cb,ff,rm,N,pre=sys.argv[1],sys.argv[2],sys.argv[3],int(sys.argv[4]),sys.argv[5]
names=open(ff).read().split(); regs={l.split()[0]:int(l.split()[1]) for l in open(rm)}
M64=(1<<64)-1; NREC=112
raw=struct.unpack('<%dq'%(N*NREC),open(cb,'rb').read()[:N*NREC*8])
RES=['r_maxI2','r_wmax','r_trip_i','r_trip_v','r_accP','r_accM','r_Spre','r_Plast']
jobs=bytearray(); exp=bytearray()
for k in range(N):
    d={names[j]:raw[k*NREC+j] for j in range(len(names))}
    d['vm']=d['last_vm']
    e=[(regs[n],v&M64) for n,v in d.items() if n in regs]
    w=[len(e)]
    for idx,v in e: w+=[idx,v&0xFFFFFFFF,v>>32]
    assert len(w)<=256
    w+=[0]*(256-len(w)); jobs+=struct.pack('<256I',*w)
    exp+=struct.pack('<9q',*[d[r] for r in RES],d['nper'])
open(pre+'_jobs.bin','wb').write(jobs); open(pre+'_exp.bin','wb').write(exp)
print(N,'jobs;',len(e),'entries in the last one')
