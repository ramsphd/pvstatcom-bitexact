"""Build job buffers for the farm kernel and expected results from the Python engine model."""
import sys, struct
from prog import build
from run_case import load, Core, SINT
import vm
M64=(1<<64)-1
RES=['maxI2','w_max','trip_i','trip_v','accP','accM','Spre','Plast']
def entries(asm,d):
    init=dict(d); init['vm']=d['last_vm']
    return [(asm.regs[k], v & M64) for k,v in init.items() if k in asm.regs]
def job_words(asm,d):
    e=entries(asm,d); assert 1+3*len(e)<=256, len(e)
    w=[len(e)]
    for idx,v in e: w+=[idx, v&0xFFFFFFFF, v>>32]
    return w+[0]*(256-len(w))
def expected(asm,d):
    core=Core(d)
    def core_fn(R,regs):
        g=lambda n:R[regs[n]]
        id_,iq_,vd,vq,duty=core.tick(g('c_ia'),g('c_ib'),g('c_va'),g('c_vb'),g('c_vdc'),g('c_idr'),g('c_iqr'))
        for n,v in (('o_id',id_),('o_iq',iq_),('o_vd',vd),('o_vq',vq),('o_d0',duty[0]),('o_d1',duty[1]),('o_d2',duty[2])): R[regs[n]]=v
    init=dict(d); init['vm']=d['last_vm']
    R,n,_=vm.run(asm,init,SINT,core_fn)
    return [R[asm.regs[k]] & M64 for k in RES], n
def result_words(vals,cycles=0,ovf=0,nt=0):
    w=[]
    for v in vals: w+=[v&0xFFFFFFFF, v>>32]
    return w+[cycles&0xFFFFFFFF,cycles>>32,ovf,nt]
if __name__=='__main__':
    # usage: jobs.py out_prefix nper case1 [case2 ...]   -> out_prefix.words (hex, one per line), out_prefix.exp (expected result words for words 0..15 only)
    pre=sys.argv[1]; nper=int(sys.argv[2]); asm=build(); words=[]; exp=[]
    for cf in sys.argv[3:]:
        d=load(cf)
        if nper>0: d['nper']=nper
        words+=job_words(asm,d); vals,n=expected(asm,d); exp.append(vals); print(cf,'instr',n,'nper',d['nper'])
    open(pre+'.words','w').write('\n'.join('%08x'%(w&0xFFFFFFFF) for w in words)+'\n')
    open(pre+'.exp','w').write('\n'.join(' '.join(str(v) for v in e) for e in exp)+'\n')
