"""Cycle model of the engine pipeline on a real instruction trace, for design-space exploration."""
import sys
from run_case import load, Core, SINT
from prog import build
import vm
def get_trace(case, nsteps):
    d=load(case); asm=build(); core=Core(d); tr=[]
    def core_fn(R,regs):
        g=lambda n:R[regs[n]]
        id_,iq_,vd,vq,duty=core.tick(g('c_ia'),g('c_ib'),g('c_va'),g('c_vb'),g('c_vdc'),g('c_idr'),g('c_iqr'))
        for n,v in (('o_id',id_),('o_iq',iq_),('o_vd',vd),('o_vq',vq),('o_d0',duty[0]),('o_d1',duty[1]),('o_d2',duty[2])): R[regs[n]]=v
    init=dict(d); init['vm']=d['last_vm']
    try: vm.run(asm,init,SINT,core_fn,maxsteps=nsteps,ptrace=tr)
    except RuntimeError: pass
    return asm,tr
def model(asm,tr,mul_lat=5,nonblock=False,isqrt_cyc=33,udiv_cyc=65,core_cyc=245,branch_pen=2):
    ready={}      # reg -> cycle when value usable by an issuing instruction
    t=0           # next issue cycle
    last_done=0
    for pc in tr:
        op,d,a,b,imm,sh=asm.code[pc]
        srcs=[]
        if op in('MOV','ADD','SUB','ADDI','NEG','NOT','SHL','SRA','MASK','MIN','MAX','SLT','SLE','MULR','MULF','ISQRT','UDIV','ROM','AND','OR','JNZ','JZ'): srcs.append(a)
        if op in('ADD','SUB','MIN','MAX','SLT','SLE','SEL','MULR','MULF','UDIV','AND','OR'): srcs.append(b)
        if op=='SEL': srcs+=[a,b,imm]
        issue=max([t]+[ready.get(r,0) for r in srcs])
        dst=d if op not in('JMP','JNZ','JZ','CORE','COREI','HALT') else None
        if op in('MULR','MULF'):
            if nonblock:
                ready[dst]=issue+mul_lat; t=issue+1
                # WAW/WAR: later writers wait through ready[]; later readers handled above
            else: ready[dst]=issue+mul_lat; t=issue+mul_lat   # blocking: pipeline stalls until done
        elif op=='ISQRT': ready[dst]=issue+isqrt_cyc; t=issue+isqrt_cyc
        elif op=='UDIV': ready[dst]=issue+udiv_cyc; t=issue+udiv_cyc
        elif op=='ROM': ready[dst]=issue+2; t=issue+2
        elif op in('CORE','COREI'): t=issue+core_cyc
        elif op in('JMP','JNZ','JZ'):
            taken = op=='JMP' or True   # conservative: count penalty on every jump op actually taken is unknown here
            t=issue+1
        else:
            if dst is not None: ready[dst]=issue+1
            t=issue+1
    return t
if __name__=='__main__':
    asm,tr=get_trace(sys.argv[1],int(sys.argv[2]))
    # count ticks in trace = number of CORE ops
    nt=sum(1 for pc in tr if asm.code[pc][0]=='CORE')
    print('trace instr',len(tr),'ticks',nt)
    for name,kw in [('blocking mul (now)',dict(nonblock=False)),('non-blocking mul',dict(nonblock=True)),('nb mul + isqrt 17',dict(nonblock=True,isqrt_cyc=17)),('nb, mul lat 4',dict(nonblock=True,mul_lat=4,isqrt_cyc=17))]:
        c=model(asm,tr,**kw); print('%-22s %8d cycles  %.0f/tick'%(name,c,c/nt))
