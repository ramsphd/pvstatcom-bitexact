import sys, math
from vm import run
from prog import build, ONE
def load(f):
    d={}
    for l in open(f):
        k,v=l.split(); d[k]=int(v)
    return d
# ---- controller (port of emu_int.c core_tick) ----
F=20; MASK24=(1<<24)-1
ROM257=[round(math.sin(math.pi/2*i/256)*65536) for i in range(257)]
K3=round(65536/math.sqrt(3.0)); K3H=round(65536*math.sqrt(3.0)/2)
def isq(n): return 0 if n<=0 else math.isqrt(n)
def sin_rom(ph):
    q=ph>>22; idx=(ph>>14)&0xFF; fr=ph&0x3FFF
    if (q&1)==0: a,b=idx,idx+1
    else: a,b=256-idx,255-idx
    y0=ROM257[a]; y1=ROM257[b]; y=y0+(((y1-y0)*fr)>>14)
    return -y if q>=2 else y
def sincos(ph): return sin_rom(ph), sin_rom((ph+(1<<22))&MASK24)
def park(a,b,sn,cs):
    be=(( a+2*b)*K3)>>16; return ((a*cs)>>16)+((be*sn)>>16), ((be*cs)>>16)-((a*sn)>>16)
def tdiv(a,b): q=abs(a)//abs(b); return q if (a>=0)==(b>=0) else -q
class Core:
    def __init__(s,d):
        for k in 'kp kits wl pkp pkits plo phi nom adv theta Id Iq'.split(): setattr(s,k,d[k])
        s.Ip=0; s.frozen=0
    def tick(s,ia,ib,va,vb,vdc,idr,iqr):
        sn,cs=sincos(s.theta); id_,iq_=park(ia,ib,sn,cs); vd,vq=park(va,vb,sn,cs)
        mag=isq(vd*vd+vq*vq)
        if s.frozen:
            if mag>s.phi: s.frozen=0
        elif mag<s.plo: s.frozen=1
        if s.frozen: s.Ip=0; dw=0
        else:
            den=max(mag,1); qq=tdiv(abs(vq)<<F,den); vqn=qq if vq>=0 else -qq
            s.Ip+=(s.pkits*vqn)>>F; dw=((s.pkp*vqn)>>F)+s.Ip
        vmax=(vdc*K3)>>16
        ed=idr-id_; eq=iqr-iq_; pd=(s.kp*ed)>>F; pq=(s.kp*eq)>>F; wd=(s.wl*iq_)>>F; wq=(s.wl*id_)>>F
        rd=pd+s.Id+vd-wd; rq=pq+s.Iq+vq+wq
        m2=rd*rd+rq*rq; vm2=vmax*vmax; lim=m2>vm2
        mg=max(isq(m2),1); sc=tdiv(vmax<<F,mg); ld=(rd*sc)>>F; lq=(rq*sc)>>F
        vcd,vcq=(ld,lq) if lim else (rd,rq)
        kid=(s.kits*ed)>>F; kiq=(s.kits*eq)>>F
        s.Id+=kid+(vcd-rd); s.Iq+=kiq+(vcq-rq)
        sn2,cs2=sincos((s.theta+s.adv)&MASK24)
        al=((vcd*cs2)>>16)-((vcq*sn2)>>16); be=((vcd*sn2)>>16)+((vcq*cs2)>>16); b2=(be*K3H)>>16
        vA=al; vB=b2-(al>>1); vC=-al-vB
        mx=max(vA,vB,vC); mn=min(vA,vB,vC); vz=-((mx+mn)>>1)
        vdcc=max(vdc,1<<(F-1)); kinv=tdiv(1<<(2*F),vdcc)
        duty=[]
        for v in (vA,vB,vC):
            dq=(1<<(F-1))+(((v+vz)*kinv)>>F); cnt=(dq*5000)>>F; cnt=min(max(cnt,0),5000); duty.append(cnt)
        inc=s.nom+((dw*s.nom)>>F); s.theta=(s.theta+inc)&MASK24
        return id_,iq_,vd,vq,duty
SINT=[round(math.sin(2*math.pi*i/4096.0)*1073741824.0) for i in range(4097)]
def run_file(f, verbose=True, prof=None):
    d=load(f); asm=build(); core=Core(d)
    def core_fn(R,regs):
        g=lambda n:R[regs[n]]
        for n in ('c_ia','c_ib','c_va','c_vb','c_vdc','c_idr','c_iqr'):
            assert -(1<<31)<=g(n)<(1<<31), (n,g(n))
        id_,iq_,vd,vq,duty=core.tick(g('c_ia'),g('c_ib'),g('c_va'),g('c_vb'),g('c_vdc'),g('c_idr'),g('c_iqr'))
        for n,v in (('o_id',id_),('o_iq',iq_),('o_vd',vd),('o_vq',vq),('o_d0',duty[0]),('o_d1',duty[1]),('o_d2',duty[2])): R[regs[n]]=v
    init=dict(d); init['vm']=d['last_vm']; init['ppv']=d['ppv']
    init['alloc']=d['alloc']
    R,n,counts=run(asm,init,SINT,core_fn,prof=prof)
    g=lambda n:R[asm.regs[n]]
    sumS=g('accP')+g('Spre')*d['hi']+g('Plast')*d['hi']*(d['hi']+1)//2-g('accM')
    res={'r_maxI2':g('maxI2'),'r_wmax':g('w_max'),'r_trip_i':g('trip_i'),'r_trip_v':g('trip_v'),'r_accP':g('accP'),'r_accM':g('accM'),'r_Spre':g('Spre'),'r_Plast':g('Plast'),'r_sumS':sumS}
    ok=all(res[k]==d[k] for k in res)
    if verbose:
        print(f, 'instructions executed',n,'ticks',d['nper'],'instr/tick %.1f'%(n/d['nper']),'  MATCH' if ok else '  MISMATCH')
        if not ok:
            for k in res:
                if res[k]!=d[k]: print('  ',k,'engine',res[k],'C',d[k])
        print('  program length',len(asm.code),'registers',len(asm.regs))
    return ok,n,counts,asm
if __name__=='__main__':
    for f in sys.argv[1:]: run_file(f)
