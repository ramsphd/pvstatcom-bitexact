"""Microcoded scenario engine: assembler + bit-exact interpreter.  64-bit signed registers, 128-bit intermediate in MULR/MULF.
Every op has exactly the semantics the VHDL engine implements.  An op whose exact result does not fit in int64 raises (no silent wrap)."""
import math
M64 = 1 << 64
def s64(x):
    if not (-(1 << 63) <= x < (1 << 63)): raise OverflowError(x)
    return x
OPS = ['LI','MOV','ADD','SUB','ADDI','NEG','NOT','SHL','SRA','MASK','MIN','MAX','SLT','SLE','SEL','MULR','MULF','ISQRT','UDIV','ROM','AND','OR','JMP','JNZ','JZ','CORE','HALT','COREI']
class Asm:
    PINNED=['c_ia','c_ib','c_va','c_vb','c_vdc','c_idr','c_iqr','o_id','o_iq','o_vd','o_vq','o_d0','o_d1','o_d2',
            'kp','kits','wl','pkp','pkits','plo','phi','nom','adv','theta','Id','Iq']
    def __init__(s):
        s.code=[]; s.regs={}; s.labels={}; s.fix=[]
        for n in s.PINNED: s.regs[n]=len(s.regs)
    def r(s,n):
        if isinstance(n,int): raise ValueError('register name expected, got int %r'%n)
        if n not in s.regs: s.regs[n]=len(s.regs)
        return s.regs[n]
    def e(s,op,d=0,a=0,b=0,imm=0,sh=0): s.code.append((op,d,a,b,imm,sh))
    # helpers: take register names
    def li(s,d,v): s.e('LI',s.r(d),imm=v)
    def mov(s,d,a): s.e('MOV',s.r(d),s.r(a))
    def add(s,d,a,b): s.e('ADD',s.r(d),s.r(a),s.r(b))
    def sub(s,d,a,b): s.e('SUB',s.r(d),s.r(a),s.r(b))
    def addi(s,d,a,i): s.e('ADDI',s.r(d),s.r(a),imm=i)
    def neg(s,d,a): s.e('NEG',s.r(d),s.r(a))
    def not_(s,d,a): s.e('NOT',s.r(d),s.r(a))
    def shl(s,d,a,k): s.e('SHL',s.r(d),s.r(a),sh=k)
    def sra(s,d,a,k): s.e('SRA',s.r(d),s.r(a),sh=k)
    def mask(s,d,a,k): s.e('MASK',s.r(d),s.r(a),sh=k)
    def min(s,d,a,b): s.e('MIN',s.r(d),s.r(a),s.r(b))
    def max(s,d,a,b): s.e('MAX',s.r(d),s.r(a),s.r(b))
    def slt(s,d,a,b): s.e('SLT',s.r(d),s.r(a),s.r(b))
    def sle(s,d,a,b): s.e('SLE',s.r(d),s.r(a),s.r(b))
    def sel(s,d,c,a,b): s.e('SEL',s.r(d),s.r(a),s.r(b),imm=s.r(c))      # c in imm field
    def mulr(s,d,a,b,sh): s.e('MULR',s.r(d),s.r(a),s.r(b),sh=sh)
    def mulf(s,d,a,b,sh): s.e('MULF',s.r(d),s.r(a),s.r(b),sh=sh)
    def isqrt(s,d,a): s.e('ISQRT',s.r(d),s.r(a))
    def udiv(s,d,a,b): s.e('UDIV',s.r(d),s.r(a),s.r(b))
    def rom(s,d,a): s.e('ROM',s.r(d),s.r(a))
    def and_(s,d,a,b): s.e('AND',s.r(d),s.r(a),s.r(b))
    def or_(s,d,a,b): s.e('OR',s.r(d),s.r(a),s.r(b))
    def label(s,n): s.labels[n]=len(s.code)
    def jmp(s,n): s.fix.append((len(s.code),n)); s.e('JMP')
    def jnz(s,c,n): s.fix.append((len(s.code),n)); s.e('JNZ',a=s.r(c))
    def jz(s,c,n): s.fix.append((len(s.code),n)); s.e('JZ',a=s.r(c))
    def core(s): s.e('CORE')
    def corei(s): s.e('COREI')
    def halt(s): s.e('HALT')
    def link(s):
        for pc,n in s.fix:
            op,d,a,b,imm,sh=s.code[pc]; s.code[pc]=(op,d,a,b,s.labels[n],sh)
        return s
def run(asm, init, rom, core_fn, maxsteps=10**9, trace=None, prof=None, ptrace=None):
    R=[0]*len(asm.regs); names={v:k for k,v in asm.regs.items()}
    for k,v in init.items():
        if k in asm.regs: R[asm.regs[k]]=v
    pc=0; n=0; counts={}
    code=asm.code
    while True:
        if ptrace is not None: ptrace.append(pc)
        op,d,a,b,imm,sh=code[pc]; pc+=1; n+=1; counts[op]=counts.get(op,0)+1
        if op=='LI': R[d]=s64(imm)
        elif op=='MOV': R[d]=R[a]
        elif op=='ADD': R[d]=s64(R[a]+R[b])
        elif op=='SUB': R[d]=s64(R[a]-R[b])
        elif op=='ADDI': R[d]=s64(R[a]+imm)
        elif op=='NEG': R[d]=s64(-R[a])
        elif op=='NOT': R[d]=~R[a]
        elif op=='SHL': R[d]=s64(R[a]<<sh)
        elif op=='SRA': R[d]=R[a]>>sh
        elif op=='MASK': R[d]=R[a]&((1<<sh)-1)
        elif op=='MIN': R[d]=min(R[a],R[b])
        elif op=='MAX': R[d]=max(R[a],R[b])
        elif op=='SLT': R[d]=1 if R[a]<R[b] else 0
        elif op=='SLE': R[d]=1 if R[a]<=R[b] else 0
        elif op=='SEL': R[d]=R[a] if R[imm]!=0 else R[b]
        elif op=='AND': R[d]=R[a]&R[b]
        elif op=='OR': R[d]=R[a]|R[b]
        elif op=='MULR' or op=='MULF':
            if prof is not None:
                k=pc-1; w=(R[a].bit_length()+1,R[b].bit_length()+1,(R[a]*R[b]).bit_length()+1); o=prof.get(k,(0,0,0)); prof[k]=tuple(max(x,y) for x,y in zip(o,w))
            if op=='MULR': R[d]=s64((R[a]*R[b]+((1<<(sh-1)) if sh>0 else 0))>>sh)
            else: R[d]=s64((R[a]*R[b])>>sh)
        elif op=='MULR_': R[d]=s64((R[a]*R[b]+((1<<(sh-1)) if sh>0 else 0))>>sh)
        elif op=='MULF': R[d]=s64((R[a]*R[b])>>sh)
        elif op=='ISQRT': x=R[a]; R[d]=0 if x<=0 else math.isqrt(x)
        elif op=='UDIV':
            if R[a]<0 or R[b]<=0: raise ValueError('UDIV domain %d %d at pc %d'%(R[a],R[b],pc-1))
            R[d]=R[a]//R[b]
        elif op=='ROM': R[d]=rom[R[a]]
        elif op=='JMP': pc=imm
        elif op=='JNZ':
            if R[a]!=0: pc=imm
        elif op=='JZ':
            if R[a]==0: pc=imm
        elif op=='CORE': core_fn(R,asm.regs)
        elif op=='COREI': pass
        elif op=='HALT': break
        if n>maxsteps: raise RuntimeError('step limit')
    return R,n,counts
