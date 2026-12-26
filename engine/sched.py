"""Basic-block list scheduler: reorders instructions inside each basic block (block boundaries and jump targets unchanged)."""
from vm import Asm
LAT={'MULR':5,'MULF':5,'ISQRT':33,'UDIV':65,'ROM':2}
def rw(c):
    op,d,a,b,imm,sh=c
    if op=='LI': return [],[d]
    if op in('MOV','ADDI','NEG','NOT','SHL','SRA','MASK','ISQRT','ROM'): return [a],[d]
    if op in('ADD','SUB','MIN','MAX','SLT','SLE','AND','OR','MULR','MULF','UDIV'): return [a,b],[d]
    if op=='SEL': return [a,b,imm],[d]
    if op in('JNZ','JZ'): return [a],[]
    if op=='CORE': return list(range(0,7)),list(range(7,14))
    if op=='COREI': return list(range(14,26)),[]
    return [],[]
def schedule(asm):
    code=asm.code; n=len(code)
    starts=set(asm.labels.values()); starts.add(0)
    for i,c in enumerate(code):
        if c[0] in('JMP','JNZ','JZ','HALT','CORE','COREI'): starts.add(i+1)   # CORE/COREI are scheduling barriers
        if c[0] in('CORE','COREI'): starts.add(i)
    starts=sorted(s for s in starts if s<n)+[n]
    out=[]
    for bi in range(len(starts)-1):
        lo,hi=starts[bi],starts[bi+1]; blk=code[lo:hi]; m=len(blk)
        term = m>0 and blk[-1][0] in('JMP','JNZ','JZ','HALT')
        body=blk[:-1] if term else blk
        k=len(body)
        preds=[[] for _ in range(k)]   # (j, kind)
        lastw={}; readers={}
        for i,c in enumerate(body):
            r,w=rw(c)
            for x in r:
                if x in lastw: preds[i].append((lastw[x],'raw'))
            for x in w:
                if x in lastw: preds[i].append((lastw[x],'waw'))
                for j in readers.get(x,[]): preds[i].append((j,'war'))
            for x in r: readers.setdefault(x,[]).append(i)
            for x in w: lastw[x]=i; readers[x]=[]
        lat=[LAT.get(c[0],1) for c in body]
        succ=[[] for _ in range(k)]
        for i in range(k):
            for j,kd in preds[i]: succ[j].append((i,kd))
        # critical-path priority
        prio=[0]*k
        for i in range(k-1,-1,-1):
            p=lat[i]
            for s,kd in succ[i]:
                p=max(p,(lat[i] if kd=='raw' else 1)+prio[s] if kd!='war' else 1+prio[s])
            prio[i]=p
        done=[False]*k; issue=[None]*k; t=0; order=[]
        remaining=k
        while remaining:
            cand=[]
            for i in range(k):
                if done[i]: continue
                ok=True; est=t
                for j,kd in preds[i]:
                    if not done[j]: ok=False; break
                    est=max(est, issue[j]+(lat[j] if kd in('raw','waw') else 0))
                if ok and est<=t: cand.append(i)
            if cand:
                i=max(cand,key=lambda x:(prio[x],-x)); done[i]=True; issue[i]=t; order.append(i); remaining-=1; t+=1
            else: t+=1
        out+= [body[i] for i in order] + ([blk[-1]] if term else [])
    new=Asm.__new__(Asm); new.code=out; new.regs=asm.regs; new.labels=asm.labels; new.fix=[]
    return new
