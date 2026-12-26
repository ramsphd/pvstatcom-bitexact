/* gpu_core.h : the all-integer closed-loop scenario (plant + supervisor + controller + monitors), one scenario per call.
 * Bit-identical to emu_int.c run_case_int (INT=1, FXP=24) given the same per-scenario Init.  Builds as C++ (host) or CUDA (device). */
#pragma once
#include <stdint.h>
#include <math.h>
#if defined(__CUDA_ARCH__) || defined(__HIP_DEVICE_COMPILE__)
#define GPU_DEV 1
#endif
#if defined(__CUDACC__) || defined(__HIPCC__)
#define HD __device__ __forceinline__
#define CONSTMEM __constant__
#else
#define HD
#define CONSTMEM
#endif
typedef int64_t i64;
#ifndef GPU_DEV
typedef __int128 i128;
#endif
#define F 20
#define QF 24
#define ONE ((i64)1<<QF)
#define HALF 5000
#define FCB 40
#define PHB 48
#define FPB 24
#define MASK24 ((1<<24)-1)
#define WMIN 838861LL      /* round(0.05*2^24) */
#define Q02  335544LL      /* round(0.02*2^24) */

typedef struct {
  /* plant constants */
  i64 kdec,irt,cpc,cpm,e1,cH,c5000,c3,cs3,rt,rg,lg0,invlt,vdc0,k866; uint64_t dsub,dhalf;
  /* plant state */
  i64 ia,ib,w,ppv; uint64_t ph;
  /* controller */
  i64 kp,kits,wl,pkp,pkits,plo,phi,nom,adv,theta,Id,Iq;
  /* supervisor params / state */
  i64 Imax,Pfloor,Vin,Vout,kr,db,rate_T,vmin_div,kc,Kdc_p,Kdc_iT,kvf,kvr,hold_ticks,wlim105; int alloc;
  i64 id_ramp,ir_pre,Pmppt,Vf,Vr,target,last_vm,w_sup;
  i64 cnow[3],cnext[3];
  i64 Aone,Asag; i64 sag0,sag1,nper,tail0,lo,hi,T2,W144;
} Init;
typedef struct { i64 maxI2,w_max,trip_i,trip_v,accP,accM,Spre,Plast; } Res;

CONSTMEM static i64 G_SINT[4097];
CONSTMEM static i64 G_ROM[257];
static const i64 K3C=37837, K3HC=56756;     /* round(65536/sqrt3), round(65536*sqrt3/2) */

HD static inline i64 isqrt64(i64 n){ if(n<=0) return 0; i64 r=(i64)sqrt((double)n); while(r*r>n) r--; while((r+1)*(r+1)<=n) r++; return r; }
#if defined(GPU_DEV)
HD static inline i64 fmul(i64 a,i64 b,int sh){            /* 128-bit product from the high/low halves; sh in 24..40 */
  uint64_t lo=(uint64_t)a*(uint64_t)b; i64 hi=(i64)__mul64hi((long long)a,(long long)b);
  uint64_t rnd=(uint64_t)1<<(sh-1); lo+=rnd; if(lo<rnd) hi+=1;
  return (i64)(((uint64_t)hi<<(64-sh))|(lo>>sh));
}
#elif defined(FORCE_MANUAL128)
static inline i64 mul64hi_(i64 a,i64 b){ return (i64)(((i128)a*(i128)b)>>64); }
static inline i64 fmul(i64 a,i64 b,int sh){
  uint64_t lo=(uint64_t)a*(uint64_t)b; i64 hi=mul64hi_(a,b);
  uint64_t rnd=(uint64_t)1<<(sh-1); lo+=rnd; if(lo<rnd) hi+=1;
  return (i64)(((uint64_t)hi<<(64-sh))|(lo>>sh));
}
#else
HD static inline i64 fmul(i64 a,i64 b,int sh){ i128 x=(i128)a*(i128)b; x+=((i128)1<<(sh-1)); return (i64)(x>>sh); }
#endif
HD static inline i64 fm(i64 a,i64 b){ return (a*b+((i64)1<<(QF-1)))>>QF; }
HD static inline i64 imin(i64 a,i64 b){ return a<b?a:b; }
HD static inline i64 imax_(i64 a,i64 b){ return a>b?a:b; }
HD static inline i64 mq(i64 a,i64 b,int sh){ return (a*b)>>sh; }
HD static i64 sin_rom(i64 ph){
  i64 q=ph>>22, idx=(ph>>14)&0xFF, fr=ph&0x3FFF, a,b;
  if((q&1)==0){a=idx;b=idx+1;} else {a=256-idx;b=255-idx;}
  i64 y0=G_ROM[a], y1=G_ROM[b], y=y0+(((y1-y0)*fr)>>14);
  return q>=2?-y:y;
}
HD static inline void sincos_fx(i64 ph,i64*sn,i64*cs){ *sn=sin_rom(ph); *cs=sin_rom((ph+(1<<22))&MASK24); }
HD static void park(i64 a,i64 b,i64 sn,i64 cs,i64*d,i64*q){ i64 be=mq(a+2*b,K3C,16); *d=mq(a,cs,16)+mq(be,sn,16); *q=mq(be,cs,16)-mq(a,sn,16); }
HD static i64 sin30(uint64_t ph){ uint64_t idx=ph>>(PHB-12); i64 fr=(i64)((ph>>(PHB-12-20))&0xFFFFF); i64 s0=G_SINT[idx], s1=G_SINT[idx+1]; return s0+(((s1-s0)*fr)>>20); }
HD static void sincos30(uint64_t ph,i64*sn,i64*cs){ const uint64_t M=((uint64_t)1<<PHB)-1; *sn=sin30(ph&M); *cs=sin30((ph+((uint64_t)1<<(PHB-2)))&M); }

typedef struct { i64 kp,kits,wl,pkp,pkits,plo,phi,nom,adv; i64 theta,Id,Iq,Ip; int frozen; } Core;
typedef struct { i64 duty[3]; i64 id,iq,vd,vq; } CoreOut;
HD static void core_tick(Core*c,i64 ia,i64 ib,i64 va,i64 vb,i64 vdc,i64 idr,i64 iqr,CoreOut*o){
  i64 sn,cs; sincos_fx(c->theta,&sn,&cs);
  i64 id_,iq_,vd,vq; park(ia,ib,sn,cs,&id_,&iq_); park(va,vb,sn,cs,&vd,&vq);
  i64 mag=isqrt64(vd*vd+vq*vq), dw;
  if(c->frozen){ if(mag>c->phi) c->frozen=0; } else if(mag<c->plo) c->frozen=1;
  if(c->frozen){ c->Ip=0; dw=0; }
  else { i64 den=mag>1?mag:1; i64 qq=(((vq<0)?-vq:vq)<<F)/den; i64 vqn=vq>=0?qq:-qq;
         c->Ip+=(c->pkits*vqn)>>F; dw=((c->pkp*vqn)>>F)+c->Ip; }
  i64 vmax=(vdc*K3C)>>16;
  i64 ed=idr-id_, eq=iqr-iq_, pd=(c->kp*ed)>>F, pq=(c->kp*eq)>>F, wd=(c->wl*iq_)>>F, wq=(c->wl*id_)>>F;
  i64 rd=pd+c->Id+vd-wd, rq=pq+c->Iq+vq+wq;
  i64 m2=rd*rd+rq*rq, vm2=vmax*vmax; int lim=m2>vm2;
  i64 mg=isqrt64(m2); if(mg<1) mg=1;
  i64 s=(vmax<<F)/mg, ld=(rd*s)>>F, lq=(rq*s)>>F;
  i64 vcd=lim?ld:rd, vcq=lim?lq:rq;
  i64 kid=(c->kits*ed)>>F, kiq=(c->kits*eq)>>F;
  c->Id+=kid+(vcd-rd); c->Iq+=kiq+(vcq-rq);
  i64 sn2,cs2; sincos_fx((c->theta+c->adv)&MASK24,&sn2,&cs2);
  i64 al=mq(vcd,cs2,16)-mq(vcq,sn2,16), be=mq(vcd,sn2,16)+mq(vcq,cs2,16), b2=mq(be,K3HC,16);
  i64 vA=al, vB=b2-(al>>1), vC=-al-vB;
  i64 mx=vA>vB?vA:vB; if(vC>mx) mx=vC; i64 mn=vA<vB?vA:vB; if(vC<mn) mn=vC;
  i64 vz=-((mx+mn)>>1);
  i64 vdcc=vdc>(1<<(F-1))?vdc:(1<<(F-1)); i64 kinv=(((i64)1)<<(2*F))/vdcc;
  i64 vs[3]={vA,vB,vC};
  for(int k=0;k<3;k++){ i64 dq=(1<<(F-1))+(((vs[k]+vz)*kinv)>>F); i64 cnt=(dq*HALF)>>F; if(cnt<0)cnt=0; if(cnt>HALF)cnt=HALF; o->duty[k]=cnt; }
  i64 inc=c->nom+((dw*c->nom)>>F); c->theta=(c->theta+inc)&MASK24;
  o->id=id_; o->iq=iq_; o->vd=vd; o->vq=vq;
}
typedef struct { i64 pc,va,vb,ia,ib,ibp,vbp,vdc_plant,w,ppv; } PerOut;
typedef struct { i64 ia,ib,w,ppv; uint64_t ph; } PS;
HD static void period_int(const Init*I,PS*fxs,const i64*cnow,const i64*cnext,i64 tq,i64 Aq,PerOut*o){
  const uint64_t M=((uint64_t)1<<PHB)-1;
  i64 w=fxs->w; i64 wm=w>WMIN?w:WMIN;
  i64 r=isqrt64(wm<<FPB);
  i64 Vdc=fmul(r,I->vdc0,FCB);
  i64 vl[3]; for(int k=0;k<3;k++) vl[k]=fmul((cnow[k]-HALF/2)*Vdc,I->c5000,FCB);
  i64 m=fmul(vl[0]+vl[1]+vl[2],I->c3,FCB); for(int k=0;k<3;k++) vl[k]-=m;
  i64 vca=vl[0], vcb=fmul(vl[1]-vl[2],I->cs3,FCB);
  i64 ia=fxs->ia, ib=fxs->ib, acc=0;
  uint64_t phs=(fxs->ph+I->dhalf)&M;
  for(int j=0;j<10;j++){
    i64 sn,cs; sincos30(phs,&sn,&cs);
    i64 ea=fmul(Aq,cs,30), eb=fmul(Aq,sn,30);
    i64 issa=fmul(vca-ea,I->irt,FCB), issb=fmul(vcb-eb,I->irt,FCB);
    i64 a1=ia+fmul(issa-ia,I->kdec,FCB), b1=ib+fmul(issb-ib,I->kdec,FCB);
    acc+=fmul(vca,ia+a1,FPB)+fmul(vcb,ib+b1,FPB);
    ia=a1; ib=b1; phs=(phs+I->dsub)&M;
  }
  i64 Pc=fmul(acc,I->cpc,FCB);
  i64 ppv0=fxs->ppv;
  i64 Ppv_mean=tq+fmul(ppv0-tq,I->cpm,FCB);
  w+=fmul(Ppv_mean-Pc,I->cH,FCB); if(w<0) w=0;
  fxs->ppv=tq+fmul(ppv0-tq,I->e1,FCB);
  fxs->ia=ia; fxs->ib=ib; fxs->w=w; fxs->ph=(fxs->ph+10*I->dsub)&M;
  i64 sn,cs; sincos30(fxs->ph,&sn,&cs); i64 ea=fmul(Aq,cs,30), eb=fmul(Aq,sn,30);
  i64 a1v[3],a2v[3]; for(int k=0;k<3;k++){ a1v[k]=fmul((cnow[k]-HALF/2)*Vdc,I->c5000,FCB); a2v[k]=fmul((cnext[k]-HALF/2)*Vdc,I->c5000,FCB); }
  i64 m1=fmul(a1v[0]+a1v[1]+a1v[2],I->c3,FCB), m2=fmul(a2v[0]+a2v[1]+a2v[2],I->c3,FCB);
  for(int k=0;k<3;k++){ a1v[k]-=m1; a2v[k]-=m2; }
  i64 vca2=(a1v[0]+a2v[0])>>1, vcb2=fmul(((a1v[1]-a1v[2])+(a2v[1]-a2v[2]))>>1,I->cs3,FCB);
  i64 dia=fmul(vca2-ea-fmul(ia,I->rt,FCB),I->invlt,FCB), dib=fmul(vcb2-eb-fmul(ib,I->rt,FCB),I->invlt,FCB);
  i64 va=ea+fmul(ia,I->rg,FCB)+fmul(dia,I->lg0,FCB), vb=eb+fmul(ib,I->rg,FCB)+fmul(dib,I->lg0,FCB);
  o->pc=Pc; o->va=va; o->vb=vb; o->ia=ia; o->ib=ib; o->w=w; o->ppv=fxs->ppv;
  o->ibp=-(ia>>1)+fmul(ib,I->k866,FCB); o->vbp=-(va>>1)+fmul(vb,I->k866,FCB); o->vdc_plant=Vdc;
}
HD static inline i64 floor_div3(i64 z){ if(z>=0) return (z*21846)>>16; i64 w=-z-1; return -1-((w*21846)>>16); }
HD static inline i64 adc_q(i64 x){ i64 z=(2*x+12288)>>13; return floor_div3(z); }
typedef struct { int mode; i64 hold_end,I_dc,id_ramp,Vf,Vr,ir_pre,Pmppt; } SS;
HD static void alloc_i(int kind,const Init*P,i64 idc,i64 irc,i64*oi,i64*oir){
  i64 Imax=P->Imax, I2=Imax*Imax;
  if(kind==0){ i64 ir=imin(irc,Imax); i64 idl=isqrt64(imax_(I2-ir*ir,0)); *oi=imin(idc,idl); *oir=ir; }
  else if(kind==1){ i64 id=imin(idc,Imax); i64 irl=isqrt64(imax_(I2-id*id,0)); *oi=id; *oir=imin(irc,irl); }
  else if(kind==2){ i64 m=isqrt64(idc*idc+irc*irc); if(m>Imax){ *oi=(idc*Imax)/m; *oir=(irc*Imax)/m; } else { *oi=idc; *oir=irc; } }
  else { i64 ir=imin(irc,Imax); i64 idl=isqrt64(imax_(I2-ir*ir,0)); i64 id=imin(idc,imax_(idl,P->Pfloor));
         i64 irl=isqrt64(imax_(I2-id*id,0)); *oi=id; *oir=imin(ir,irl); }
}
HD static void sup_int(const Init*P,SS*S,i64 tick,i64 vm,i64 w,i64 Ppv,i64*idr_o,i64*iqr_o,i64*target_o){
  S->Vf+=fm(P->kvf,vm-S->Vf); S->Vr+=fm(P->kvr,vm-S->Vr);
  i64 Vf=S->Vf, Vr=S->Vr;
  if(S->mode==0 && Vf<P->Vin){ S->mode=1; }
  else if(S->mode==1 && Vr>P->Vout){ S->mode=2; S->hold_end=tick+P->hold_ticks; }
  else if(S->mode==2){ if(Vr<P->Vin) S->mode=1; else if(tick>=S->hold_end) S->mode=3; }
  else if(S->mode==3){ if(Vf<P->Vin) S->mode=1; }
  i64 dev=ONE-Vr, ir_dyn=dev>P->db?fm(P->kr,dev-P->db):0;
  i64 irc=(S->mode==1||S->mode==2)?S->ir_pre+ir_dyn:S->ir_pre; if(irc<0) irc=0;
  i64 e_w=w-ONE, Pc_cmd=Ppv+fm(P->Kdc_p,e_w)+S->I_dc, Vdiv=imax_(Vr,P->vmin_div);
  i64 idc=Pc_cmd>0?((Pc_cmd<<QF)/Vdiv):0;
  if(S->mode==3){ S->id_ramp+=P->rate_T; if(S->id_ramp>=idc) S->mode=0; else idc=imin(idc,S->id_ramp); }
  i64 idr,irr;
  if(S->mode==0 && idc*idc+irc*irc<=P->Imax*P->Imax){ idr=idc; irr=irc; } else alloc_i(P->alloc,P,idc,irc,&idr,&irr);
  if(S->mode!=3) S->id_ramp=idr;
  if(idr<idc) S->I_dc+=fm(P->Kdc_iT,e_w)+(fm(idr,Vdiv)-Pc_cmd); else S->I_dc+=fm(P->Kdc_iT,e_w);
  S->I_dc=imax_(imin(S->I_dc,3*ONE),-3*ONE);
  i64 target;
  if(S->mode!=0){ i64 id_cap,tmp;
    if(P->alloc==2) id_cap=idr; else alloc_i(P->alloc,P,1000*ONE,irc,&id_cap,&tmp);
    if(S->mode==3) id_cap=imin(id_cap,S->id_ramp);
    target=imax_(imin(S->Pmppt,fm(Vr,id_cap)+Q02)-fm(P->kc,imax_(w-P->wlim105,0)),0);
  } else target=S->Pmppt;
  *idr_o=idr; *iqr_o=-irr; *target_o=target;
}
HD static void run_ticks(const Init*I, Res*R){
  PS fxs={I->ia,I->ib,I->w,I->ppv,I->ph};
  Core c={I->kp,I->kits,I->wl,I->pkp,I->pkits,I->plo,I->phi,I->nom,I->adv,I->theta,I->Id,I->Iq,0,0};
  SS S={0,0,0,I->id_ramp,I->Vf,I->Vr,I->ir_pre,I->Pmppt};
  i64 target=I->target, cnow[3]={I->cnow[0],I->cnow[1],I->cnow[2]}, cnext[3]={I->cnext[0],I->cnext[1],I->cnext[2]};
  i64 maxI2=0, w_max=ONE, trip_i=0, trip_v=0, last_vm=I->last_vm, w_sup=I->w_sup;
  i64 Spre=0, accP=0, accM=0, P_last=0, idr,iqr;
  const i64 nper=I->nper, tail0=I->tail0, lo=I->lo, hi=I->hi;
  for(i64 p=0;p<nper;p++){
    i64 Aq=(p>=I->sag0 && p<I->sag1)?I->Asag:I->Aone;
    PerOut o; period_int(I,&fxs,cnow,cnext,target,Aq,&o);
    i64 qd[4]={o.ia,o.ibp,o.va,o.vbp}; for(int k=0;k<4;k++){ i64 cc=adc_q(qd[k])+2048; if(cc<0)cc=0; if(cc>4095)cc=4095; qd[k]=cc-2048; }
    i64 vcc=adc_q(fmul(isqrt64(o.w<<FPB),I->vdc0,FCB)); if(vcc<0)vcc=0; if(vcc>4095)vcc=4095;
    sup_int(I,&S,p+1,last_vm,w_sup,o.ppv,&idr,&iqr,&target);
    CoreOut co; core_tick(&c,qd[0]*768,qd[1]*768,qd[2]*768,qd[3]*768,vcc*768,(idr+8)>>4,(iqr+8)>>4,&co);
    last_vm=isqrt64(co.vd*co.vd+co.vq*co.vq)<<4; w_sup=(vcc*vcc*9+2)>>2;
    for(int k=0;k<3;k++) cnow[k]=cnext[k]; for(int k=0;k<3;k++) cnext[k]=co.duty[k];
    i64 I2=co.id*co.id+co.iq*co.iq; if(I2>maxI2) maxI2=I2; if(I2>I->T2) trip_i=1;
    if(o.w>w_max) w_max=o.w; if(o.w>I->W144) trip_v=1;
    i64 Pi=(o.va*o.ia+o.vb*o.ib+((i64)1<<(QF-1)))>>QF; P_last=Pi;
    Spre+=Pi;
    if(p>=tail0+hi) accP+=Spre;
    { i64 m0=tail0-lo-1, m1=nper-1-lo-1; if(p>=m0 && p<=m1) accM+=Spre; }
  }
  R->maxI2=maxI2; R->w_max=w_max; R->trip_i=trip_i; R->trip_v=trip_v; R->accP=accP; R->accM=accM; R->Spre=Spre; R->Plast=P_last;
}
