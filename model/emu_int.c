/* Optimised C port of the published PV-STATCOM co-simulation (cosim.py + fxcore.py + sup.py + plant.c).
 * Same per-unit model, Q12.20 integer controller, supervisor and plant; OpenMP over scenarios.
 * Purpose: fair CPU baseline and reference for the FPGA emulator.  SIMULATION ONLY.
 * Build: gcc -O3 -ffp-contract=off -fopenmp -o sweep sweep.c -lm     (no -ffast-math, no -march=native: keeps FP identical) */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <omp.h>
#include "plant.c"

#define MASK24 ((1<<24)-1)
#define F 20
#define HALF 5000
typedef int64_t i64;
static i64 ROM[257]; static i64 K3, K3H;
static void init_tables(void){
    for(int i=0;i<=256;i++) ROM[i]=(i64)nearbyint(sin(M_PI/2*i/256)*65536);
    K3=(i64)nearbyint(65536/sqrt(3.0)); K3H=(i64)nearbyint(65536*sqrt(3.0)/2);
}
static inline i64 isqrt64(i64 n){ if(n<=0) return 0; i64 r=(i64)sqrt((double)n); while(r*r>n) r--; while((r+1)*(r+1)<=n) r++; return r; }
static inline i64 mq(i64 a,i64 b,int sh){ return (a*b)>>sh; }
static i64 sin_rom(i64 ph){
    i64 q=ph>>22, idx=(ph>>14)&0xFF, fr=ph&0x3FFF, a,b;
    if((q&1)==0){a=idx;b=idx+1;} else {a=256-idx;b=255-idx;}
    i64 y0=ROM[a], y1=ROM[b], y=y0+(((y1-y0)*fr)>>14);
    return q>=2?-y:y;
}
static inline void sincos_fx(i64 ph,i64*sn,i64*cs){ *sn=sin_rom(ph); *cs=sin_rom((ph+(1<<22))&MASK24); }
static void park(i64 a,i64 b,i64 sn,i64 cs,i64*d,i64*q){ i64 be=mq(a+2*b,K3,16); *d=mq(a,cs,16)+mq(be,sn,16); *q=mq(be,cs,16)-mq(a,sn,16); }

typedef struct { i64 kp,kits,wl,pkp,pkits,plo,phi,nom,adv; i64 theta,Id,Iq,Ip; int frozen; } Core;
typedef struct { i64 duty[3]; i64 id,iq,vd,vq; } CoreOut;
static void core_tick(Core*c,i64 ia,i64 ib,i64 va,i64 vb,i64 vdc,i64 idr,i64 iqr,CoreOut*o){
    i64 sn,cs; sincos_fx(c->theta,&sn,&cs);
    i64 id_,iq_,vd,vq; park(ia,ib,sn,cs,&id_,&iq_); park(va,vb,sn,cs,&vd,&vq);
    i64 mag=isqrt64(vd*vd+vq*vq), dw;
    if(c->frozen){ if(mag>c->phi) c->frozen=0; } else if(mag<c->plo) c->frozen=1;
    if(c->frozen){ c->Ip=0; dw=0; }
    else { i64 den=mag>1?mag:1; i64 qq=(((vq<0)?-vq:vq)<<F)/den; i64 vqn=vq>=0?qq:-qq;
           c->Ip+=(c->pkits*vqn)>>F; dw=((c->pkp*vqn)>>F)+c->Ip; }
    i64 vmax=(vdc*K3)>>16;
    i64 ed=idr-id_, eq=iqr-iq_, pd=(c->kp*ed)>>F, pq=(c->kp*eq)>>F, wd=(c->wl*iq_)>>F, wq=(c->wl*id_)>>F;
    i64 rd=pd+c->Id+vd-wd, rq=pq+c->Iq+vq+wq;
    i64 m2=rd*rd+rq*rq, vm2=vmax*vmax; int lim=m2>vm2;
    i64 mg=isqrt64(m2); if(mg<1) mg=1;
    i64 s=(vmax<<F)/mg, ld=(rd*s)>>F, lq=(rq*s)>>F;
    i64 vcd=lim?ld:rd, vcq=lim?lq:rq;
    i64 kid=(c->kits*ed)>>F, kiq=(c->kits*eq)>>F;
    c->Id+=kid+(vcd-rd); c->Iq+=kiq+(vcq-rq);
    i64 sn2,cs2; sincos_fx((c->theta+c->adv)&MASK24,&sn2,&cs2);
    i64 al=mq(vcd,cs2,16)-mq(vcq,sn2,16), be=mq(vcd,sn2,16)+mq(vcq,cs2,16), b2=mq(be,K3H,16);
    i64 vA=al, vB=b2-(al>>1), vC=-al-vB;
    i64 mx=vA>vB?vA:vB; if(vC>mx) mx=vC; i64 mn=vA<vB?vA:vB; if(vC<mn) mn=vC;
    i64 vz=-((mx+mn)>>1);
    i64 vdcc=vdc>(1<<(F-1))?vdc:(1<<(F-1)); i64 kinv=(((i64)1)<<(2*F))/vdcc;
    i64 vs[3]={vA,vB,vC};
    for(int k=0;k<3;k++){ i64 dq=(1<<(F-1))+(((vs[k]+vz)*kinv)>>F); i64 cnt=(dq*HALF)>>F; if(cnt<0)cnt=0; if(cnt>HALF)cnt=HALF; o->duty[k]=cnt; }
    i64 inc=c->nom+((dw*c->nom)>>F); c->theta=(c->theta+inc)&MASK24;
    o->id=id_; o->iq=iq_; o->vd=vd; o->vq=vq;
}

/* ---- supervisor ---- */
typedef struct { char alloc; double Imax,Pfloor,tau_v,tau_r,Vin,Vout,Thold,kr,db,rate,vmin_div,kc,dc_w,dc_z,H; } SupP;
typedef struct { SupP P; int mode; double t_hold_end,I_dc,id_ramp,Vf,Vr,t_det,ir_pre,Pmppt,Kdc_p,Kdc_i; } Sup;
static void allocate(char kind,double idc,double irc,double Imax,double floor_,double*oi,double*oir){
    if(kind=='a'){ double ir=fmin(irc,Imax), idl=sqrt(fmax(Imax*Imax-ir*ir,0.0)); *oi=fmin(idc,idl); *oir=ir; }
    else if(kind=='b'){ double i_d=fmin(idc,Imax), irl=sqrt(fmax(Imax*Imax-i_d*i_d,0.0)); *oi=i_d; *oir=fmin(irc,irl); }
    else if(kind=='c'){ double m=hypot(idc,irc); if(m>Imax){*oi=idc*Imax/m; *oir=irc*Imax/m;} else {*oi=idc;*oir=irc;} }
    else { double ir=fmin(irc,Imax), idl=sqrt(fmax(Imax*Imax-ir*ir,0.0)); double i_d=fmin(idc,fmax(idl,floor_));
           double irl=sqrt(fmax(Imax*Imax-i_d*i_d,0.0)); *oi=i_d; *oir=fmin(ir,irl); }
}
static void sup_step(Sup*S,double t,double dt,double vm,double w,double Ppv,double*idr_o,double*iqr_o,double*target_o){
    SupP*P=&S->P;
    S->Vf+=(1-exp(-dt/P->tau_v))*(vm-S->Vf); S->Vr+=(1-exp(-dt/P->tau_r))*(vm-S->Vr);
    double Vf=S->Vf, Vr=S->Vr;
    if(S->mode==0 && Vf<P->Vin){ S->mode=1; if(S->t_det<0) S->t_det=t; }
    else if(S->mode==1 && Vr>P->Vout){ S->mode=2; S->t_hold_end=t+P->Thold; }
    else if(S->mode==2){ if(Vr<P->Vin) S->mode=1; else if(t>=S->t_hold_end) S->mode=3; }
    else if(S->mode==3){ if(Vf<P->Vin) S->mode=1; }
    double dev=1.0-Vr, ir_dyn=dev>P->db?P->kr*(dev-P->db):0.0;
    double irc=(S->mode==1||S->mode==2)?S->ir_pre+ir_dyn:S->ir_pre; if(irc<0) irc=0;
    double e_w=w-1.0, Pc_cmd=Ppv+S->Kdc_p*e_w+S->I_dc, Vdiv=fmax(Vr,P->vmin_div), idc=fmax(Pc_cmd/Vdiv,0.0);
    if(S->mode==3){ S->id_ramp+=P->rate*dt; if(S->id_ramp>=idc) S->mode=0; else idc=fmin(idc,S->id_ramp); }
    double idr,irr;
    if(S->mode==0 && hypot(idc,irc)<=P->Imax){ idr=idc; irr=irc; } else allocate(P->alloc,idc,irc,P->Imax,P->Pfloor,&idr,&irr);
    if(S->mode!=3) S->id_ramp=idr;
    if(idr<idc) S->I_dc+=S->Kdc_i*dt*e_w+(idr*Vdiv-Pc_cmd); else S->I_dc+=S->Kdc_i*dt*e_w;
    S->I_dc=fmax(fmin(S->I_dc,3.0),-3.0);
    double iqr=-irr, target;
    if(S->mode!=0){ double id_cap, tmp;
        if(P->alloc=='c') id_cap=idr; else allocate(P->alloc,1e3,irc,P->Imax,P->Pfloor,&id_cap,&tmp);
        if(S->mode==3) id_cap=fmin(id_cap,S->id_ramp);
        target=fmax(fmin(S->Pmppt,Vr*id_cap+0.02)-P->kc*fmax(w-1.05,0.0),0.0);
    } else target=S->Pmppt;
    *idr_o=idr; *iqr_o=iqr; *target_o=target;
}

/* ---- complex helpers matching CPython's arithmetic ---- */
typedef struct { double re,im; } cx;
static cx cmul(cx a,cx b){ cx r={a.re*b.re-a.im*b.im, a.re*b.im+a.im*b.re}; return r; }
static cx cdiv(cx a,cx b){ cx r; double ab=fabs(b.re), ai=fabs(b.im);
    if(ab>=ai){ double ratio=b.im/b.re, den=b.re+b.im*ratio; r.re=(a.re+a.im*ratio)/den; r.im=(a.im-a.re*ratio)/den; }
    else { double ratio=b.re/b.im, den=b.re*ratio+b.im; r.re=(a.re*ratio+a.im)/den; r.im=(a.im*ratio-a.re)/den; }
    return r; }
static cx cadd(cx a,cx b){ cx r={a.re+b.re,a.im+b.im}; return r; }
static cx csub(cx a,cx b){ cx r={a.re-b.re,a.im-b.im}; return r; }
static cx cexpj(double x){ cx r={cos(x),sin(x)}; return r; }
static double pymod1(double x){ double m=fmod(x,1.0); if(m!=0.0 && m<0.0) m+=1.0; return m; }


/* ================= fixed-point averaged plant (Isat = 0), integer arithmetic =================
 * Replaces plant.c period() in averaged mode when env FXP=<n> (n = fraction bits of the state words, <=30).
 * Constants are Q40, grid phase is a 48-bit cycle accumulator, sin/cos from a 4096-entry Q30 table + linear interpolation,
 * sqrt is an integer square root, all shifts are floor (what a DSP/fabric implementation does).  Per-scenario constants
 * (exp terms, 1/R, 1/L, ...) are computed once on the host.  SIMULATION MODEL OF A HARDWARE DESIGN, NOT YET RTL.        */
typedef __int128 i128;
static int FPB=0, DUAL=0; static double G_ei=0,G_ev=0,G_ew=0,G_ep=0,G_evdc=0; static double G_sum_ei=0; static long G_n=0;
#define FCB 40
#define PHB 48
static i64 SINT[4097];
static void init_sint(void){ for(int i=0;i<=4096;i++) SINT[i]=(i64)nearbyint(sin(2*M_PI*i/4096.0)*1073741824.0); }
static int RND=1;
static inline i64 fmul(i64 a,i64 b,int sh){ i128 x=(i128)a*(i128)b; if(RND) x+=((i128)1<<(sh-1)); return (i64)(x>>sh); }
static inline i64 qc(double x){ return (i64)nearbyint(x*(double)((i64)1<<FCB)); }
static inline i64 qs(double x){ return (i64)nearbyint(x*(double)((i64)1<<FPB)); }
static inline double dq(i64 x){ return (double)x/(double)((i64)1<<FPB); }
static i64 sin30(uint64_t ph){ uint64_t idx=ph>>(PHB-12); i64 fr=(i64)((ph>>(PHB-12-20))&0xFFFFF); i64 s0=SINT[idx], s1=SINT[idx+1]; return s0+(((s1-s0)*fr)>>20); }
static void sincos30(uint64_t ph,i64*sn,i64*cs){ const uint64_t M=((uint64_t)1<<PHB)-1; *sn=sin30(ph&M); *cs=sin30((ph+((uint64_t)1<<(PHB-2)))&M); }
typedef struct { i64 ia,ib,w,ppv; uint64_t ph; } FxS;
typedef struct { i64 kdec,irt,cpc,cpm,e1,cH,c5000,c3,cs3,rt,rg,lg0,invlt,vdc0; uint64_t dsub,dhalf; } FxC;
static __thread FxS fxs; static __thread FxC fxc;
static void period_fx(const double*p,double*s,const double*dnow,const double*dnext,double target,const double*A,const double*ph,double*out){
    const double Ts=p[0], W0=p[1], tau=Ts/10.0;
    if(s[4]==0.0){   /* first period: initialise state and constants */
        double Rt=p[2], Lt=p[7]+p[5], T=Lt/Rt, f0=W0/(2*M_PI);
        fxs.ia=qs(s[0]); fxs.ib=qs(s[1]); fxs.w=qs(s[2]); fxs.ppv=qs(s[3]);
        double cyc=ph[0]/(2*M_PI); cyc-=floor(cyc); fxs.ph=(uint64_t)nearbyint(cyc*(double)((uint64_t)1<<PHB));
        fxc.kdec=qc(-expm1(-tau/T)); fxc.irt=qc(1.0/Rt); fxc.cpc=qc(0.5*tau/Ts);
        fxc.cpm=qc((p[9]/Ts)*(-expm1(-Ts/p[9]))); fxc.e1=qc(exp(-Ts/p[9])); fxc.cH=qc(Ts/p[8]);
        fxc.c5000=qc(1.0/HALF); fxc.c3=qc(1.0/3.0); fxc.cs3=qc(1.0/S3);
        fxc.rt=qc(Rt); fxc.rg=qc(p[4]); fxc.lg0=qc(p[5]); fxc.invlt=qc(1.0/Lt); fxc.vdc0=qc(p[10]);
        fxc.dsub=(uint64_t)nearbyint(f0*tau*(double)((uint64_t)1<<PHB)); fxc.dhalf=(uint64_t)nearbyint(0.5*f0*tau*(double)((uint64_t)1<<PHB));
    }
    const uint64_t M=((uint64_t)1<<PHB)-1;
    i64 tq=qs(target), Aq=qs(A[0]);
    i64 w=fxs.w, wmin=qs(0.05); i64 wm=w>wmin?w:wmin;
    i64 r=isqrt64(wm<<FPB);                       /* sqrt(w) in Q(FPB) */
    i64 Vdc=fmul(r,fxc.vdc0,FCB);
        i64 vl[3]; for(int k=0;k<3;k++){ i64 cnt=(i64)nearbyint(dnow[k]*HALF); vl[k]=fmul((cnt-HALF/2)*Vdc,fxc.c5000,FCB); }
    i64 m=fmul(vl[0]+vl[1]+vl[2],fxc.c3,FCB); for(int k=0;k<3;k++) vl[k]-=m;
    i64 vca=vl[0], vcb=fmul(vl[1]-vl[2],fxc.cs3,FCB);
    i64 ia=fxs.ia, ib=fxs.ib, acc=0; double imax=0.0;
    uint64_t phs=(fxs.ph+fxc.dhalf)&M;
    for(int j=0;j<10;j++){
        i64 sn,cs; sincos30(phs,&sn,&cs);
        i64 ea=fmul(Aq,cs,30), eb=fmul(Aq,sn,30);
        i64 issa=fmul(vca-ea,fxc.irt,FCB), issb=fmul(vcb-eb,fxc.irt,FCB);
        i64 a1=ia+fmul(issa-ia,fxc.kdec,FCB), b1=ib+fmul(issb-ib,fxc.kdec,FCB);
        acc+=fmul(vca,ia+a1,FPB)+fmul(vcb,ib+b1,FPB);
        double da=dq(a1), db=dq(b1); double i1=-0.5*da+0.5*S3*db, i2=-0.5*da-0.5*S3*db;
        double mm=fabs(da); if(fabs(i1)>mm)mm=fabs(i1); if(fabs(i2)>mm)mm=fabs(i2); if(mm>imax)imax=mm;
        ia=a1; ib=b1; phs=(phs+fxc.dsub)&M;
    }
    i64 Pc=fmul(acc,fxc.cpc,FCB);
    i64 ppv0=fxs.ppv;
    i64 Ppv_mean=tq+fmul(ppv0-tq,fxc.cpm,FCB);
    w+=fmul(Ppv_mean-Pc,fxc.cH,FCB); if(w<0) w=0;
    fxs.ppv=tq+fmul(ppv0-tq,fxc.e1,FCB);
    fxs.ia=ia; fxs.ib=ib; fxs.w=w; fxs.ph=(fxs.ph+10*fxc.dsub)&M;
    /* sample at the valley */
    i64 sn,cs; sincos30(fxs.ph,&sn,&cs); i64 ea=fmul(Aq,cs,30), eb=fmul(Aq,sn,30);
    i64 a1v[3],a2v[3]; for(int k=0;k<3;k++){ a1v[k]=fmul(((i64)nearbyint(dnow[k]*HALF)-HALF/2)*Vdc,fxc.c5000,FCB); a2v[k]=fmul(((i64)nearbyint(dnext[k]*HALF)-HALF/2)*Vdc,fxc.c5000,FCB); }
    i64 m1=fmul(a1v[0]+a1v[1]+a1v[2],fxc.c3,FCB), m2=fmul(a2v[0]+a2v[1]+a2v[2],fxc.c3,FCB);
    for(int k=0;k<3;k++){ a1v[k]-=m1; a2v[k]-=m2; }
    i64 vca2=(a1v[0]+a2v[0])>>1, vcb2=fmul(((a1v[1]-a1v[2])+(a2v[1]-a2v[2]))>>1,fxc.cs3,FCB);
    i64 dia=fmul(vca2-ea-fmul(ia,fxc.rt,FCB),fxc.invlt,FCB), dib=fmul(vcb2-eb-fmul(ib,fxc.rt,FCB),fxc.invlt,FCB);
    i64 va=ea+fmul(ia,fxc.rg,FCB)+fmul(dia,fxc.lg0,FCB), vb=eb+fmul(ib,fxc.rg,FCB)+fmul(dib,fxc.lg0,FCB);
    double dia_=dq(ia), dib_=dq(ib);
    out[0]=dq(Pc); out[1]=imax; out[2]=dq(va); out[3]=dq(vb);
    out[4]=dia_; out[5]=-0.5*dia_+0.5*S3*dib_; out[6]=-0.5*dia_-0.5*S3*dib_; out[7]=dq(Vdc); out[8]=dq(ea); out[9]=dq(eb); out[10]=dq(dia); out[11]=dq(dib);
    s[0]=dia_; s[1]=dib_; s[2]=dq(w); s[3]=dq(fxs.ppv); s[4]+=Ts;
}

typedef struct { double depth,dur; int scr; char alloc; double P0,ir_pre; } Case;
typedef struct { int fail,trip_i,trip_v; double maxI,maxI_ph,vdc_max,p_final,P0; } Result;
#define MAXN 200000

static void run_case(const Case*C, Result*R){
    const double Ts=100e-6, f0=60.0, xf=0.10, rf=0.005, rg_ratio=0.1, Imax=1.1, Itrip=1.3, Vdc0=2.0, H=0.015, tau_b=1e-3;
    const double alpha=2*M_PI*600, phi0=0.2, GPUq=768.0/(1<<20);
    const double W0=2*M_PI*f0, nom=f0*Ts;
    double xg=1.0/C->scr, rg=xg*rg_ratio, rt=rf+rg;
    double pp[16]={Ts,W0,rt,(xf+xg)/W0,rg,xg/W0,rf,xf/W0,H,tau_b,Vdc0,0.2e-6,1.0,0.0,0.7,0.0};
    cx i={C->P0,-C->ir_pre}, one={1.0,0.0}, zg={rg,xg}, v;
    for(int k=0;k<80;k++){ v=cadd(one,cmul(zg,i)); double av=hypot(v.re,v.im); cx S={C->P0,C->ir_pre*av}; cx q=cdiv(S,v); i.re=q.re; i.im=-q.im; }
    v=cadd(one,cmul(zg,i)); cx zf={rf,xf}; cx vc=cadd(v,cmul(zf,i));
    double delta=atan2(v.im,v.re);
    cx ed=cexpj(-delta); cx ie=cmul(i,ed); double ir_pre=-ie.im;
    double Pc0=vc.re*i.re-vc.im*(-i.im)*(-1.0); /* Re(vc*conj(i)) */
    { cx ci={i.re,-i.im}; cx m=cmul(vc,ci); Pc0=m.re; }
    double ph[3]; for(int k=0;k<3;k++) ph[k]=phi0-k*2*M_PI/3;
    cx ialb=cmul(i,cexpj(phi0));
    double s[16]={0}; double s2[16]={0}; double e_i=0,e_v=0,e_w=0,e_vdc=0,e_p=0; s[0]=ialb.re; s[1]=ialb.im; s[2]=1.0; s[3]=Pc0; s[4]=0.0; { char*pe=getenv("PERT"); if(pe) s[0]*=1.0+atof(pe); }
    for(int k=0;k<3;k++){ s[5+k]=0.0; s[8+k]=-Ts/2; }
    double kp=alpha*xf/W0, kits=alpha*rf*Ts, wl=xf, wn=2*M_PI*30, pllz=0.7;
    double pkp=2*pllz*wn/W0, pkits=wn*wn*Ts/W0;
    Core c; memset(&c,0,sizeof c); double Q=(double)(1<<F);
    c.kp=(i64)nearbyint(kp*Q); c.kits=(i64)nearbyint(kits*Q); c.wl=(i64)nearbyint(wl*Q);
    c.pkp=(i64)nearbyint(pkp*Q); c.pkits=(i64)nearbyint(pkits*Q); c.plo=(i64)nearbyint(0.15*Q); c.phi=(i64)nearbyint(0.25*Q);
    c.nom=(i64)nearbyint(nom*(double)(1<<24)); c.adv=(i64)nearbyint(1.5*nom*(double)(1<<24));
    double th0=pymod1((delta+phi0)/(2*M_PI));
    cx wlj={0.0,wl}; cx u0=csub(cmul(csub(vc,v),ed),cmul(wlj,ie));
    c.theta=((i64)nearbyint(th0*(double)(1<<24)))&MASK24; c.Id=(i64)nearbyint(u0.re*Q); c.Iq=(i64)nearbyint(u0.im*Q);
    Sup S; memset(&S,0,sizeof S);
    S.P=(SupP){C->alloc,Imax,0.2,0.5e-3,4e-3,0.9,0.92,0.02,2.0,0.1,4.0,0.3,3.0,2*M_PI*20,0.8,H};
    S.mode=0; S.id_ramp=i.re; S.t_det=-1.0; S.ir_pre=ir_pre; S.Pmppt=Pc0;
    S.Kdc_p=2*S.P.dc_z*S.P.dc_w*H; S.Kdc_i=S.P.dc_w*S.P.dc_w*H;
    double vmag0=hypot(v.re,v.im); S.Vf=S.Vr=vmag0;
    double idr=i.re, iqr=-ir_pre, target=Pc0;
    double Dnow[3],Dnext[3];
    for(int w=0;w<2;w++){ double tm=(w==0?0.5:1.5)*Ts; double vx[3],mx,mn;
        for(int k=0;k<3;k++){ cx e=cmul(vc,cexpj(W0*tm+ph[k])); vx[k]=e.re; }
        mx=fmax(fmax(vx[0],vx[1]),vx[2]); mn=fmin(fmin(vx[0],vx[1]),vx[2]); double vz=-0.5*(mx+mn);
        double*D=w==0?Dnow:Dnext; for(int k=0;k<3;k++) D[k]=fmin(fmax(0.5+(vx[k]+vz)/Vdc0,0.0),1.0); }
    double tend=0.1+C->dur+0.4; int nper=(int)nearbyint(tend/Ts);
    double ts=0.1, te=ts+C->dur;
    static __thread double Pbuf[MAXN]; static __thread double Tbuf[MAXN];
    double maxI_dq=0,maxI_ph=0,vdc_max=1.0; int trip_i=0,trip_v=0;
    double last_vm=vmag0, last_vdc=Vdc0, out[12], A[3];
    for(int p=0;p<nper;p++){
        double t=p*Ts, ta=t+0.5*Ts; double a=(ts<=ta && ta<te)?C->depth:1.0; A[0]=A[1]=A[2]=a;
        if(DUAL){ double out2[12]; if(p==0) memcpy(s2,s,sizeof s2);
            period_fx(pp,s2,Dnow,Dnext,target,A,ph,out2);
            period(pp,s,Dnow,Dnext,target,A,ph,out);
            double ei=fmax(fabs(out2[4]-out[4]),fabs(out2[5]-out[5])), ev=fmax(fabs(out2[2]-out[2]),fabs(out2[3]-out[3]));
            if(ei>e_i)e_i=ei; if(ev>e_v)e_v=ev; double ew=fabs(s2[2]-s[2]); if(ew>e_w)e_w=ew;
            double evd=fabs(out2[7]-out[7]); if(evd>e_vdc)e_vdc=evd; double ep=fabs(out2[0]-out[0]); if(ep>e_p)e_p=ep;
          } else if(FPB) period_fx(pp,s,Dnow,Dnext,target,A,ph,out); else period(pp,s,Dnow,Dnext,target,A,ph,out);
        double tn=(p+1)*Ts;
        double ia=out[4], ibp=out[5], va_=out[2], vb_=-0.5*out[2]+0.5*S3*out[3];
        double vdc_true=Vdc0*sqrt(fmax(s[2],0.0));
        double meas[4]={ia,ibp,va_,vb_}; i64 qd[4];
        for(int k=0;k<4;k++){ double x=meas[k]*(1+0.0)+0.0*GPUq+0.0*GPUq; i64 cc=(i64)nearbyint(x/GPUq)+2048; if(cc<0)cc=0; if(cc>4095)cc=4095; qd[k]=cc-2048; }
        i64 vcc=(i64)nearbyint(vdc_true/GPUq+0.0); if(vcc<0)vcc=0; if(vcc>4095)vcc=4095;
        double vdc_now=vcc*GPUq;
        sup_step(&S,tn,Ts,last_vm,(last_vdc/Vdc0)*(last_vdc/Vdc0),s[3],&idr,&iqr,&target);
        CoreOut o; core_tick(&c,qd[0]*768,qd[1]*768,qd[2]*768,qd[3]*768,vcc*768,(i64)nearbyint(idr*Q),(i64)nearbyint(iqr*Q),&o);
        double vdm=(double)o.vd/Q, vqm=(double)o.vq/Q; last_vm=hypot(vdm,vqm); last_vdc=vdc_now;
        for(int k=0;k<3;k++) Dnow[k]=Dnext[k]; for(int k=0;k<3;k++) Dnext[k]=(double)o.duty[k]/5000.0;
        double Imag=hypot((double)o.id/Q,(double)o.iq/Q);
        if(Imag>maxI_dq) maxI_dq=Imag; if(out[1]>maxI_ph) maxI_ph=out[1];
        if(Imag>Itrip) trip_i=1;
        double Vdc_pu=sqrt(fmax(s[2],0.0)); if(Vdc_pu>vdc_max) vdc_max=Vdc_pu; if(Vdc_pu>1.2) trip_v=1;
        Pbuf[p]=out[2]*out[4]+out[3]*((out[5]-out[6])/S3); Tbuf[p]=tn;
    }
    int n1=(int)nearbyint(1.0/f0/Ts), lo=n1/2, hi=n1-n1/2-1; double thr=Tbuf[nper-1]-2/f0; double acc=0; int cnt=0;
    for(int j=0;j<nper;j++){ if(Tbuf[j]>thr){ double sm=0; for(int k=j-lo;k<=j+hi;k++){ int kk=k<0?0:(k>=nper?nper-1:k); sm+=Pbuf[kk]; } acc+=sm/n1; cnt++; } }
    double p_final=acc/cnt;
    R->maxI=maxI_dq; R->maxI_ph=maxI_ph; R->vdc_max=vdc_max; R->trip_i=trip_i; R->trip_v=trip_v; R->p_final=p_final; R->P0=Pc0;
    R->fail=(trip_i||trip_v||!(p_final>=0.9*Pc0));
    if(DUAL){
        #pragma omp critical
        { if(e_i>G_ei)G_ei=e_i; if(e_v>G_ev)G_ev=e_v; if(e_w>G_ew)G_ew=e_w; if(e_vdc>G_evdc)G_evdc=e_vdc; if(e_p>G_ep)G_ep=e_p; G_sum_ei+=e_i; G_n++; }
    }
}


/* ================= ALL-INTEGER LOOP (INT=1): plant + ADC + supervisor + monitors + power metric =================
 * Everything inside the loop is integer arithmetic.  Per-scenario constants and the initial operating point are computed on the
 * host (double) once per scenario, as in run_case.  Word format of the loop quantities: Q24 (FPB = 24).  SIMULATION MODEL OF
 * A HARDWARE DESIGN, NOT RTL.  Defined deviations from the double loop: round-half-up where the double loop uses
 * ties-to-even; hold timer counted in ticks.                                                                             */
#define QF 24
#define ONE ((i64)1<<QF)
static inline i64 fm(i64 a,i64 b){ return (a*b+((i64)1<<(QF-1)))>>QF; }          /* Q24 x Q24 -> Q24, round */
static inline i64 imin(i64 a,i64 b){ return a<b?a:b; }
static inline i64 imax_(i64 a,i64 b){ return a>b?a:b; }
static inline i64 q24(double x){ return (i64)nearbyint(x*(double)ONE); }
typedef struct { i64 pc,va,vb,ia,ib,ibp,vbp,vdc_plant,w,ppv; } PerOut;               /* period outputs, Q24 */
static void init_plant_int(const double*p,const double*s,const double*ph){
    const double Ts=p[0], W0=p[1], tau=Ts/10.0;
    double Rt=p[2], Lt=p[7]+p[5], T=Lt/Rt, f0=W0/(2*M_PI);
    fxs.ia=qs(s[0]); fxs.ib=qs(s[1]); fxs.w=qs(s[2]); fxs.ppv=qs(s[3]);
    double cyc=ph[0]/(2*M_PI); cyc-=floor(cyc); fxs.ph=(uint64_t)nearbyint(cyc*(double)((uint64_t)1<<PHB));
    fxc.kdec=qc(-expm1(-tau/T)); fxc.irt=qc(1.0/Rt); fxc.cpc=qc(0.5*tau/Ts);
    fxc.cpm=qc((p[9]/Ts)*(-expm1(-Ts/p[9]))); fxc.e1=qc(exp(-Ts/p[9])); fxc.cH=qc(Ts/p[8]);
    fxc.c5000=qc(1.0/HALF); fxc.c3=qc(1.0/3.0); fxc.cs3=qc(1.0/S3);
    fxc.rt=qc(Rt); fxc.rg=qc(p[4]); fxc.lg0=qc(p[5]); fxc.invlt=qc(1.0/Lt); fxc.vdc0=qc(p[10]);
    fxc.dsub=(uint64_t)nearbyint(f0*tau*(double)((uint64_t)1<<PHB)); fxc.dhalf=(uint64_t)nearbyint(0.5*f0*tau*(double)((uint64_t)1<<PHB));
}
/* same arithmetic as period_fx, integer outputs; counts instead of duty doubles; Aq = grid amplitude (Q24) */
static void period_int(const i64*cnow,const i64*cnext,i64 tq,i64 Aq,PerOut*o){
    const uint64_t M=((uint64_t)1<<PHB)-1;
    i64 w=fxs.w, wmin=qs(0.05); i64 wm=w>wmin?w:wmin;
    i64 r=isqrt64(wm<<FPB);
    i64 Vdc=fmul(r,fxc.vdc0,FCB);
    i64 vl[3]; for(int k=0;k<3;k++) vl[k]=fmul((cnow[k]-HALF/2)*Vdc,fxc.c5000,FCB);
    i64 m=fmul(vl[0]+vl[1]+vl[2],fxc.c3,FCB); for(int k=0;k<3;k++) vl[k]-=m;
    i64 vca=vl[0], vcb=fmul(vl[1]-vl[2],fxc.cs3,FCB);
    i64 ia=fxs.ia, ib=fxs.ib, acc=0;
    uint64_t phs=(fxs.ph+fxc.dhalf)&M;
    for(int j=0;j<10;j++){
        i64 sn,cs; sincos30(phs,&sn,&cs);
        i64 ea=fmul(Aq,cs,30), eb=fmul(Aq,sn,30);
        i64 issa=fmul(vca-ea,fxc.irt,FCB), issb=fmul(vcb-eb,fxc.irt,FCB);
        i64 a1=ia+fmul(issa-ia,fxc.kdec,FCB), b1=ib+fmul(issb-ib,fxc.kdec,FCB);
        acc+=fmul(vca,ia+a1,FPB)+fmul(vcb,ib+b1,FPB);
        ia=a1; ib=b1; phs=(phs+fxc.dsub)&M;
    }
    i64 Pc=fmul(acc,fxc.cpc,FCB);
    i64 ppv0=fxs.ppv;
    i64 Ppv_mean=tq+fmul(ppv0-tq,fxc.cpm,FCB);
    w+=fmul(Ppv_mean-Pc,fxc.cH,FCB); if(w<0) w=0;
    fxs.ppv=tq+fmul(ppv0-tq,fxc.e1,FCB);
    fxs.ia=ia; fxs.ib=ib; fxs.w=w; fxs.ph=(fxs.ph+10*fxc.dsub)&M;
    i64 sn,cs; sincos30(fxs.ph,&sn,&cs); i64 ea=fmul(Aq,cs,30), eb=fmul(Aq,sn,30);
    i64 a1v[3],a2v[3]; for(int k=0;k<3;k++){ a1v[k]=fmul((cnow[k]-HALF/2)*Vdc,fxc.c5000,FCB); a2v[k]=fmul((cnext[k]-HALF/2)*Vdc,fxc.c5000,FCB); }
    i64 m1=fmul(a1v[0]+a1v[1]+a1v[2],fxc.c3,FCB), m2=fmul(a2v[0]+a2v[1]+a2v[2],fxc.c3,FCB);
    for(int k=0;k<3;k++){ a1v[k]-=m1; a2v[k]-=m2; }
    i64 vca2=(a1v[0]+a2v[0])>>1, vcb2=fmul(((a1v[1]-a1v[2])+(a2v[1]-a2v[2]))>>1,fxc.cs3,FCB);
    i64 dia=fmul(vca2-ea-fmul(ia,fxc.rt,FCB),fxc.invlt,FCB), dib=fmul(vcb2-eb-fmul(ib,fxc.rt,FCB),fxc.invlt,FCB);
    i64 va=ea+fmul(ia,fxc.rg,FCB)+fmul(dia,fxc.lg0,FCB), vb=eb+fmul(ib,fxc.rg,FCB)+fmul(dib,fxc.lg0,FCB);
    i64 k866=qc(0.5*S3);
    o->pc=Pc; o->va=va; o->vb=vb; o->ia=ia; o->ib=ib; o->w=w; o->ppv=fxs.ppv;
    o->ibp=-(ia>>1)+fmul(ib,k866,FCB); o->vbp=-(va>>1)+fmul(vb,k866,FCB); o->vdc_plant=Vdc;
}
/* ADC: round(x / (768/2^20)) with x in Q24: x/12288, round half up, via nested floors (hardware: shift, add, multiply by 21846 >> 16) */
static inline i64 floor_div3(i64 z){ if(z>=0) return (z*21846)>>16; i64 w=-z-1; return -1-((w*21846)>>16); }
static inline i64 adc_q(i64 x){ i64 z=(2*x+12288)>>13; return floor_div3(z); }       /* floor((2x+12288)/24576) */
/* supervisor */
typedef struct { i64 Imax,Pfloor,Vin,Vout,kr,db,rate_T,vmin_div,kc,Kdc_p,Kdc_iT,kvf,kvr,hold_ticks,imax2,wlim105; char alloc; } SI;
typedef struct { int mode; i64 hold_end,I_dc,id_ramp,Vf,Vr,ir_pre,Pmppt; } SS;
static void alloc_i(char kind,const SI*P,i64 idc,i64 irc,i64*oi,i64*oir){
    i64 Imax=P->Imax, I2=Imax*Imax;
    if(kind=='a'){ i64 ir=imin(irc,Imax); i64 idl=isqrt64(imax_(I2-ir*ir,0)); *oi=imin(idc,idl); *oir=ir; }
    else if(kind=='b'){ i64 id=imin(idc,Imax); i64 irl=isqrt64(imax_(I2-id*id,0)); *oi=id; *oir=imin(irc,irl); }
    else if(kind=='c'){ i64 m=isqrt64(idc*idc+irc*irc); if(m>Imax){ *oi=(idc*Imax)/m; *oir=(irc*Imax)/m; } else { *oi=idc; *oir=irc; } }
    else { i64 ir=imin(irc,Imax); i64 idl=isqrt64(imax_(I2-ir*ir,0)); i64 id=imin(idc,imax_(idl,P->Pfloor));
           i64 irl=isqrt64(imax_(I2-id*id,0)); *oi=id; *oir=imin(ir,irl); }
}
static void sup_int(const SI*P,SS*S,i64 tick,i64 vm,i64 w,i64 Ppv,i64*idr_o,i64*iqr_o,i64*target_o){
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
    if(getenv("DBGT") && tick-1==atoi(getenv("DBGT"))) fprintf(stderr,"C dbg tick %lld: mode=%d idc=%lld irc=%lld Pc_cmd=%lld Vdiv=%lld id_ramp=%lld I_dc=%lld e_w=%lld ppv=%lld\n",(long long)tick-1,S->mode,(long long)idc,(long long)irc,(long long)Pc_cmd,(long long)Vdiv,(long long)S->id_ramp,(long long)S->I_dc,(long long)e_w,(long long)Ppv);
    i64 idr,irr;
    if(S->mode==0 && idc*idc+irc*irc<=P->Imax*P->Imax){ idr=idc; irr=irc; } else alloc_i(P->alloc,P,idc,irc,&idr,&irr);
    if(S->mode!=3) S->id_ramp=idr;
    if(idr<idc) S->I_dc+=fm(P->Kdc_iT,e_w)+(fm(idr,Vdiv)-Pc_cmd); else S->I_dc+=fm(P->Kdc_iT,e_w);
    S->I_dc=imax_(imin(S->I_dc,3*ONE),-3*ONE);
    i64 target;
    if(S->mode!=0){ i64 id_cap,tmp;
        if(P->alloc=='c') id_cap=idr; else alloc_i(P->alloc,P,1000*ONE,irc,&id_cap,&tmp);
        if(S->mode==3) id_cap=imin(id_cap,S->id_ramp);
        target=imax_(imin(S->Pmppt,fm(Vr,id_cap)+q24(0.02))-fm(P->kc,imax_(w-P->wlim105,0)),0);
    } else target=S->Pmppt;
    *idr_o=idr; *iqr_o=-irr; *target_o=target;
}
static __thread int dump_flag=0; static FILE*dump_f=NULL;
static __thread i64*recp=NULL;
#define DMP(n,v) do{ if(dump_flag) fprintf(dump_f,"%s %lld\n",n,(long long)(v)); if(recp) *recp++=(i64)(v); }while(0)
static long G_diff_stream=0, G_smode=0, G_smodecases=0; static double G_sidr=0,G_siqr=0,G_stg=0;
static void run_case_int(const Case*C, Result*R){
    const double Ts=100e-6, f0=60.0, xf=0.10, rf=0.005, rg_ratio=0.1, Imax=1.1, Itrip=1.3, Vdc0=2.0, H=0.015, tau_b=1e-3;
    const double phi0=0.2, alpha=2*M_PI*600;
    const double W0=2*M_PI*f0, nom=f0*Ts;
    double xg=1.0/C->scr, rg=xg*rg_ratio, rt=rf+rg;
    double pp[16]={Ts,W0,rt,(xf+xg)/W0,rg,xg/W0,rf,xf/W0,H,tau_b,Vdc0,0.2e-6,1.0,0.0,0.7,0.0};
    cx i={C->P0,-C->ir_pre}, one={1.0,0.0}, zg={rg,xg}, v;
    for(int k=0;k<80;k++){ v=cadd(one,cmul(zg,i)); double av=hypot(v.re,v.im); cx S_={C->P0,C->ir_pre*av}; cx q=cdiv(S_,v); i.re=q.re; i.im=-q.im; }
    v=cadd(one,cmul(zg,i)); cx zf={rf,xf}; cx vc=cadd(v,cmul(zf,i));
    double delta=atan2(v.im,v.re);
    cx ed=cexpj(-delta); cx ie=cmul(i,ed); double ir_pre=-ie.im;
    cx ci={i.re,-i.im}; cx mm_=cmul(vc,ci); double Pc0=mm_.re;
    double ph[3]; for(int k=0;k<3;k++) ph[k]=phi0-k*2*M_PI/3;
    cx ialb=cmul(i,cexpj(phi0));
    double s[16]={0}; s[0]=ialb.re; s[1]=ialb.im; s[2]=1.0; s[3]=Pc0; s[4]=0.0;
    { char*pe=getenv("PERT"); if(pe) s[0]*=1.0+atof(pe); }
    init_plant_int(pp,s,ph);
    double kp=alpha*xf/W0, kits=alpha*rf*Ts, wl=xf, wn=2*M_PI*30, pllz=0.7;
    double pkp=2*pllz*wn/W0, pkits=wn*wn*Ts/W0;
    Core c; memset(&c,0,sizeof c); double Q=(double)(1<<F);
    c.kp=(i64)nearbyint(kp*Q); c.kits=(i64)nearbyint(kits*Q); c.wl=(i64)nearbyint(wl*Q);
    c.pkp=(i64)nearbyint(pkp*Q); c.pkits=(i64)nearbyint(pkits*Q); c.plo=(i64)nearbyint(0.15*Q); c.phi=(i64)nearbyint(0.25*Q);
    c.nom=(i64)nearbyint(nom*(double)(1<<24)); c.adv=(i64)nearbyint(1.5*nom*(double)(1<<24));
    double th0=pymod1((delta+phi0)/(2*M_PI));
    cx wlj={0.0,wl}; cx u0=csub(cmul(csub(vc,v),ed),cmul(wlj,ie));
    c.theta=((i64)nearbyint(th0*(double)(1<<24)))&MASK24; c.Id=(i64)nearbyint(u0.re*Q); c.Iq=(i64)nearbyint(u0.im*Q);
    SI P; memset(&P,0,sizeof P);
    P.Imax=q24(Imax); P.Pfloor=q24(0.2); P.Vin=q24(0.9); P.Vout=q24(0.92); P.kr=q24(2.0); P.db=q24(0.1); P.rate_T=q24(4.0*Ts);
    P.vmin_div=q24(0.3); P.kc=q24(3.0); P.alloc=C->alloc; P.hold_ticks=(i64)nearbyint(0.02/Ts); P.wlim105=q24(1.05);
    P.kvf=q24(-expm1(-Ts/0.5e-3)); P.kvr=q24(-expm1(-Ts/4e-3));
    double dcw=2*M_PI*20, dcz=0.8; P.Kdc_p=q24(2*dcz*dcw*H); P.Kdc_iT=q24(dcw*dcw*H*Ts);
    SS S; memset(&S,0,sizeof S); S.mode=0; S.id_ramp=q24(i.re); S.ir_pre=q24(ir_pre); S.Pmppt=q24(Pc0);
    double vmag0=hypot(v.re,v.im); S.Vf=S.Vr=q24(vmag0);
    i64 target=q24(Pc0);
    i64 cnow[3],cnext[3];
    for(int w_=0;w_<2;w_++){ double tm=(w_==0?0.5:1.5)*Ts; double vx[3],mx,mn;
        for(int k=0;k<3;k++){ cx e=cmul(vc,cexpj(W0*tm+ph[k])); vx[k]=e.re; }
        mx=fmax(fmax(vx[0],vx[1]),vx[2]); mn=fmin(fmin(vx[0],vx[1]),vx[2]); double vz=-0.5*(mx+mn);
        i64*D=w_==0?cnow:cnext; for(int k=0;k<3;k++) D[k]=(i64)nearbyint(fmin(fmax(0.5+(vx[k]+vz)/Vdc0,0.0),1.0)*HALF); }
    double tend=0.1+C->dur+0.4; int nper=(int)nearbyint(tend/Ts);
    double ts=0.1, te=ts+C->dur;
    i64 Aone=q24(1.0), Asag=q24(C->depth);
    static __thread i64 Pb[MAXN];
    i64 maxI2=0, w_max=ONE; int trip_i=0,trip_v=0;
    i64 last_vm=q24(vmag0), w_sup=ONE;
    const i64 T2=(i64)nearbyint(Itrip*Itrip*(double)((i64)1<<(2*F)));
    const i64 W144=q24(1.2*1.2);
    /* streaming power-metric accumulators (hardware form) */
    int n1=(int)nearbyint(1.0/f0/Ts), lo=n1/2, hi=n1-n1/2-1;
    int cnt_tail=0; { /* tail = ticks j with (nper-1-j)*Ts < 2/f0 */ for(int j=0;j<nper;j++) if((double)((nper-1-j))*Ts < 2/f0-1e-12) cnt_tail++; }
    int tail0=nper-cnt_tail;                                  /* first tail tick */
    i64 Spre=0, accP=0, accM=0;                                /* prefix sum S(m); sums of S(m) at the plus / minus sample times */
    if(dump_flag||recp){
        DMP("kdec",fxc.kdec);DMP("irt",fxc.irt);DMP("cpc",fxc.cpc);DMP("cpm",fxc.cpm);DMP("e1",fxc.e1);DMP("cH",fxc.cH);
        DMP("c5000",fxc.c5000);DMP("c3",fxc.c3);DMP("cs3",fxc.cs3);DMP("rt",fxc.rt);DMP("rg",fxc.rg);DMP("lg0",fxc.lg0);DMP("invlt",fxc.invlt);DMP("vdc0",fxc.vdc0);
        DMP("k866",qc(0.5*S3));DMP("dsub",fxc.dsub);DMP("dhalf",fxc.dhalf);
        DMP("ia",fxs.ia);DMP("ib",fxs.ib);DMP("w",fxs.w);DMP("ppv",fxs.ppv);DMP("ph",fxs.ph);
        DMP("kp",c.kp);DMP("kits",c.kits);DMP("wl",c.wl);DMP("pkp",c.pkp);DMP("pkits",c.pkits);DMP("plo",c.plo);DMP("phi",c.phi);DMP("nom",c.nom);DMP("adv",c.adv);
        DMP("theta",c.theta);DMP("Id",c.Id);DMP("Iq",c.Iq);
        DMP("Imax",P.Imax);DMP("Pfloor",P.Pfloor);DMP("Vin",P.Vin);DMP("Vout",P.Vout);DMP("kr",P.kr);DMP("db",P.db);DMP("rate_T",P.rate_T);DMP("vmin_div",P.vmin_div);
        DMP("kc",P.kc);DMP("Kdc_p",P.Kdc_p);DMP("Kdc_iT",P.Kdc_iT);DMP("kvf",P.kvf);DMP("kvr",P.kvr);DMP("hold_ticks",P.hold_ticks);DMP("wlim105",P.wlim105);
        DMP("alloc",C->alloc=='a'?0:C->alloc=='b'?1:C->alloc=='c'?2:3);
        DMP("id_ramp",S.id_ramp);DMP("ir_pre",S.ir_pre);DMP("Pmppt",S.Pmppt);DMP("Vf",S.Vf);DMP("Vr",S.Vr);
        DMP("target",target);DMP("last_vm",last_vm);DMP("w_sup",w_sup);
        DMP("cnow0",cnow[0]);DMP("cnow1",cnow[1]);DMP("cnow2",cnow[2]);DMP("cnext0",cnext[0]);DMP("cnext1",cnext[1]);DMP("cnext2",cnext[2]);
        DMP("Aone",Aone);DMP("Asag",Asag);
        int sag0=-1,sag1=nper; for(int p=0;p<nper;p++){ double ta=p*Ts+0.5*Ts; int on=(ts<=ta&&ta<te); if(on&&sag0<0) sag0=p; if(!on&&sag0>=0){sag1=p;break;} }
        DMP("sag0",sag0);DMP("sag1",sag1);DMP("nper",nper);DMP("tail0",tail0);DMP("lo",lo);DMP("hi",hi);DMP("T2",T2);DMP("W144",W144);DMP("n1",n1);DMP("cnt_tail",cnt_tail);
    }
    i64 idr,iqr; i64 P_last=0;
    static int SUPCHK=-1; if(SUPCHK<0){ char*e=getenv("SUPCHK"); SUPCHK=e?atoi(e):0; }
    Sup SD; double e_idr=0,e_iqr=0,e_tg=0; int mode_mis=0;
    if(SUPCHK){ memset(&SD,0,sizeof SD);
        SD.P=(SupP){C->alloc,Imax,0.2,0.5e-3,4e-3,0.9,0.92,200.0,2.0,0.1,4.0,0.3,3.0,2*M_PI*20,0.8,H};
        SD.mode=0; SD.id_ramp=i.re; SD.t_det=-1.0; SD.ir_pre=ir_pre; SD.Pmppt=Pc0;
        SD.Kdc_p=2*SD.P.dc_z*SD.P.dc_w*H; SD.Kdc_i=SD.P.dc_w*SD.P.dc_w*H; SD.Vf=SD.Vr=vmag0; }
    for(int p=0;p<nper;p++){
        double t=p*Ts, ta=t+0.5*Ts; i64 Aq=(ts<=ta && ta<te)?Asag:Aone;
        PerOut o; period_int(cnow,cnext,target,Aq,&o);
        i64 qd[4]={o.ia,o.ibp,o.va,o.vbp}; for(int k=0;k<4;k++){ i64 cc=adc_q(qd[k])+2048; if(cc<0)cc=0; if(cc>4095)cc=4095; qd[k]=cc-2048; }
        i64 vcc=adc_q(fmul(isqrt64(o.w<<FPB),fxc.vdc0,FCB)); if(vcc<0)vcc=0; if(vcc>4095)vcc=4095;
        if(SUPCHK){ double a,b,tg; double tn=(p+1)*Ts;
            sup_step(&SD,(double)(p+1),Ts,(double)last_vm/ONE,(double)w_sup/ONE,(double)o.ppv/ONE,&a,&b,&tg);
            sup_int(&P,&S,p+1,last_vm,w_sup,o.ppv,&idr,&iqr,&target);
            double ea=fabs(a-(double)idr/ONE), eb=fabs(b-(double)iqr/ONE), et=fabs(tg-(double)target/ONE);
            if(ea>e_idr)e_idr=ea; if(eb>e_iqr)e_iqr=eb; if(et>e_tg)e_tg=et; if(SD.mode!=S.mode) mode_mis++;
            { static __thread int dbg=0; if(getenv("SUPDBG") && dbg<4 && (ea>1e-3||SD.mode!=S.mode)){ dbg++; fprintf(stderr,"case dep=%.2f dur=%.2f scr=%d alloc=%c P0=%.1f irpre=%.1f tick %d: modeD=%d modeI=%d idr D=%.6f I=%.6f iqr D=%.6f I=%.6f tgt D=%.6f I=%.6f Vf D=%.6f I=%.6f Vr D=%.6f I=%.6f Idc D=%.6f I=%.6f\n",C->depth,C->dur,C->scr,C->alloc,C->P0,C->ir_pre,p,SD.mode,S.mode,a,(double)idr/ONE,b,(double)iqr/ONE,tg,(double)target/ONE,SD.Vf,(double)S.Vf/ONE,SD.Vr,(double)S.Vr/ONE,SD.I_dc,(double)S.I_dc/ONE); } }
        } else
        sup_int(&P,&S,p+1,last_vm,w_sup,o.ppv,&idr,&iqr,&target);
        if(dump_flag&&getenv("TRACE")){ static FILE*tf=NULL; if(!tf) tf=fopen(getenv("TRACE"),"w"); fprintf(tf,"%d %lld %lld %lld %d %lld %lld %lld %lld %lld %lld %lld\n",p,(long long)target,(long long)idr,(long long)iqr,S.mode,(long long)S.I_dc,(long long)o.w,(long long)o.ia,(long long)o.ib,(long long)qd[0],(long long)vcc,(long long)S.Vr); fflush(tf); }
        CoreOut co; core_tick(&c,qd[0]*768,qd[1]*768,qd[2]*768,qd[3]*768,vcc*768,(idr+8)>>4,(iqr+8)>>4,&co);
        last_vm=isqrt64(co.vd*co.vd+co.vq*co.vq)<<4; w_sup=(vcc*vcc*9+2)>>2;
        for(int k=0;k<3;k++) cnow[k]=cnext[k]; for(int k=0;k<3;k++) cnext[k]=co.duty[k];
        i64 I2=co.id*co.id+co.iq*co.iq; if(I2>maxI2) maxI2=I2; if(I2>T2) trip_i=1;
        if(o.w>w_max) w_max=o.w; if(o.w>W144) trip_v=1;
        i64 Pi=(o.va*o.ia+o.vb*o.ib+((i64)1<<(QF-1)))>>QF; Pb[p]=Pi; P_last=Pi;
        Spre+=Pi;
        if(p>=tail0+hi) accP+=Spre;
        { int m0=tail0-lo-1, m1=nper-1-lo-1; if(p>=m0 && p<=m1) accM+=Spre; }
    }
    /* hardware form of the final power: trapezoid of prefix sums */
    i64 sumS=accP+Spre*hi+P_last*(i64)hi*(hi+1)/2-accM;
    /* array form (identical to the double loop's definition) for a cross-check */
    i64 sumA=0; for(int j=tail0;j<nper;j++){ i64 sm=0; for(int k=j-lo;k<=j+hi;k++){ int kk=k<0?0:(k>=nper?nper-1:k); sm+=Pb[kk]; } sumA+=sm; }
    if(sumA!=sumS){
        #pragma omp critical
        G_diff_stream++;
    }
    DMP("r_maxI2",maxI2);DMP("r_wmax",w_max);DMP("r_trip_i",trip_i);DMP("r_trip_v",trip_v);DMP("r_accP",accP);DMP("r_accM",accM);DMP("r_Spre",Spre);DMP("r_Plast",P_last);DMP("r_sumS",sumS);
    double p_final=(double)sumA/(double)n1/(double)cnt_tail/(double)ONE;
    R->maxI=sqrt((double)maxI2)/Q; R->maxI_ph=0; R->vdc_max=sqrt((double)w_max/(double)ONE); R->trip_i=trip_i; R->trip_v=trip_v; R->p_final=p_final; R->P0=Pc0;
    R->fail=(trip_i||trip_v||!(p_final>=0.9*Pc0));
    if(SUPCHK){
        #pragma omp critical
        { if(e_idr>G_sidr)G_sidr=e_idr; if(e_iqr>G_siqr)G_siqr=e_iqr; if(e_tg>G_stg)G_stg=e_tg; G_smode+=mode_mis; if(mode_mis) G_smodecases++; }
    }
}

static uint64_t xs; static double urand(void){ xs^=xs<<13; xs^=xs>>7; xs^=xs<<17; return (xs>>11)*(1.0/9007199254740992.0); }
int main(int argc,char**argv){
    init_tables(); init_sint(); { char*e=getenv("FXP"); FPB=e?atoi(e):0; e=getenv("DUAL"); DUAL=e?atoi(e):0; e=getenv("RND"); RND=e?atoi(e):1; }
    const char*mode=argc>1?argv[1]:"matrix"; int N=0; Case*cases=NULL;
    if(!strcmp(mode,"matrix")){
        double dep[5]={0.9,0.7,0.5,0.2,0.0}, dur[2]={0.15,0.30}; int scr[4]={2,3,6,10}; char al[4]={'a','b','c','d'}; double p0[2]={0.4,0.8}, ir[2]={0.0,0.3};
        cases=malloc(640*sizeof(Case));
        for(int a=0;a<5;a++)for(int b=0;b<2;b++)for(int c=0;c<4;c++)for(int d=0;d<4;d++)for(int e=0;e<2;e++)for(int f=0;f<2;f++)
            cases[N++]=(Case){dep[a],dur[b],scr[c],al[d],p0[e],ir[f]};
    } else if(!strcmp(mode,"random")){
        N=argc>2?atoi(argv[2]):1000; xs=argc>3?strtoull(argv[3],0,10):12345; if(!xs) xs=1; cases=malloc(N*sizeof(Case));
        for(int k=0;k<N;k++){ double r1=urand(),r2=urand(),r3=urand(),r4=urand(),r5=urand(),r6=urand();
            cases[k]=(Case){0.9*r1,0.10+0.30*r2,2+(int)(r3*9),"abcd"[(int)(r4*4)],0.4+0.4*r5,0.3*r6}; }
    } else { fprintf(stderr,"usage: sweep matrix | random N seed\n"); return 1; }
    #define NREC 112
    i64*recbuf=NULL; if(getenv("INITBIN")) recbuf=calloc((size_t)N*NREC,sizeof(i64));
    Result*res=malloc(N*sizeof(Result)); double t0=omp_get_wtime();
    { char*ie=getenv("INT"); int useint=ie&&atoi(ie); if(useint&&FPB!=24){fprintf(stderr,"INT=1 needs FXP=24\n");exit(1);}
    #pragma omp parallel for schedule(dynamic,4)
    for(int k=0;k<N;k++) { if(recbuf) recp=recbuf+(size_t)k*NREC; if(getenv("ONE") && k!=atoi(getenv("ONE"))) continue; dump_flag=getenv("ONE")?1:0; if(dump_flag&&!dump_f) dump_f=fopen(getenv("DUMPF")?getenv("DUMPF"):"case.txt","w"); if(useint) run_case_int(&cases[k],&res[k]); else run_case(&cases[k],&res[k]); if(dump_flag) fflush(dump_f); } }
    if(recbuf){ FILE*fb=fopen(getenv("INITBIN"),"wb"); fwrite(recbuf,sizeof(i64),(size_t)N*NREC,fb); fclose(fb); }
    double dt=omp_get_wtime()-t0; int nf=0; for(int k=0;k<N;k++) nf+=res[k].fail;
    FILE*fo=fopen(argc>4?argv[4]:"out.csv","w"); fprintf(fo,"depth,dur,scr,alloc,P0,ir_pre,fail,maxI,maxI_ph,vdc_max,p_final,trip_i,trip_v\n");
    for(int k=0;k<N;k++) fprintf(fo,"%.17g,%.17g,%d,%c,%.17g,%.17g,%d,%.17g,%.17g,%.17g,%.17g,%d,%d\n",cases[k].depth,cases[k].dur,cases[k].scr,cases[k].alloc,cases[k].P0,cases[k].ir_pre,res[k].fail,res[k].maxI,res[k].maxI_ph,res[k].vdc_max,res[k].p_final,res[k].trip_i,res[k].trip_v);
    fclose(fo);
    fprintf(stderr,"%s: %d cases, %d fails, %.3f s on %d threads (%.4f s/case/thread)\n",mode,N,nf,dt,omp_get_max_threads(),dt*omp_get_max_threads()/N);
    if(getenv("SUPCHK")) fprintf(stderr,"SUPCHK: max|d idr|=%.3e max|d iqr|=%.3e max|d target|=%.3e mode mismatches %ld ticks in %ld cases\n",G_sidr,G_siqr,G_stg,G_smode,G_smodecases);
    if(G_diff_stream) fprintf(stderr,"WARNING streaming power metric differs from array form in %ld cases\n",G_diff_stream);
    if(DUAL) fprintf(stderr,"DUAL FXP=%d: max |di|=%.3e (mean per case %.3e)  max |dv|=%.3e  max |dw|=%.3e  max |dVdc|=%.3e  max |dPc|=%.3e\n",FPB,G_ei,G_sum_ei/G_n,G_ev,G_ew,G_evdc,G_ep);
    return 0; }
