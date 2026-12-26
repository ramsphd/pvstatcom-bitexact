/* Stationary-frame (alpha-beta) three-wire plant for one PWM period, per unit.
 * Modes: avg=1 : averaged converter voltage (stationary-frame ZOH of the duties), 10 exact sub-steps
 *        avg=0 : switched legs, centre-aligned carrier, dead time, diode freewheeling by current sign.
 * Exact exponential integration of the RL branch over every segment of constant converter voltage.
 * SIMULATION ONLY. */
#include <math.h>
#include <string.h>
#define PI 3.14159265358979323846
#define S3 1.7320508075688772
/* p[]: 0 Ts, 1 w0, 2 Rt, 3 Lt0, 4 Rg, 5 Lg0, 6 Rf, 7 Lf0, 8 H, 9 tau_b, 10 Vdc0, 11 td, 12 avg,
        13 Isat (pu, onset of saturation), 14 Lmin (factor at 2*Isat... full), 15 f_dev (not used)
   s[]: 0 ia(alpha) 1 ib(beta) 2 w 3 Ppv 4 t  5.. leg state: tr[3] (time of last rise, relative to period start, <=0), tf[3]
   e[]: grid source amplitude A[3], phase phi[3] (phase at t=0), omega via p[1]*(1+fdev)  
   out[]: 0 Pc_mean 1 imax_phase (instant) 2 vpcc_alpha 3 vpcc_beta 4 ia 5 ib 6 ic 7 Vdc_used 8 Pc... */
static double Lfun(const double *p, double imag){
    double Isat=p[13], Lmin=p[14];
    if(Isat<=0.0 || imag<=Isat) return 1.0;
    double x=(imag-Isat)/Isat; if(x>1.0)x=1.0;
    return 1.0-(1.0-Lmin)*x;
}
static void grid(const double *p,const double *A,const double *ph,double t,double *ea,double *eb){
    double w=p[1];
    double x[3];
    for(int k=0;k<3;k++) x[k]=A[k]*cos(w*t+ph[k]);
    double m=(x[0]+x[1]+x[2])/3.0;      /* remove zero sequence (isolated neutral) */
    x[0]-=m;x[1]-=m;x[2]-=m;
    *ea=x[0]; *eb=(x[1]-x[2])/S3;
}
static void integ(const double *p,double *ia,double *ib,double vca,double vcb,double ea,double eb,double tau,double *Pmean,double *imax){
    double imag=sqrt((*ia)*(*ia)+(*ib)*(*ib));
    double f=Lfun(p,imag);
    double Lt=(p[7]*f+p[5])/1.0; /* Lf0 saturates, Lg does not */
    double Rt=p[2];
    double T=Lt/Rt;
    double ex=exp(-tau/T);
    double iss_a=(vca-ea)/Rt, iss_b=(vcb-eb)/Rt;
    double a1=iss_a+((*ia)-iss_a)*ex, b1=iss_b+((*ib)-iss_b)*ex;
    *Pmean+=(vca*0.5*((*ia)+a1)+vcb*0.5*((*ib)+b1))*tau;
    *ia=a1;*ib=b1;
    double i1=-0.5*a1+0.5*S3*b1, i2=-0.5*a1-0.5*S3*b1;
    double m=fabs(a1); if(fabs(i1)>m)m=fabs(i1); if(fabs(i2)>m)m=fabs(i2);
    if(m>*imax)*imax=m;
}
static void legv(const double *p,double Vdc,const double *dnext_dummy,double *vl,int up,int lo,double ix,int k){
    (void)p;(void)dnext_dummy;
    if(up) vl[k]=0.5*Vdc; else if(lo) vl[k]=-0.5*Vdc; else vl[k]=(ix>0.0)?-0.5*Vdc:0.5*Vdc;
}
/* advance one PWM period [t, t+Ts) with duties dnow[3] (0..1); return sample at valley with dnext */
void period(const double *p,double *s,const double *dnow,const double *dnext,double target,
            const double *A,const double *ph,double *out){
    double Ts=p[0], td=p[11];
    double Vdc=p[10]*sqrt(s[2]>0.05?s[2]:0.05);
    double t0=s[4];
    double ia=s[0], ib=s[1];
    double Pmean=0.0, imax=0.0;
    double Ppv0=s[3];
    double Ppv_mean = target+(Ppv0-target)*(p[9]/Ts)*(1.0-exp(-Ts/p[9]));
    if(p[12]>0.5){
        double vl[3];
        for(int k=0;k<3;k++) vl[k]=(dnow[k]-0.5)*Vdc;
        double m=(vl[0]+vl[1]+vl[2])/3.0; for(int k=0;k<3;k++) vl[k]-=m;
        double vca=vl[0], vcb=(vl[1]-vl[2])/S3;
        int n=10; double tau=Ts/n;
        for(int j=0;j<n;j++){
            double ea,eb; grid(p,A,ph,t0+(j+0.5)*tau,&ea,&eb);
            integ(p,&ia,&ib,vca,vcb,ea,eb,tau,&Pmean,&imax);
        }
    } else {
        /* breakpoints per leg */
        double bp[3*6+2]; int nb=0;
        double t1[3],t2[3]; int cmd0[3];
        for(int k=0;k<3;k++){
            t1[k]=dnow[k]*0.5*Ts; t2[k]=Ts-dnow[k]*0.5*Ts; cmd0[k]=(dnow[k]>0.0);
            bp[nb++]=t1[k]; bp[nb++]=t2[k];
            bp[nb++]=t1[k]+td; bp[nb++]=t2[k]+td;
            double tr=s[5+k]; if(tr+td>0.0&&tr+td<Ts) bp[nb++]=tr+td;
            double tf=s[8+k]; if(tf+td>0.0&&tf+td<Ts) bp[nb++]=tf+td;
        }
        bp[nb++]=0.0; bp[nb++]=Ts;
        /* sort */
        for(int a=1;a<nb;a++){double x=bp[a];int b=a-1;while(b>=0&&bp[b]>x){bp[b+1]=bp[b];b--;}bp[b+1]=x;}
        double tcur=0.0;
        for(int q=0;q<nb;q++){
            double tn=bp[q]; if(tn<=tcur+1e-15) continue; if(tn>Ts) tn=Ts;
            double tm=0.5*(tcur+tn);
            double vl[3]; double ix[3]={ia,-0.5*ia+0.5*S3*ib,-0.5*ia-0.5*S3*ib};
            for(int k=0;k<3;k++){
                int cmd; double tr,tf;
                /* cmd at tm */
                if(dnow[k]<=0.0) cmd=0;
                else if(tm<t1[k]) cmd=1; else if(tm<t2[k]) cmd=0; else cmd=1;
                /* last rise / fall times relative to period start */
                if(cmd){ if(tm>=t2[k]) tr=t2[k]; else tr=s[5+k]; tf=-1e9; }
                else   { if(tm>=t1[k]&&dnow[k]>0.0) tf=t1[k]; else tf=s[8+k]; tr=-1e9; }
                int up=cmd&&(tm-tr>=td), lo=(!cmd)&&(tm-tf>=td);
                legv(p,Vdc,0,vl,up,lo,ix[k],k);
            }
            double m=(vl[0]+vl[1]+vl[2])/3.0; for(int k=0;k<3;k++) vl[k]-=m;
            double vca=vl[0], vcb=(vl[1]-vl[2])/S3;
            double ea,eb; grid(p,A,ph,t0+tm,&ea,&eb);
            integ(p,&ia,&ib,vca,vcb,ea,eb,tn-tcur,&Pmean,&imax);
            tcur=tn;
        }
        /* carry leg edge times to next period (relative to next period start) */
        for(int k=0;k<3;k++){
            if(dnow[k]>0.0){ s[5+k]=t2[k]-Ts; s[8+k]=t1[k]-Ts; } else { s[8+k]=-Ts; s[5+k]=0.0; }
        }
    }
    /* state update */
    s[0]=ia; s[1]=ib; s[4]=t0+Ts;
    double Pc=Pmean/Ts;
    s[2]+= (Ppv_mean-Pc)*Ts/p[8];
    if(s[2]<0.0) s[2]=0.0;
    s[3]=target+(Ppv0-target)*exp(-Ts/p[9]);
    /* sample at valley t0+Ts: legs follow dnext (upper on if dnext>0) -> common-mode only, vc_alphabeta ~ 0 for d>0 */
    double ea,eb; grid(p,A,ph,s[4],&ea,&eb);
    /* PCC voltage as seen by an ideal ripple filter without delay: local average converter voltage = mean of the
       averaged voltages of the period that ends and of the period that starts at this valley */
    double vca=0.0,vcb=0.0;
    { double a1[3],a2[3];
      for(int k=0;k<3;k++){a1[k]=(dnow[k]-0.5)*Vdc;a2[k]=(dnext[k]-0.5)*Vdc;}
      double m1=(a1[0]+a1[1]+a1[2])/3.0,m2=(a2[0]+a2[1]+a2[2])/3.0;
      for(int k=0;k<3;k++){a1[k]-=m1;a2[k]-=m2;}
      vca=0.5*(a1[0]+a2[0]); vcb=0.5*((a1[1]-a1[2])+(a2[1]-a2[2]))/S3; }
    double imag=sqrt(ia*ia+ib*ib); double f=Lfun(p,imag);
    double Lt=p[7]*f+p[5];
    double dia=(vca-ea-p[2]*ia)/Lt, dib=(vcb-eb-p[2]*ib)/Lt;
    double va=ea+p[4]*ia+p[5]*dia, vb=eb+p[4]*ib+p[5]*dib;
    out[10]=dia; out[11]=dib;
    out[0]=Pc; out[1]=imax; out[2]=va; out[3]=vb;
    out[4]=ia; out[5]=-0.5*ia+0.5*S3*ib; out[6]=-0.5*ia-0.5*S3*ib; out[7]=Vdc;
    out[8]=ea; out[9]=eb;
}
