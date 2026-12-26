#pragma once
#include <map>
#include <string>
#include <string.h>
static void fill(Init*I, std::map<std::string,i64>&d){
  #define G(n) d[#n]
  memset(I,0,sizeof *I);
  I->kdec=G(kdec);I->irt=G(irt);I->cpc=G(cpc);I->cpm=G(cpm);I->e1=G(e1);I->cH=G(cH);I->c5000=G(c5000);I->c3=G(c3);I->cs3=G(cs3);I->rt=G(rt);I->rg=G(rg);I->lg0=G(lg0);I->invlt=G(invlt);I->vdc0=G(vdc0);I->k866=G(k866);I->dsub=G(dsub);I->dhalf=G(dhalf);
  I->ia=G(ia);I->ib=G(ib);I->w=G(w);I->ppv=G(ppv);I->ph=G(ph);
  I->kp=G(kp);I->kits=G(kits);I->wl=G(wl);I->pkp=G(pkp);I->pkits=G(pkits);I->plo=G(plo);I->phi=G(phi);I->nom=G(nom);I->adv=G(adv);I->theta=G(theta);I->Id=G(Id);I->Iq=G(Iq);
  I->Imax=G(Imax);I->Pfloor=G(Pfloor);I->Vin=G(Vin);I->Vout=G(Vout);I->kr=G(kr);I->db=G(db);I->rate_T=G(rate_T);I->vmin_div=G(vmin_div);I->kc=G(kc);I->Kdc_p=G(Kdc_p);I->Kdc_iT=G(Kdc_iT);I->kvf=G(kvf);I->kvr=G(kvr);I->hold_ticks=G(hold_ticks);I->wlim105=G(wlim105);I->alloc=(int)G(alloc);
  I->id_ramp=G(id_ramp);I->ir_pre=G(ir_pre);I->Pmppt=G(Pmppt);I->Vf=G(Vf);I->Vr=G(Vr);I->target=G(target);I->last_vm=G(last_vm);I->w_sup=G(w_sup);
  I->cnow[0]=G(cnow0);I->cnow[1]=G(cnow1);I->cnow[2]=G(cnow2);I->cnext[0]=G(cnext0);I->cnext[1]=G(cnext1);I->cnext[2]=G(cnext2);
  I->Aone=G(Aone);I->Asag=G(Asag);I->sag0=G(sag0);I->sag1=G(sag1);I->nper=G(nper);I->tail0=G(tail0);I->lo=G(lo);I->hi=G(hi);I->T2=G(T2);I->W144=G(W144);
}
