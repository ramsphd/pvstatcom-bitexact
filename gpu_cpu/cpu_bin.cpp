// cpu_bin.cpp : same sweep as gpu_sweep.cu on the CPU (OpenMP), using the same header.  usage: cpu_bin cases.bin fields.txt
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <vector>
#include <omp.h>
#include "gpu_core.h"
#include "loader.h"
int main(int argc,char**argv){
  std::vector<std::string> names; { FILE*f=fopen(argv[2],"r"); char b[64]; while(fscanf(f,"%63s",b)==1) names.push_back(b); fclose(f); }
  FILE*fb=fopen(argv[1],"rb"); fseek(fb,0,SEEK_END); long sz=ftell(fb); fseek(fb,0,SEEK_SET);
  const int NREC=112; int N=sz/8/NREC; std::vector<i64> raw((size_t)N*NREC); if(fread(raw.data(),8,raw.size(),fb)!=raw.size()) return 1; fclose(fb);
  std::vector<Init> I(N); std::vector<Res> exp(N),out(N); double total_ticks=0;
  for(int k=0;k<N;k++){ std::map<std::string,i64> d; for(size_t j=0;j<names.size();j++) d[names[j]]=raw[(size_t)k*NREC+j];
    fill(&I[k],d); exp[k]=(Res){d["r_maxI2"],d["r_wmax"],d["r_trip_i"],d["r_trip_v"],d["r_accP"],d["r_accM"],d["r_Spre"],d["r_Plast"]}; total_ticks+=(double)I[k].nper; }
  for(int i=0;i<=256;i++) G_ROM[i]=(i64)nearbyint(sin(M_PI/2*i/256)*65536);
  for(int i=0;i<=4096;i++) G_SINT[i]=(i64)nearbyint(sin(2*M_PI*i/4096.0)*1073741824.0);
  double t0=omp_get_wtime();
  #pragma omp parallel for schedule(dynamic,8)
  for(int k=0;k<N;k++) run_ticks(&I[k],&out[k]);
  double dt=omp_get_wtime()-t0; int bad=0;
  for(int k=0;k<N;k++){ const Res&a=out[k],&b=exp[k]; if(a.maxI2!=b.maxI2||a.w_max!=b.w_max||a.trip_i!=b.trip_i||a.trip_v!=b.trip_v||a.accP!=b.accP||a.accM!=b.accM||a.Spre!=b.Spre||a.Plast!=b.Plast) bad++; }
  printf("CPU %d threads: %d cases, %d mismatching, %.3f s -> %.2f M ticks/s\n",omp_get_max_threads(),N,bad,dt,total_ticks/dt/1e6); return bad!=0;
}
