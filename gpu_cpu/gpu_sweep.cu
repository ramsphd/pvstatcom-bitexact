// gpu_sweep.cu : one scenario per GPU thread.  usage: gpu_sweep cases.bin fields.txt [reps]
// cases.bin comes from  INITBIN=cases.bin INT=1 FXP=24 ./emu_int random N seed out.csv   (85 int64 fields per case, stride 112)
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <vector>
#include <map>
#include <string>
#if defined(__HIPCC__)
#include <hip/hip_runtime.h>
#define cudaError_t hipError_t
#define cudaSuccess hipSuccess
#define cudaGetErrorString hipGetErrorString
#define cudaMemcpyToSymbol(s,...) hipMemcpyToSymbol(HIP_SYMBOL(s),__VA_ARGS__)
#define cudaMalloc hipMalloc
#define cudaMemcpy hipMemcpy
#define cudaMemcpyHostToDevice hipMemcpyHostToDevice
#define cudaMemcpyDeviceToHost hipMemcpyDeviceToHost
#define cudaDeviceProp hipDeviceProp_t
#define cudaGetDeviceProperties hipGetDeviceProperties
#define cudaEvent_t hipEvent_t
#define cudaEventCreate hipEventCreate
#define cudaEventRecord hipEventRecord
#define cudaEventSynchronize hipEventSynchronize
#define cudaEventElapsedTime hipEventElapsedTime
#else
#include <cuda_runtime.h>
#endif
#include "gpu_core.h"
#include "loader.h"
#define CK(x) do{ cudaError_t e=(x); if(e!=cudaSuccess){ fprintf(stderr,"CUDA error %s at %s:%d\n",cudaGetErrorString(e),__FILE__,__LINE__); exit(2);} }while(0)
__global__ void __launch_bounds__(128) sweep(const Init*in, Res*out, int n){
  int k=blockIdx.x*blockDim.x+threadIdx.x; if(k>=n) return;
  Init I=in[k]; Res R; run_ticks(&I,&R); out[k]=R;
}
int main(int argc,char**argv){
  if(argc<3){ fprintf(stderr,"usage: gpu_sweep cases.bin fields.txt [reps]\n"); return 1; }
  int reps=argc>3?atoi(argv[3]):3;
  std::vector<std::string> names; { FILE*f=fopen(argv[2],"r"); char b[64]; while(fscanf(f,"%63s",b)==1) names.push_back(b); fclose(f); }
  FILE*fb=fopen(argv[1],"rb"); fseek(fb,0,SEEK_END); long sz=ftell(fb); fseek(fb,0,SEEK_SET);
  const int NREC=112; int N=sz/8/NREC; std::vector<i64> raw((size_t)N*NREC); if(fread(raw.data(),8,raw.size(),fb)!=raw.size()){ fprintf(stderr,"short read\n"); return 1; } fclose(fb);
  std::vector<Init> I(N); std::vector<Res> exp(N); double total_ticks=0;
  for(int k=0;k<N;k++){ std::map<std::string,i64> d; for(size_t j=0;j<names.size();j++) d[names[j]]=raw[(size_t)k*NREC+j];
    fill(&I[k],d); exp[k]=(Res){d["r_maxI2"],d["r_wmax"],d["r_trip_i"],d["r_trip_v"],d["r_accP"],d["r_accM"],d["r_Spre"],d["r_Plast"]}; total_ticks+=(double)I[k].nper; }
  static i64 SINT[4097], ROM[257];
  for(int i=0;i<=256;i++) ROM[i]=(i64)nearbyint(sin(M_PI/2*i/256)*65536);
  for(int i=0;i<=4096;i++) SINT[i]=(i64)nearbyint(sin(2*M_PI*i/4096.0)*1073741824.0);
  CK(cudaMemcpyToSymbol(G_SINT,SINT,sizeof SINT)); CK(cudaMemcpyToSymbol(G_ROM,ROM,sizeof ROM));
  Init*dIn; Res*dOut; CK(cudaMalloc(&dIn,N*sizeof(Init))); CK(cudaMalloc(&dOut,N*sizeof(Res)));
  CK(cudaMemcpy(dIn,I.data(),N*sizeof(Init),cudaMemcpyHostToDevice));
  cudaDeviceProp pr; CK(cudaGetDeviceProperties(&pr,0)); fprintf(stderr,"device %s, %d SMs, %d cases, %.0f ticks\n",pr.name,pr.multiProcessorCount,N,total_ticks);
  int blk=128, grd=(N+blk-1)/blk; cudaEvent_t e0,e1; cudaEventCreate(&e0); cudaEventCreate(&e1);
  double best=1e30;
  for(int r=0;r<reps+1;r++){ cudaEventRecord(e0); sweep<<<grd,blk>>>(dIn,dOut,N); cudaEventRecord(e1); CK(cudaEventSynchronize(e1)); float ms; cudaEventElapsedTime(&ms,e0,e1); if(r>0&&ms<best) best=ms; }
  std::vector<Res> out(N); CK(cudaMemcpy(out.data(),dOut,N*sizeof(Res),cudaMemcpyDeviceToHost));
  int bad=0; for(int k=0;k<N;k++){ const Res&a=out[k],&b=exp[k];
    if(a.maxI2!=b.maxI2||a.w_max!=b.w_max||a.trip_i!=b.trip_i||a.trip_v!=b.trip_v||a.accP!=b.accP||a.accM!=b.accM||a.Spre!=b.Spre||a.Plast!=b.Plast) bad++; }
  printf("GPU %s: %d cases, %d mismatching vs CPU, best %.3f ms  ->  %.2f M ticks/s (%.0f cases/s)\n",pr.name,N,bad,best,total_ticks/(best*1e-3)/1e6,N/(best*1e-3));
  return bad!=0;
}
