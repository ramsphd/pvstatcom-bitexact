// host_farm.cpp : run N scenarios on the farm kernel, compare all 8 result words per scenario with the C model (bit-exact), report throughput.
// build: g++ -std=c++17 -O2 host/host_farm.cpp -o host_farm -I$XILINX_XRT/include -L$XILINX_XRT/lib -lxrt_coreutil -lpthread
// run:   ./host_farm farm.xclbin data/r480_jobs.bin data/r480_exp.bin 480 [device_index]
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <fstream>
#include <vector>
#include "xrt/xrt_device.h"
#include "xrt/xrt_kernel.h"
#include "xrt/xrt_bo.h"
template<class T> static std::vector<T> readbin(const std::string& p, size_t n) {
  std::ifstream f(p, std::ios::binary); if (!f) { fprintf(stderr, "cannot open %s\n", p.c_str()); exit(2); }
  std::vector<T> v(n); f.read((char*)v.data(), n * sizeof(T)); if (!f) { fprintf(stderr, "short read %s\n", p.c_str()); exit(2); } return v;
}
int main(int argc, char** argv) {
  if (argc < 5) { fprintf(stderr, "usage: host_farm xclbin jobs.bin exp.bin N [device_index]\n"); return 2; }
  unsigned N = atoi(argv[4]); unsigned di = argc > 5 ? atoi(argv[5]) : 0;
  auto jobs = readbin<uint32_t>(argv[2], (size_t)N * 256);
  auto exp  = readbin<int64_t>(argv[3], (size_t)N * 9);
  auto dev = xrt::device(di);
  auto uuid = dev.load_xclbin(argv[1]);
  auto krn = xrt::kernel(dev, uuid, "farm_kernel");
  auto bj = xrt::bo(dev, (size_t)N * 1024, krn.group_id(0));
  auto br = xrt::bo(dev, (size_t)N * 80, krn.group_id(1));
  auto* pj = bj.map<uint32_t*>(); auto* pr = br.map<uint32_t*>();
  for (size_t i = 0; i < (size_t)N * 256; i++) pj[i] = jobs[i];
  for (size_t i = 0; i < (size_t)N * 20; i++) pr[i] = 0x7ACE7ACE;      // poison
  bj.sync(XCL_BO_SYNC_BO_TO_DEVICE); br.sync(XCL_BO_SYNC_BO_TO_DEVICE);
  auto t0 = std::chrono::steady_clock::now();
  auto run = krn(bj, br, N);
  run.wait();
  double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  br.sync(XCL_BO_SYNC_BO_FROM_DEVICE);
  unsigned bad = 0, ovf = 0; double ticks = 0, cyc = 0; unsigned first = 0; int firstf = -1;
  for (unsigned k = 0; k < N; k++) {
    const uint32_t* r = pr + (size_t)k * 20; bool b = false;
    for (int j = 0; j < 8; j++) { int64_t v = (int64_t)(((uint64_t)r[2 * j + 1] << 32) | r[2 * j]); if (v != exp[(size_t)k * 9 + j]) { if (!b && !bad) { first = k; firstf = j; } b = true; } }
    if (b || r[18]) printf("scenario %u: mismatch=%d overflow_flag=%u\n", k, (int)b, r[18]);
    bad += b; ovf += r[18] != 0; ticks += (double)exp[(size_t)k * 9 + 8]; cyc += (double)(((uint64_t)r[17] << 32) | r[16]);
  }
  printf("farm: %u scenarios, mismatching = %u, overflow flags = %u, wall %.3f s -> %.2f M ticks/s (%.1f scenarios/s), mean engine cycles/tick %.1f\n",
         N, bad, ovf, dt, ticks / dt / 1e6, N / dt, cyc / ticks);
  if (bad) printf("first mismatch: scenario %u result word %d\n", first, firstf);
  return bad ? 1 : 0;
}
