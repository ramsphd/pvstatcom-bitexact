GPU + CPU baseline for the PV-STATCOM scenario sweep (20,000 random scenarios, seed 777, all-integer model).
Both programs read the same cases_20000.bin and compare every scenario against the stored CPU results (bit-exact).

CPU (any HACC server):
  g++ -O3 -ffp-contract=off -fopenmp -o cpu_bin cpu_bin.cpp
  ./cpu_bin cases_20000.bin fields.txt
GPU (hacc-gpu-* server):
  export PATH=/usr/local/cuda/bin:$PATH ; nvcc --version
  nvcc -O3 -arch=native -o gpu_sweep gpu_sweep.cu       # if -arch=native is refused: -arch=sm_80 (A100) or sm_86 / sm_89 / sm_90
  ./gpu_sweep cases_20000.bin fields.txt 5
  nvidia-smi --query-gpu=name,power.draw --format=csv     # run in a second terminal while gpu_sweep runs, for the energy figure

AMD GPU (ROCm/HIP; the HACC GPU servers report rocm-smi):
  rocm-smi                                   # check the GPU model first
  hipcc -O3 -o gpu_sweep gpu_sweep.cu        # same source; add --offload-arch=gfx90a (MI210) if the arch is not auto-detected
  ./gpu_sweep cases_20000.bin fields.txt 5
  rocm-smi --showpower                       # run in a second terminal while gpu_sweep runs, for the energy figure
  (a run takes seconds: loop it to hold the load for power sampling, e.g. reps = 200)
