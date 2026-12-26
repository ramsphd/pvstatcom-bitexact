# Bit-exact PV-STATCOM ride-through sweeps on CPU, GPU and an HBM FPGA

Code and data for a study that runs the same all-integer closed-loop model (plant, supervisor,
controller, monitors) on a CPU, a GPU and an Alveo U55C FPGA, and compares speed, energy and exactness.
It builds on: Electronics 2026, 15, 5193, doi:10.3390/electronics15215193.

The FPGA is a fast digital emulator of the deployed controller RTL. It is not hardware-in-the-loop.

## Layout
| Folder | Contents |
|---|---|
| `model/` | `emu_int.c`: the all-integer C reference model (`FXP=24 INT=1`); `plant.c`, `cmp_fx.py` |
| `engine/` | Python model of the microcoded engine and its program (`prog.py`, `vm.py`), RTL generator, profiler |
| `rtl/` | VHDL: engine (`eng_vm.vhd`), controller core, lane, 32-lane farm kernel, generated `prog_pkg.vhd` |
| `tb/`, `sim/` | GHDL testbench and run script for the farm kernel |
| `scripts/` | Vitis build (`build_farm.sh`, `gen_xo.tcl`, `kernel.xml`), job-file generator |
| `host/` | `host_farm.cpp` (XRT host; prints every mismatching or flagged scenario) |
| `gpu_cpu/` | CPU (OpenMP) and GPU (CUDA/HIP) sweeps |
| `data/` | field list, register map, 480-scenario test set |
| `results/` | measured results and checks |

## Results
See `results/measured.md`. In short: CPU and GPU are bit-exact on 20,000 scenarios. The GPU is
12.6x faster than the CPU and needs about 11x less energy per tick. The 32-lane FPGA farm matches
19,997 of 20,000 scenarios; the other 3 are flagged by the multiplier range check (41-bit operand vs
40-bit limit). It is slower and uses more energy per tick than both.

## Reproduce
Large files are not in the repository (attach them to a release): `cases_20000.bin`,
`r20000_jobs.bin`, `r20000_exp.bin`, and the FPGA binary `farm_L32_200.xclbin`.

1. Reference model: `gcc -O3 -ffp-contract=off -fopenmp -o emu_int model/emu_int.c -lm`, then
   `FXP=24 INT=1 ./emu_int random 20000 777 out.csv` (see `model/README.md`).
2. CPU/GPU: see `gpu_cpu/README.md`.
3. FPGA build on a HACC U55C server (Vivado and Vitis 2024.2):
   `LANES=32 FREQ=200 bash scripts/build_farm.sh` (about 3 h).
4. Jobs: `python3 scripts/mkjobs_bin.py data/cases_20000.bin data/fields.txt data/regmap.txt 20000 data/r20000`
5. Run on the card:
   `g++ -std=c++17 -O2 host/host_farm.cpp -o host_farm -I$XILINX_XRT/include -L$XILINX_XRT/lib -lxrt_coreutil -lpthread`
   `./host_farm farm_L32_200.xclbin data/r20000_jobs.bin data/r20000_exp.bin 20000`
   Power: `xrt-smi examine -r electrical` in a second terminal.

## Known limitation and fix
Operand A of the engine multiplier is 40 bits. Widening it to about 44 bits should remove the 3 flagged
scenarios; this has not been built or run yet.

## Licence
No licence is set. Add one before making the repository public.
