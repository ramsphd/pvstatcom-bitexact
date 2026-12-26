# Measured results (workload: 20,000 random scenarios, seed 777, 150,103,563 controller ticks)

| Platform | Speed (M ticks/s) | Power | Energy per tick | Exactness |
|---|---|---|---|---|
| CPU, AMD EPYC 7302P, 32 threads | 67.36 | 155 W (rated TDP; RAPL not readable) | 2.30 uJ | 20,000 / 20,000 |
| GPU, one AMD Instinct MI210 (ROCm 6.3.3) | 850.86 | 175.6 W mean, 182.0 W peak (rocm-smi) | 0.21 uJ | 20,000 / 20,000 |
| FPGA, Alveo U55C, 32 lanes @ 200 MHz | 1.74 | 22.4 W mean, 23.7 W peak (xrt-smi, 576 samples; idle 17.8 W) | 12.9 uJ | 19,997 / 20,000, 3 flagged |

FPGA flagged scenarios: 7604, 12578, 15721. All three send a 41-bit first operand to six multiply
instructions (program counters 52, 55, 58, 543, 546, 549) against the engine's 40-bit limit; the
engine's sticky overflow flag is raised. The Python model of the same program matches the C model on all three.
Second operand peaks at 52 bits against its 53-bit limit.

One lane (engine + controller core), 250 MHz routed: WNS +0.367 ns, WHS +0.043 ns, 0 failing endpoints,
9,222 LUTs, 67 DSPs, 11 BRAM. 300 MHz does not close (WNS -0.050 ns).

The FPGA is used as a fast digital emulator of the controller RTL, not as hardware-in-the-loop.
