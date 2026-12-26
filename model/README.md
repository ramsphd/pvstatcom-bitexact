# All-integer loop model (spec for the plant + supervisor RTL)
emu_int.c = sweep_fx.c (integer controller + integer plant, Isat = 0) + INT=1 loop: integer ADC, integer supervisor,
integer trip monitors, streaming power metric.  Host (double) computes only per-scenario constants and the initial operating point.
Build: gcc -O3 -ffp-contract=off -fopenmp -o emu_int emu_int.c -lm
Run:   FXP=24 INT=1 ./emu_int matrix 0 0 out.csv ;  FXP=24 INT=1 ./emu_int random 20000 777 out.csv ;  python3 cmp_fx.py base.csv out.csv
       ./emu_int matrix 0 0 base.csv   (double loop, the reference)
Checks: SUPCHK=1 runs the double supervisor beside the integer one on identical inputs (lock-step); SUPDBG=1 prints first divergences.
        PERT=<x> perturbs the initial alpha current of the double model (sensitivity baseline).
Defined deviations from the double loop: ADC ties round half up (double: ties to even); hold timer counted in ticks (exact 200);
all products round to nearest at Q24; final power uses the same trapezoid-of-prefix-sums form a hardware accumulator would use
(cross-checked against the array form in every case: no differences).
Model of a hardware design, not RTL.
