#!/bin/bash
cd "$(dirname "$0")/.."
SRC="rtl/pvs_pkg.vhd rtl/sincos_pkg.vhd rtl/sincos.vhd rtl/park.vhd rtl/fx_isqrt.vhd rtl/fx_div.vhd rtl/pll_srf.vhd rtl/cc_fast32.vhd rtl/invpark_duty.vhd rtl/ctrl_core.vhd rtl/lane_top.vhd rtl/prog_pkg.vhd rtl/eng_vm.vhd rtl/lane_eng.vhd rtl/farm_kernel.vhd tb/tb_farm.vhd"
mkdir -p sim/work && ghdl -a --std=08 --workdir=sim/work $SRC && ghdl -r --std=08 --workdir=sim/work tb_farm "$@"
