#!/bin/bash
# Build the farm xclbin on a HACC server (Vivado + Vitis 2024.2 on the PATH; XRT: source /opt/xilinx/xrt/setup.sh).
#   usage:  LANES=24 FREQ=250 nohup bash scripts/build_farm.sh > build.out 2>&1 &
# LANES = number of engine lanes (default 24); FREQ = kernel clock in MHz (default 250).
set -e
LANES=${LANES:-24}; FREQ=${FREQ:-250}
PLAT=${PLAT:-xilinx_u55c_gen3x16_xdma_3_202210_1}
sed -i "s/generic (L : natural := [0-9]*;/generic (L : natural := $LANES;/" rtl/farm_kernel.vhd
grep -n "generic (L" rtl/farm_kernel.vhd
vivado -mode batch -nojournal -log gen_xo.log -source scripts/gen_xo.tcl > /dev/null
ls -la farm_kernel.xo
cat > scripts/link.cfg <<CFG
[connectivity]
nk=farm_kernel:1:farm_kernel_1
sp=farm_kernel_1.m_axi_gmem:HBM[0]
[clock]
defaultFreqHz=$((FREQ*1000000))
CFG
v++ -t hw --platform $PLAT --link --config scripts/link.cfg --kernel_frequency $FREQ -j 8 -o farm_L${LANES}_${FREQ}.xclbin farm_kernel.xo
ls -la farm_L${LANES}_${FREQ}.xclbin
grep -E "WNS|WHS" -r _x/reports/link/imp/*timing_summary*routed*.rpt 2>/dev/null | head -4 || true
