# Package rtl/*.vhd as a Vitis RTL kernel (farm_kernel.xo).  Run:  vivado -mode batch -source scripts/gen_xo.tcl
# Follows the structure of Xilinx's rtl_kernel packaging example.  NOT run by the author (no Vivado in the authoring sandbox):
# if packaging errors appear, send the first error line.
set kname farm_kernel
set part  xcu55c-fsvh2892-2L-e
set root  [file normalize [file dirname [info script]]/..]
set work  $root/build_xo
file delete -force $work
create_project -force kpack $work/kpack -part $part
set files [list pvs_pkg sincos_pkg fx_isqrt fx_div sincos park pll_srf cc_fast32 invpark_duty ctrl_core lane_top prog_pkg eng_vm lane_eng farm_kernel]
foreach f $files { add_files -norecurse $root/rtl/$f.vhd }
set_property file_type {VHDL 2008} [get_files *.vhd]
set_property top $kname [current_fileset]
update_compile_order -fileset sources_1

ipx::package_project -root_dir $work/ip -vendor ethz -library user -taxonomy /UserIP -import_files -set_current true
set core [ipx::current_core]
set_property core_revision 1 $core
set_property name $kname $core
set_property display_name $kname $core
# clock/reset and bus interfaces
ipx::infer_bus_interfaces $core
ipx::associate_bus_interfaces -busif s_axi_control -clock ap_clk $core
ipx::associate_bus_interfaces -busif m_axi_gmem    -clock ap_clk $core
ipx::associate_bus_interfaces -clock ap_clk -reset ap_rst_n $core
# the 64-bit buffer pointer and n_ticks are registers of the control interface
set mm [ipx::add_memory_map -quiet s_axi_control $core]
set ab [ipx::add_address_block -quiet reg0 $mm]
set_property range 4096 $ab
set_property slave_memory_map_ref s_axi_control [ipx::get_bus_interfaces s_axi_control -of_objects $core]
proc addreg {ab name off size desc} {
  set r [ipx::add_register -quiet $name $ab]
  set_property address_offset $off $r
  set_property size $size $r
  set_property description $desc $r
  return $r
}
addreg $ab CTRL  0x000 32 "Control signals"
addreg $ab GIE   0x004 32 "Global interrupt enable"
addreg $ab IER   0x008 32 "Interrupt enable"
addreg $ab ISR   0x00C 32 "Interrupt status"
set r [addreg $ab jobs 0x010 64 "jobs buffer address"]
set p [ipx::add_register_parameter -quiet ASSOCIATED_BUSIF $r]
set_property value m_axi_gmem $p
set r [addreg $ab results 0x01C 64 "results buffer address"]
set p [ipx::add_register_parameter -quiet ASSOCIATED_BUSIF $r]
set_property value m_axi_gmem $p
addreg $ab n_jobs 0x028 32 "number of scenarios"
set_property core_revision 2 $core
ipx::create_xgui_files $core
ipx::update_checksums $core
ipx::save_core $core
close_project

# package the .xo
if {[file exists $root/farm_kernel.xo]} { file delete -force $root/farm_kernel.xo }
package_xo -xo_path $root/farm_kernel.xo -kernel_name $kname -ip_directory $work/ip -kernel_xml $root/scripts/kernel.xml
puts "DONE: $root/farm_kernel.xo"
