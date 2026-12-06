# Vivado project creation script for RealTime_zoom_ov5640
# Usage: vivado -mode batch -source fpga/scripts/create_project.tcl

set script_dir [file dirname [file normalize [info script]]]
set fpga_dir   [file normalize [file join $script_dir ..]]
set prj_dir    [file join $fpga_dir prj]
if {[info exists ::env(ZOOM_BUILD_DIR)]} { set prj_dir [file normalize $::env(ZOOM_BUILD_DIR)] }
set prj_name   "realtime_zoom_ov5640"
set part_name  "xc7a35tfgg484-2"

file mkdir $prj_dir
create_project $prj_name $prj_dir -part $part_name -force

set obj [current_project]
set_property -name "default_lib" -value "xil_defaultlib" -objects $obj
set_property -name "simulator_language" -value "Mixed" -objects $obj
set_property -name "target_language" -value "Verilog" -objects $obj

# Add all RTL Verilog sources
set rtl_dir [file join $fpga_dir rtl]
set rtl_files [list]
foreach sub {top ov5640 scale video video/dvi ddr3 fifo eth eth/arp eth/gmii_to_rgmii eth/udp} {
    foreach f [lsort [glob -nocomplain -directory [file join $rtl_dir $sub] *.v]] {
        lappend rtl_files $f
    }
}
add_files -norecurse -fileset sources_1 $rtl_files
set_property top ov5640_zoom_udp_top [get_filesets sources_1]

# Add simulation testbench to sim_1
add_files -norecurse -fileset sim_1 [file join $fpga_dir sim tb_ov5640_zoom_pipeline.v]
set_property top tb_ov5640_zoom_pipeline [get_filesets sim_1]

# Add constraints
add_files -norecurse -fileset constrs_1 [file join $fpga_dir constraints ov5640_zoom_udp_top.xdc]

# Import Vivado IP cores (clk_wiz_0, mig_7series_0 + mig_a.prj, ila_0)
set ip_dir [file join $fpga_dir ip]
import_ip -files [file join $ip_dir clk_wiz_0 clk_wiz_0.xci]
import_ip -files [file join $ip_dir mig_7series_0 mig_7series_0.xci]
file copy -force [file join $ip_dir mig_7series_0 mig_a.prj] [file dirname [get_property IP_FILE [get_ips mig_7series_0]]]
import_ip -files [file join $ip_dir ila_0 ila_0.xci]
foreach ip [get_ips] {
    if {[get_property IS_LOCKED $ip]} { upgrade_ip $ip }
}

update_compile_order -fileset sources_1
update_compile_order -fileset sim_1
puts "PROJECT_CREATED: [file join $prj_dir ${prj_name}.xpr]"
