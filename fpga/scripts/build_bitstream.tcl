# Vivado batch synthesis, implementation, and bitstream build script
# Usage: vivado -mode batch -source fpga/scripts/build_bitstream.tcl

set script_dir [file dirname [file normalize [info script]]]
set fpga_dir   [file normalize [file join $script_dir ..]]
set prj_file   [file join $fpga_dir prj realtime_zoom_ov5640.xpr]
if {[info exists ::env(ZOOM_BUILD_DIR)]} { set prj_file [file join $::env(ZOOM_BUILD_DIR) realtime_zoom_ov5640.xpr] }

if {![file exists $prj_file]} {
    source [file join $script_dir create_project.tcl]
} else {
    open_project $prj_file
}
# Older generated projects predate the HDMI modules. Keep their fileset current.
set obsolete [get_files -quiet */hdmi_tx.v]
if {[llength $obsolete]} {remove_files $obsolete}
foreach src [concat [glob [file join $fpga_dir rtl video hdmi_*.v]] [glob [file join $fpga_dir rtl video dvi *.v]]] {
    if {![llength [get_files -quiet $src]]} { add_files -norecurse -fileset sources_1 $src }
}
update_compile_order -fileset sources_1

# MIG reads its relative memory description from the IP output directory.
set mig_dir [get_property IP_OUTPUT_DIR [get_ips mig_7series_0]]
file mkdir $mig_dir
file copy -force [file join $fpga_dir ip mig_7series_0 mig_a.prj] $mig_dir
reset_run synth_1
launch_runs synth_1 -jobs 4
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
    error "synth_1 failed"
}

launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    error "impl_1 failed"
}

open_run impl_1
set dir [get_property DIRECTORY [get_runs impl_1]]
write_debug_probes -force [file join $dir ov5640_zoom_udp_top.ltx]
report_timing_summary -report_unconstrained -file [file join $dir timing_review.rpt]
report_cdc -details -file [file join $dir cdc_review.rpt]
puts "BITSTREAM_GENERATED: [file join $dir ov5640_zoom_udp_top.bit] (review timing before use)"
close_project
