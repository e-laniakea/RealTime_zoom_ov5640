# Vivado batch synthesis, implementation, and bitstream build script
# Usage: vivado -mode batch -source fpga/scripts/build_bitstream.tcl

set script_dir [file dirname [file normalize [info script]]]
set fpga_dir   [file normalize [file join $script_dir ..]]
set prj_file   [file join $fpga_dir prj realtime_zoom_ov5640.xpr]

if {![file exists $prj_file]} {
    source [file join $script_dir create_project.tcl]
} else {
    open_project $prj_file
}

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

puts "BITSTREAM_READY: [file normalize [file join [get_property DIRECTORY [get_runs impl_1]] ov5640_zoom_udp_top.bit]]"
close_project
