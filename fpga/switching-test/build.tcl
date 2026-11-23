set source_dir [file dirname [file normalize [info script]]]
set build_dir [file join $source_dir build]
file mkdir $build_dir
create_project -in_memory -part xc7s25csga225-1
read_verilog [file join $source_dir switching_test.v]
read_xdc [file join $source_dir switching_test.xdc]
synth_design -top switching_test -part xc7s25csga225-1
opt_design
place_design
route_design
report_timing_summary -file [file join $build_dir timing.rpt]
if {[get_property SLACK [get_timing_paths -delay_type max -max_paths 1]] < 0} {
    error "Switching test failed setup timing"
}
if {[get_property SLACK [get_timing_paths -delay_type min -max_paths 1]] < 0} {
    error "Switching test failed hold timing"
}
write_checkpoint -force [file join $build_dir switching_test_routed.dcp]
write_bitstream -force [file join $build_dir switching_test.bit]
