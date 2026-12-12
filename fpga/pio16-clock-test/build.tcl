# Batch build: vivado -mode batch -source build.tcl
set source_dir [file dirname [file normalize [info script]]]
set build_dir [file join $source_dir build]
file mkdir $build_dir
create_project -in_memory -part xc7s25csga225-1
read_verilog [file join $source_dir pio16_clock_test.v]
read_xdc [file join $source_dir pio16_clock_test.xdc]
synth_design -top pio16_clock_test -part xc7s25csga225-1
opt_design
# Fails here (Place 30-574 or similar) if P14 has no dedicated route to the BUFG.
place_design
route_design

# Record what Vivado says about the pin and the clock path.
set fp [open [file join $build_dir pin_report.txt] w]
set pin [get_package_pins P14]
puts $fp "P14 PIN_FUNC: [get_property PIN_FUNC $pin]"
foreach p [list_property $pin] {
    if {[string match -nocase *CLK* $p]} { puts $fp "P14 $p: [get_property $p $pin]" }
}
puts $fp "IBUF site: [get_property LOC [get_cells clk_ibuf_inst]]"
puts $fp "BUFG site: [get_property LOC [get_cells clk_bufg_inst]]"
puts $fp "Net clk_ibuf CLOCK_DEDICATED_ROUTE: [get_property CLOCK_DEDICATED_ROUTE [get_nets clk_ibuf]]"
close $fp
report_clock_utilization -file [file join $build_dir clock_utilization.rpt]
report_timing_summary -file [file join $build_dir timing.rpt]
if {[get_property SLACK [get_timing_paths -delay_type max -max_paths 1]] < 0} {
    error "pio16 clock test failed setup timing"
}
write_bitstream -force [file join $build_dir pio16_clock_test.bit]
puts "pio16 clock test built: see build/pin_report.txt"
