# pio16 (P14, IO_L11P_T1_SRCC_14) as the clock input. 25 MHz = 40 ns.
# CLOCK_DEDICATED_ROUTE is deliberately left at its default (TRUE):
# if P14 were not clock-capable, placement would stop with an error.
set_property -dict {PACKAGE_PIN P14 IOSTANDARD LVCMOS33} [get_ports pio16]
create_clock -period 40.000 -name ext25 [get_ports pio16]

set_property -dict {PACKAGE_PIN E2 IOSTANDARD LVCMOS33} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN K1 IOSTANDARD LVCMOS33} [get_ports {led[1]}]
set_property -dict {PACKAGE_PIN L1 IOSTANDARD LVCMOS33} [get_ports pio1]
set_property -dict {PACKAGE_PIN M4 IOSTANDARD LVCMOS33} [get_ports pio2]

# Outputs are free-running test signals; no I/O timing to check.
set_false_path -to [get_ports {led[*] pio1 pio2}]

set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
