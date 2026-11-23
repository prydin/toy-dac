set_property -dict {PACKAGE_PIN H4 IOSTANDARD LVCMOS33} [get_ports ext_clk2]
create_clock -period 40.690104 -name audio48 [get_ports ext_clk2]

set_property -dict {PACKAGE_PIN J2 IOSTANDARD LVCMOS33} [get_ports ext_clk1_enable]
set_property -dict {PACKAGE_PIN H2 IOSTANDARD LVCMOS33} [get_ports ext_clk2_enable]

set_property -dict {PACKAGE_PIN A4 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports dac_out_l]
set_property -dict {PACKAGE_PIN A3 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports dac_out_ln]
set_property -dict {PACKAGE_PIN K14 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports dac_out_r]
set_property -dict {PACKAGE_PIN L14 IOSTANDARD LVCMOS33 SLEW FAST DRIVE 12} [get_ports dac_out_rn]
set_property IOB TRUE [get_ports {dac_out_l dac_out_ln dac_out_r dac_out_rn}]
