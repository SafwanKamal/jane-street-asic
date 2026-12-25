# Nexys 4 DDR Rev C: Digilent/digilent-xdc Nexys-4-DDR-Master.xdc
# Verified against SHA256 36b0dd2332991699f478f430f0f01add968ff375c65c6d76a301e864ffb70572.
set_property PACKAGE_PIN E3 [get_ports CLK100MHZ]
set_property PACKAGE_PIN C12 [get_ports CPU_RESETN]
set_property PACKAGE_PIN C4 [get_ports UART_TXD_IN]
set_property PACKAGE_PIN D4 [get_ports UART_RXD_OUT]
set_property PACKAGE_PIN E15 [get_ports ACL_MISO]
set_property PACKAGE_PIN F14 [get_ports ACL_MOSI]
set_property PACKAGE_PIN F15 [get_ports ACL_SCLK]
set_property PACKAGE_PIN D15 [get_ports ACL_CSN]
set_property PACKAGE_PIN C14 [get_ports TMP_SCL]
set_property PACKAGE_PIN C15 [get_ports TMP_SDA]
set_property PACKAGE_PIN H17 [get_ports {LED[0]}]
set_property PACKAGE_PIN K15 [get_ports {LED[1]}]
set_property PACKAGE_PIN J13 [get_ports {LED[2]}]
set_property IOSTANDARD LVCMOS33 [get_ports *]
# Same board configuration bank as demo/nexys.xdc.
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
create_clock -name input_100 -period 10.000 [get_ports CLK100MHZ]
# UART, pads and reset are asynchronous to this clock. No FPGA timing
# exceptions: external device timing/risetimes still require board measurement.
