# MS1768 Arria 10 PCIe#1 + 4x FEC + Dual-Channel DDR4-2133 HARQ timing constraints
create_clock -name clk_u59 -period 10.000 [get_ports clk_u59]
if {[llength [get_ports -nowarn clk_pcie1]]} {
    create_clock -name clk_pcie1 -period 10.000 [get_ports clk_pcie1]
}
if {[llength [get_ports -nowarn clk_y4]]} {
    create_clock -name clk_y4 -period 3.750 [get_ports clk_y4]
}
if {[llength [get_ports -nowarn clk_y3]]} {
    create_clock -name clk_y3 -period 3.750 [get_ports clk_y3]
}
derive_clock_uncertainty

# Diagnostic & DDR4 status synchronizers (quasi-static / CDC 2-FF synchronizers)
set_false_path -to [get_registers {*u_diag|g_s1[*]}]
set_false_path -to [get_registers {*u_diag|st_s1[*]}]
set_false_path -to [get_registers {*ddr4_stat_s1[*]}]

# Shared EMIF power-on reset counter on clk_u59 (asynchronous to EMIF domains)
set_false_path -from [get_registers {*por_cnt*}]

# LEDs and PERST# are asynchronous / human-visible
set_false_path -to [get_ports {leds[*]}]
set_false_path -from [get_ports {pcie1_perstn}]
