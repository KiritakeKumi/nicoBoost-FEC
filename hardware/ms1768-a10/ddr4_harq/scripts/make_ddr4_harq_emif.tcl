# SPDX-License-Identifier: GPL-3.0-only
# ============================================================================
# Platform Designer (qsys-script) Integration Script: Dual-Channel DDR4-2133
# HARQ Subsystem for Microsoft 1768 Arria 10 (10AXF40AA)
# ============================================================================
# Usage (Quartus Prime Pro 26.3, with qsys/bin on PATH):
#   qsys-script --script=make_ddr4_harq_emif.tcl
#   qsys-generate ddr4_harq_emif.qsys --synthesis=VERILOG
#
# Verified MS1768 Dual-Channel DDR4-2133 (--nodebug) Configuration:
#
# MANDATORY MS1768 Dual-EMIF Same-Column Quartus Rules Enforced:
#   1. Shared global_reset_n (Quartus Error 18090):
#      A single reset_bridge drives BOTH emif_top and emif_bot global_reset_n.
#      Never AND independent ISSP or local resets into per-EMIF global_reset_n.
#   2. No Dual Debug Interface Export (Quartus Error 19874):
#      Both EMIFs use --nodebug settings:
#        DIAG_DDR4_EXPORT_SEQ_AVALON_SLAVE = CAL_DEBUG_EXPORT_MODE_DISABLED
#        DIAG_DDR4_EX_DESIGN_ISSP_EN       = false
#      Status (local_cal_success/fail) and ECC interrupts export to BAR2 CSRs.
#   3. DDR4-2133 Only:
#      PHY_DDR4_MEM_CLK_FREQ_MHZ = 1066.667, PHY_DDR4_USER_REF_CLK_FREQ_MHZ = 266.667
#      (DDR4-2400 is not viable on MS1768).
#      TOP refclk = clk_y4 (PIN_J3 / PIN_K3, LVDS)
#      BOT refclk = clk_y3 (PIN_AG5 / PIN_AG6, LVDS)
# ============================================================================

package require -exact qsys 26.3

create_system ddr4_harq_emif
set_project_property DEVICE_FAMILY {Arria 10}
set_project_property DEVICE {10AXF40AA}

# ----------------------------------------------------------------------------
# Shared 250 MHz Core Clock & Shared Global EMIF Reset (Error 18090 Rule)
# ----------------------------------------------------------------------------
add_instance core_clk_in altera_clock_bridge
set_instance_parameter_value core_clk_in EXPLICIT_CLOCK_RATE 250000000

add_instance core_rst_in altera_reset_bridge
set_instance_parameter_value core_rst_in ACTIVE_LOW_RESET 1
set_instance_parameter_value core_rst_in SYNCHRONOUS_EDGES deassert
add_connection core_clk_in.out_clk core_rst_in.clk

# Single shared async global_reset_n feeding BOTH TOP and BOT EMIFs
add_instance shared_emif_rst altera_reset_bridge
set_instance_parameter_value shared_emif_rst ACTIVE_LOW_RESET 1
set_instance_parameter_value shared_emif_rst SYNCHRONOUS_EDGES none

# ----------------------------------------------------------------------------
# Helper: Configure one MS1768 Verified DDR4-2133 --nodebug EMIF Instance
# ----------------------------------------------------------------------------
proc configure_ms1768_ddr4_2133_nodbg {inst_name} {
    add_instance $inst_name altera_emif

    # Protocol & PHY Clocking (DDR4-2133, Quarter Rate -> 266.667 MHz emif_usr_clk)
    set_instance_parameter_value $inst_name PROTOCOL_ENUM                        {PROTOCOL_DDR4}
    set_instance_parameter_value $inst_name PHY_DDR4_RATE_ENUM                   {RATE_QUARTER}
    set_instance_parameter_value $inst_name PHY_DDR4_MEM_CLK_FREQ_MHZ            {1066.667}
    set_instance_parameter_value $inst_name PHY_DDR4_DEFAULT_REF_CLK_FREQ        {false}
    set_instance_parameter_value $inst_name PHY_DDR4_USER_REF_CLK_FREQ_MHZ       {266.667}
    set_instance_parameter_value $inst_name PHY_DDR4_REF_CLK_JITTER_PS           {10.0}
    set_instance_parameter_value $inst_name PHY_DDR4_DEFAULT_IO                  {true}
    set_instance_parameter_value $inst_name PHY_DDR4_IO_VOLTAGE                  {1.2}
    set_instance_parameter_value $inst_name PHY_DDR4_HPS_ENABLE_EARLY_RELEASE    {false}
    set_instance_parameter_value $inst_name PHY_DDR4_USER_AC_SLEW_RATE_ENUM      {SLEW_RATE_FAST}
    set_instance_parameter_value $inst_name PHY_DDR4_USER_CK_SLEW_RATE_ENUM      {SLEW_RATE_FAST}
    set_instance_parameter_value $inst_name PHY_DDR4_USER_AUTO_STARTING_VREFIN_EN {true}
    set_instance_parameter_value $inst_name PHY_DDR4_USER_STARTING_VREFIN        {70.0}
    set_instance_parameter_value $inst_name PHY_DDR4_USER_DLL_CORE_UPDN_EN       {true}
    set_instance_parameter_value $inst_name PHY_DDR4_USER_PING_PONG_EN           {false}

    # Memory Geometry (Discrete, 1 Rank, 72-bit DQ = 64b data + 8b ECC, 2 GiB/ch)
    set_instance_parameter_value $inst_name MEM_DDR4_FORMAT_ENUM                 {MEM_FORMAT_DISCRETE}
    set_instance_parameter_value $inst_name MEM_DDR4_NUM_OF_DIMMS                {1}
    set_instance_parameter_value $inst_name MEM_DDR4_RANKS_PER_DIMM              {1}
    set_instance_parameter_value $inst_name MEM_DDR4_DISCRETE_CS_WIDTH           {1}
    set_instance_parameter_value $inst_name MEM_DDR4_CK_WIDTH                    {1}
    set_instance_parameter_value $inst_name MEM_DDR4_CKE_PER_DIMM                {1}
    set_instance_parameter_value $inst_name MEM_DDR4_ROW_ADDR_WIDTH              {15}
    set_instance_parameter_value $inst_name MEM_DDR4_COL_ADDR_WIDTH              {10}
    set_instance_parameter_value $inst_name MEM_DDR4_BANK_ADDR_WIDTH             {2}
    set_instance_parameter_value $inst_name MEM_DDR4_BANK_GROUP_WIDTH            {1}
    set_instance_parameter_value $inst_name MEM_DDR4_CHIP_ID_WIDTH               {0}
    set_instance_parameter_value $inst_name MEM_DDR4_DQ_WIDTH                    {72}
    set_instance_parameter_value $inst_name MEM_DDR4_DQ_PER_DQS                  {8}
    set_instance_parameter_value $inst_name MEM_DDR4_DM_EN                       {true}
    set_instance_parameter_value $inst_name MEM_DDR4_READ_DBI                    {true}
    set_instance_parameter_value $inst_name MEM_DDR4_WRITE_DBI                   {false}
    set_instance_parameter_value $inst_name MEM_DDR4_WRITE_CRC                   {false}
    set_instance_parameter_value $inst_name MEM_DDR4_ALERT_PAR_EN                {true}
    set_instance_parameter_value $inst_name MEM_DDR4_ALERT_N_AC_LANE             {0}
    set_instance_parameter_value $inst_name MEM_DDR4_ALERT_N_AC_PIN              {0}
    set_instance_parameter_value $inst_name MEM_DDR4_ALERT_N_DQS_GROUP           {0}
    set_instance_parameter_value $inst_name MEM_DDR4_DLL_EN                      {true}
    set_instance_parameter_value $inst_name MEM_DDR4_DRV_STR_ENUM                {DDR4_DRV_STR_RZQ_7}
    set_instance_parameter_value $inst_name MEM_DDR4_RTT_NOM_ENUM                {DDR4_RTT_NOM_RZQ_4}
    set_instance_parameter_value $inst_name MEM_DDR4_USE_DEFAULT_ODT             {true}
    set_instance_parameter_value $inst_name MEM_DDR4_ODT_IN_POWERDOWN            {true}
    set_instance_parameter_value $inst_name MEM_DDR4_READ_PREAMBLE               {2}
    set_instance_parameter_value $inst_name MEM_DDR4_WRITE_PREAMBLE              {1}
    set_instance_parameter_value $inst_name MEM_DDR4_USER_VREFDQ_TRAINING_VALUE  {56.0}
    set_instance_parameter_value $inst_name MEM_DDR4_DEFAULT_VREFOUT             {true}

    # Verified DDR4-2133 Timing Parameters (tCL=15, tWCL=11)
    set_instance_parameter_value $inst_name MEM_DDR4_SPEEDBIN_ENUM               {DDR4_SPEEDBIN_2133}
    set_instance_parameter_value $inst_name MEM_DDR4_TCL                         {15}
    set_instance_parameter_value $inst_name MEM_DDR4_WTCL                        {11}
    set_instance_parameter_value $inst_name MEM_DDR4_TCCD_L_CYC                  {6}
    set_instance_parameter_value $inst_name MEM_DDR4_TCCD_S_CYC                  {4}
    set_instance_parameter_value $inst_name MEM_DDR4_TRAS_NS                     {33.0}
    set_instance_parameter_value $inst_name MEM_DDR4_TRCD_NS                     {14.06}
    set_instance_parameter_value $inst_name MEM_DDR4_TRP_NS                      {14.06}
    set_instance_parameter_value $inst_name MEM_DDR4_TREFI_US                    {7.8}
    set_instance_parameter_value $inst_name MEM_DDR4_TRFC_NS                     {260.0}
    set_instance_parameter_value $inst_name MEM_DDR4_TFAW_NS                     {30.0}
    set_instance_parameter_value $inst_name MEM_DDR4_TRRD_L_CYC                  {7}
    set_instance_parameter_value $inst_name MEM_DDR4_TRRD_S_CYC                  {6}
    set_instance_parameter_value $inst_name MEM_DDR4_TWR_NS                      {15.0}
    set_instance_parameter_value $inst_name MEM_DDR4_TWTR_L_CYC                  {8}
    set_instance_parameter_value $inst_name MEM_DDR4_TWTR_S_CYC                  {3}
    set_instance_parameter_value $inst_name MEM_DDR4_TMRD_CK_CYC                 {8}
    set_instance_parameter_value $inst_name MEM_DDR4_TINIT_US                    {500}

    # Controller Features: ECC Auto-Correction ON, Reordering ON
    set_instance_parameter_value $inst_name CTRL_DDR4_ECC_EN                     {true}
    set_instance_parameter_value $inst_name CTRL_DDR4_ECC_AUTO_CORRECTION_EN     {true}
    set_instance_parameter_value $inst_name CTRL_DDR4_REORDER_EN                 {true}
    set_instance_parameter_value $inst_name CTRL_DDR4_STARVE_LIMIT               {10}
    set_instance_parameter_value $inst_name CTRL_DDR4_AUTO_POWER_DOWN_EN         {false}
    set_instance_parameter_value $inst_name CTRL_DDR4_AUTO_PRECHARGE_EN          {false}
    set_instance_parameter_value $inst_name CTRL_DDR4_MMR_EN                     {false}
    set_instance_parameter_value $inst_name CTRL_DDR4_SELF_REFRESH_EN            {false}
    set_instance_parameter_value $inst_name CTRL_DDR4_USER_PRIORITY_EN           {false}
    set_instance_parameter_value $inst_name CTRL_DDR4_USER_REFRESH_EN            {false}

    # Board Skew Parameters (Catapult v3 / MS1768)
    set_instance_parameter_value $inst_name BOARD_DDR4_IS_SKEW_WITHIN_AC_DESKEWED  {false}
    set_instance_parameter_value $inst_name BOARD_DDR4_IS_SKEW_WITHIN_DQS_DESKEWED {true}
    set_instance_parameter_value $inst_name BOARD_DDR4_MAX_CK_DELAY_NS             {0.6}
    set_instance_parameter_value $inst_name BOARD_DDR4_MAX_DQS_DELAY_NS            {0.6}

    # MANDATORY --nodebug settings for Dual-Channel Same-Column (Quartus Error 18090 & 19874)
    set_instance_parameter_value $inst_name DIAG_DDR4_EXPORT_SEQ_AVALON_SLAVE    {CAL_DEBUG_EXPORT_MODE_DISABLED}
    set_instance_parameter_value $inst_name DIAG_DDR4_EX_DESIGN_ISSP_EN          {false}
    set_instance_parameter_value $inst_name DIAG_DDR4_EFFICIENCY_MONITOR         {EFFMON_MODE_DISABLED}
}

# ----------------------------------------------------------------------------
# Instantiate TOP (ch0, even absolute_cb_id) & BOT (ch1, odd absolute_cb_id)
# ----------------------------------------------------------------------------
configure_ms1768_ddr4_2133_nodbg emif_top
configure_ms1768_ddr4_2133_nodbg emif_bot

# Shared global_reset_n connected to BOTH EMIFs (Error 18090 rule)
add_connection shared_emif_rst.out_reset emif_top.global_reset_reset_sink
add_connection shared_emif_rst.out_reset emif_bot.global_reset_reset_sink

# ----------------------------------------------------------------------------
# 250 MHz <-> 266.667 MHz 512-bit Avalon-MM Clock Crossing Bridges (TOP & BOT)
# ----------------------------------------------------------------------------
foreach {ch emif_inst} {ch0 emif_top ch1 emif_bot} {
    set cdc "${ch}_cdc_bridge"
    add_instance $cdc altera_avalon_mm_clock_crossing_bridge
    set_instance_parameter_value $cdc DATA_WIDTH             512
    set_instance_parameter_value $cdc SYMBOL_WIDTH           8
    set_instance_parameter_value $cdc ADDRESS_WIDTH          31
    set_instance_parameter_value $cdc USE_AUTO_ADDRESS_WIDTH 0
    set_instance_parameter_value $cdc ADDRESS_UNITS          SYMBOLS
    set_instance_parameter_value $cdc MAX_BURST_SIZE         64
    set_instance_parameter_value $cdc COMMAND_FIFO_DEPTH     128
    set_instance_parameter_value $cdc RESPONSE_FIFO_DEPTH    128
    set_instance_parameter_value $cdc MASTER_SYNC_DEPTH      2
    set_instance_parameter_value $cdc SLAVE_SYNC_DEPTH       2

    # Slave side: 250 MHz FEC / harq_ddr4_mgr domain
    add_connection core_clk_in.out_clk $cdc.s0_clk
    add_connection core_rst_in.out_reset $cdc.s0_reset

    # Master side: 266.667 MHz EMIF user clock domain
    add_connection "${emif_inst}.emif_usr_clk"     "$cdc.m0_clk"
    add_connection "${emif_inst}.emif_usr_reset_n" "$cdc.m0_reset"
    add_connection "$cdc.m0"                       "${emif_inst}.ctrl_amm_0"
    set_connection_parameter_value "$cdc.m0/${emif_inst}.ctrl_amm_0" baseAddress {0x00000000}
}

# ----------------------------------------------------------------------------
# Export Interfaces for Top-Level Integration with harq_ddr4_mgr & pcie_sys_a
# ----------------------------------------------------------------------------
add_interface core_clk        clock   sink
set_interface_property core_clk        EXPORT_OF core_clk_in.in_clk
add_interface core_rst_n      reset   sink
set_interface_property core_rst_n      EXPORT_OF core_rst_in.in_reset
add_interface global_reset_n  reset   sink
set_interface_property global_reset_n  EXPORT_OF shared_emif_rst.in_reset

# 250 MHz 512-bit Avalon-MM slave ports (connect directly to harq_ddr4_mgr ch0/ch1 masters)
# Note: harq_ddr4_mgr emits 25-bit word addresses; shift left by 6 bits ({amm_address, 6'b0})
# when connecting to byte-addressed (ADDRESS_UNITS=SYMBOLS) 31-bit bridge slave ports.
add_interface ch0_amm avalon slave
set_interface_property ch0_amm EXPORT_OF ch0_cdc_bridge.s0
add_interface ch1_amm avalon slave
set_interface_property ch1_amm EXPORT_OF ch1_cdc_bridge.s0

# Physical DDR4 TOP (clk_y4 J3/K3) & BOT (clk_y3 AG5/AG6) pins + CSR status conduits
foreach {ch emif_inst} {top emif_top bot emif_bot} {
    add_interface "${ch}_pll_ref_clk" clock   sink
    set_interface_property "${ch}_pll_ref_clk" EXPORT_OF "${emif_inst}.pll_ref_clk"

    add_interface "${ch}_oct"         conduit end
    set_interface_property "${ch}_oct"         EXPORT_OF "${emif_inst}.oct"

    add_interface "${ch}_mem"         conduit end
    set_interface_property "${ch}_mem"         EXPORT_OF "${emif_inst}.mem"

    add_interface "${ch}_status"      conduit end
    set_interface_property "${ch}_status"      EXPORT_OF "${emif_inst}.status"

    add_interface "${ch}_ecc_irq"     conduit end
    set_interface_property "${ch}_ecc_irq"     EXPORT_OF "${emif_inst}.ctrl_ecc_user_interrupt_0"
}

save_system ddr4_harq_emif.qsys
