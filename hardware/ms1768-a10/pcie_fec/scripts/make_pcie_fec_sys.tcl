# SPDX-License-Identifier: GPL-3.0-only
# Platform Designer (Quartus Prime Pro 26.3) generator for MS1768 Arria 10 PCIe + FEC + Dual DDR4-2133 HARQ subsystem.
# Evolves verified M1 pcie_sys_a into a DMA-first batched FEC + Dual-Channel DDR4-2133 HARQ subsystem:
#   - BAR0 (64-bit prefetchable): Arria 10 HIP internal Read/Write DMA descriptor controllers
#   - BAR2 (32-bit non-prefetchable, 4 KiB):
#       0x000: sysid      (0x1768A768)
#       0x010: led_pio    (8-bit output)
#       0x020: stat_pio   (32-bit input, PCIe link/LTSSM + DDR4 cal status)
#       0x100..0x1FF: fec_csr_bridge -> exported Avalon-MM master `fec_csr` (32-bit CSRs for fec_avmm_engine)
#   - BAR4 (64-bit prefetchable, 128 KiB default): debug/direct window to dual-port 256-bit staging RAM
#   - Staging RAM (128 KiB dual-port 256-bit M20K @ 250 MHz coreclkout_hip):
#       s1: pcie.dma_rd_master (Host -> FPGA DMA) + pcie.rxm_bar4 (MMIO debug)
#       s2: pcie.dma_wr_master (FPGA -> Host DMA) + fec_ram_bridge (exported 256-bit Avalon-MM slave `fec_ram` for fec_avmm_engine)
#   - Dual-Channel 72-bit ECC DDR4-2133 EMIFs (`emif_top` / `emif_bot`, --nodebug, shared `global_reset_n`):
#       * harq_ch0_bridge: 512-bit 250 MHz <-> 266.667 MHz CDC bridge -> emif_top.ctrl_amm_0 (2 GiB, even CB IDs)
#       * harq_ch1_bridge: 512-bit 250 MHz <-> 266.667 MHz CDC bridge -> emif_bot.ctrl_amm_0 (2 GiB, odd CB IDs)
#
# CRITICAL MS1768 CONSTRAINTS PRESERVED:
#   1. user_txs_addr_width_hwtcl = 48 (mandatory for Qualcomm SC8280XP >= 4 GiB host physical addresses).
#   2. Single shared global_reset_n driving BOTH emif_top and emif_bot (Quartus Error 18090 rule).
#   3. Both EMIFs use --nodebug (no EMIF Debug Toolkit / no example-design ISSP, Quartus Error 19874 rule).
#   4. DDR4-2133 only (1066.667 MHz mem clk, 266.667 MHz refclk: TOP=clk_y4 J3/K3, BOT=clk_y3 AG5/AG6).
#
# Usage:
#   qsys-script --script=scripts/make_pcie_fec_sys.tcl --quartus-project=ms1768_pcie_fec \
#       --cmd="set SYS pcie_sys_a; set DEVID 0xA768; set STAGING_BYTES 131072"

package require qsys
if {![info exists SYS]}           { set SYS pcie_sys_a }
if {![info exists DEVID]}         { set DEVID 0xA768 }
if {![info exists STAGING_BYTES]} { set STAGING_BYTES 262144 }

if {$STAGING_BYTES == 65536} {
  set BAR4_AW 16
} elseif {$STAGING_BYTES == 131072} {
  set BAR4_AW 17
} elseif {$STAGING_BYTES == 262144} {
  set BAR4_AW 18
} else {
  error "STAGING_BYTES must be 65536, 131072, or 262144 (got $STAGING_BYTES)"
}

create_system $SYS
set_project_property DEVICE_FAMILY "Arria 10"
set_project_property DEVICE 10AXF40AA

# ---- PCIe Hard IP: Gen3 x8 cap (negotiates Gen3 x4 on SC8280XP), 256-bit @ 250 MHz, Avalon-MM with DMA
add_instance pcie altera_pcie_a10_hip
foreach {k v} [list \
  interface_type_hwtcl "Avalon-MM with DMA" internal_controller_hwtcl 1 wrala_hwtcl 0 \
  pll_refclk_freq_hwtcl "100 MHz" port_type_hwtcl "Native endpoint" \
  vendor_id_hwtcl 4466 device_id_hwtcl [expr {$DEVID}] revision_id_hwtcl 1 class_code_hwtcl 16711680 \
  subsystem_vendor_id_hwtcl 4466 subsystem_device_id_hwtcl [expr {$DEVID}] \
  bar0_type_hwtcl "64-bit prefetchable memory" bar0_address_width_hwtcl 28 \
  bar2_type_hwtcl "32-bit non-prefetchable memory" bar2_address_width_hwtcl 12 \
  bar4_type_hwtcl "64-bit prefetchable memory" bar4_address_width_hwtcl $BAR4_AW \
  maximum_payload_size_hwtcl 256 rx_buffer_credit_alloc_hwtcl "Low" \
  cg_impl_cra_av_slave_port_hwtcl 0 enable_hip_status_for_avmm_hwtcl 1 \
  cg_a2p_addr_map_pass_thru_bits_hwtcl 20 user_txs_addr_width_hwtcl 48 \
  select_design_example_hwtcl DMA enable_example_design_sim_hwtcl 0 enable_example_design_tb_hwtcl 0 \
  ] { set_instance_parameter_value pcie $k $v }

# ---- BAR4 + DMA + FEC staging buffer: 128 KiB (or 64 KiB) dual-port 256-bit on-chip M20K RAM
add_instance ram altera_avalon_onchip_memory2
foreach {k v} [list dataWidth 256 memorySize $STAGING_BYTES dualPort true singleClockOperation false \
                    slave1Latency 1 slave2Latency 1 initMemContent false blockType AUTO] {
  set_instance_parameter_value ram $k $v
}

# ---- BAR2 registers: sysid @0x000, LED PIO @0x010, status PIO @0x020
add_instance sysid altera_avalon_sysid_qsys
set_instance_parameter_value sysid id [expr {0x17680000 | ($DEVID & 0xFFFF)}]
add_instance led_pio altera_avalon_pio
foreach {k v} {direction Output width 8 resetValue 0 bitModifyingOutReg false} {
  set_instance_parameter_value led_pio $k $v
}
add_instance stat_pio altera_avalon_pio
foreach {k v} {direction Input width 32} {
  set_instance_parameter_value stat_pio $k $v
}

# ---- BAR2 -> FEC engine 32-bit CSR bridge (mapped at BAR2 0x100..0x1FF)
add_instance fec_csr_bridge altera_avalon_mm_bridge
foreach {k v} {DATA_WIDTH 32 SYMBOL_WIDTH 8 ADDRESS_WIDTH 8 ADDRESS_UNITS SYMBOLS \
               MAX_BURST_SIZE 1 MAX_PENDING_RESPONSES 1 LINEWRAPBURSTS 0 \
               PIPELINE_COMMAND 1 PIPELINE_RESPONSE 1} {
  set_instance_parameter_value fec_csr_bridge $k $v
}

# ---- FEC engine -> Staging RAM 256-bit Avalon-MM bridge (mapped to ram.s2 @ 0x0)
add_instance fec_ram_bridge altera_avalon_mm_bridge
foreach {k v} [list DATA_WIDTH 256 SYMBOL_WIDTH 8 ADDRESS_WIDTH $BAR4_AW ADDRESS_UNITS SYMBOLS \
                    MAX_BURST_SIZE 1 MAX_PENDING_RESPONSES 4 LINEWRAPBURSTS 0 \
                    PIPELINE_COMMAND 1 PIPELINE_RESPONSE 1] {
  set_instance_parameter_value fec_ram_bridge $k $v
}

# ---- Clocks / Resets: PCIe + Staging RAM on coreclkout_hip (250 MHz) + app_nreset_status
foreach {i c r} {ram clk1 reset1 sysid clk reset led_pio clk reset stat_pio clk reset \
                 fec_csr_bridge clk reset fec_ram_bridge clk reset} {
  add_connection pcie.coreclkout_hip $i.$c
  add_connection pcie.app_nreset_status $i.$r
}
add_connection pcie.coreclkout_hip ram.clk2
add_connection pcie.app_nreset_status ram.reset2

# ---- DMA data movers + descriptor table slaves (exact addresses expected by Altera A10 DMA controller)
add_connection pcie.dma_rd_master ram.s1
set_connection_parameter_value pcie.dma_rd_master/ram.s1 baseAddress 0x0
add_connection pcie.dma_rd_master pcie.rd_dts_slave
set_connection_parameter_value pcie.dma_rd_master/pcie.rd_dts_slave baseAddress 0x01000000
add_connection pcie.dma_rd_master pcie.wr_dts_slave
set_connection_parameter_value pcie.dma_rd_master/pcie.wr_dts_slave baseAddress 0x01002000
add_connection pcie.dma_wr_master ram.s2
set_connection_parameter_value pcie.dma_wr_master/ram.s2 baseAddress 0x0
add_connection pcie.rd_dcm_master pcie.txs
set_connection_parameter_value pcie.rd_dcm_master/pcie.txs baseAddress 0x0
add_connection pcie.wr_dcm_master pcie.txs
set_connection_parameter_value pcie.wr_dcm_master/pcie.txs baseAddress 0x0

# ---- FEC engine 256-bit master -> Staging RAM port s2
add_connection fec_ram_bridge.m0 ram.s2
set_connection_parameter_value fec_ram_bridge.m0/ram.s2 baseAddress 0x0

# ---- BAR4 -> Staging RAM port s1 (debug/inspection window)
add_connection pcie.rxm_bar4 ram.s1
set_connection_parameter_value pcie.rxm_bar4/ram.s1 baseAddress 0x0

# ---- BAR2 -> sysid @0x000, led_pio @0x010, stat_pio @0x020, fec_csr_bridge @0x100
foreach {s a} {sysid.control_slave 0x000 led_pio.s1 0x010 stat_pio.s1 0x020 fec_csr_bridge.s0 0x100} {
  add_connection pcie.rxm_bar2 $s
  set_connection_parameter_value pcie.rxm_bar2/$s baseAddress $a
}

# ---- Clock / Reset bridges so coreclk / app_nreset_status can be exported cleanly
add_instance coreclk_bridge altera_clock_bridge
set_instance_parameter_value coreclk_bridge EXPLICIT_CLOCK_RATE 250000000
add_connection pcie.coreclkout_hip coreclk_bridge.in_clk

add_instance nreset_bridge altera_reset_bridge
set_instance_parameter_value nreset_bridge ACTIVE_LOW_RESET 1
set_instance_parameter_value nreset_bridge SYNCHRONOUS_EDGES deassert
set_instance_parameter_value nreset_bridge USE_RESET_REQUEST 0
add_connection pcie.coreclkout_hip nreset_bridge.clk
add_connection pcie.app_nreset_status nreset_bridge.in_reset

# ============================================================================
# Dual-Channel 72-bit ECC DDR4-2133 HARQ EMIF Subsystem (Verified MS1768 Baseline)
# ============================================================================
# Single shared async global_reset_n feeding BOTH TOP and BOT EMIFs (Error 18090 rule)
add_instance shared_emif_rst altera_reset_bridge
set_instance_parameter_value shared_emif_rst ACTIVE_LOW_RESET 1
set_instance_parameter_value shared_emif_rst SYNCHRONOUS_EDGES none
set_instance_parameter_value shared_emif_rst USE_RESET_REQUEST 0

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

configure_ms1768_ddr4_2133_nodbg emif_top
configure_ms1768_ddr4_2133_nodbg emif_bot

# Shared global_reset_n connected to BOTH EMIFs (mandatory Quartus Error 18090 rule)
add_connection shared_emif_rst.out_reset emif_top.global_reset_reset_sink
add_connection shared_emif_rst.out_reset emif_bot.global_reset_reset_sink

# 250 MHz (coreclkout_hip) <-> 266.667 MHz (emif_usr_clk) 512-bit Avalon-MM CDC bridges
foreach {ch emif_inst} {ch0 emif_top ch1 emif_bot} {
  set cdc "harq_${ch}_bridge"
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

  add_connection pcie.coreclkout_hip    $cdc.s0_clk
  add_connection pcie.app_nreset_status $cdc.s0_reset
  add_connection "${emif_inst}.emif_usr_clk_clock_source"   "$cdc.m0_clk"
  add_connection "${emif_inst}.emif_usr_reset_reset_source" "$cdc.m0_reset"
  add_connection "$cdc.m0"                                  "${emif_inst}.ctrl_amm_avalon_slave_0"
  set_connection_parameter_value "$cdc.m0/${emif_inst}.ctrl_amm_avalon_slave_0" baseAddress {0x00000000}
}

# ---- Top-level exports
foreach {n t d i} {refclk clock end pcie.refclk \
                   npor conduit end pcie.npor \
                   hip_serial conduit end pcie.hip_serial \
                   hip_ctrl conduit end pcie.hip_ctrl \
                   hip_pipe conduit end pcie.hip_pipe \
                   hip_status conduit end pcie.hip_status \
                   currentspeed conduit end pcie.currentspeed \
                   coreclk clock start coreclk_bridge.out_clk \
                   app_nreset reset start nreset_bridge.out_reset \
                   led conduit end led_pio.external_connection \
                   stat conduit end stat_pio.external_connection \
                   fec_csr avalon start fec_csr_bridge.m0 \
                   fec_ram avalon end fec_ram_bridge.s0 \
                   emif_global_reset reset end shared_emif_rst.in_reset \
                   harq_ch0 avalon end harq_ch0_bridge.s0 \
                   harq_ch1 avalon end harq_ch1_bridge.s0 \
                   emif_top_pll_ref_clk clock end emif_top.pll_ref_clk_clock_sink \
                   emif_top_oct conduit end emif_top.oct_conduit_end \
                   emif_top_mem conduit end emif_top.mem_conduit_end \
                   emif_top_status conduit end emif_top.status_conduit_end \
                   emif_top_ecc_irq conduit end emif_top.ctrl_ecc_user_interrupt_conduit_end_0 \
                   emif_bot_pll_ref_clk clock end emif_bot.pll_ref_clk_clock_sink \
                   emif_bot_oct conduit end emif_bot.oct_conduit_end \
                   emif_bot_mem conduit end emif_bot.mem_conduit_end \
                   emif_bot_status conduit end emif_bot.status_conduit_end \
                   emif_bot_ecc_irq conduit end emif_bot.ctrl_ecc_user_interrupt_conduit_end_0} {
  add_interface $n $t $d
  set_interface_property $n EXPORT_OF $i
}

set err_cnt 0
foreach m [validate_system] {
  if {[string match Error* $m]} {
    puts "VALIDATE ERROR: $m"
    incr err_cnt
  } elseif {[string match Warning* $m]} {
    puts "VALIDATE WARN:  $m"
  }
}
save_system $SYS.qsys
if {$err_cnt > 0} {
  error "Platform Designer system validation failed with $err_cnt error(s)"
}
puts "Saved $SYS.qsys cleanly (DEVID=[format 0x%04X $DEVID], STAGING_BYTES=$STAGING_BYTES, Dual DDR4-2133 HARQ enabled)"
