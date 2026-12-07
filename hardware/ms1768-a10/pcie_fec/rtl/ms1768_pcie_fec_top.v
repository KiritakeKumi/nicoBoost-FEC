// SPDX-License-Identifier: GPL-3.0-only
// MS1768 (Catapult v3 "Longs Peak") Arria 10 PCIe#1 + 4x Parallel FEC + Dual-Channel DDR4-2133 HARQ Top.
//
// Preserves all verified M1 PCIe#1 & Dual DDR4-2133 pinouts & rules:
//   - PCIe#1: edge-connector lanes 1-8, refclk clk_pcie1 (AN29/AN28), PERST# AW16
//   - Gen3 x8 cap (negotiates Gen3 x4 on Qualcomm SC8280XP), 256-bit @ 250 MHz, 48-bit TXS
//   - Dual 72-bit ECC DDR4-2133 EMIFs (--nodebug, shared power-on global_reset_n):
//       * TOP channel (ch0, even absolute_cb_id): refclk clk_y4 (J3/K3, 266.667 MHz)
//       * BOT channel (ch1, odd  absolute_cb_id): refclk clk_y3 (AG5/AG6, 266.667 MHz)
//   - BAR0: Arria 10 HIP internal Read/Write DMA descriptor controller
//   - BAR2: 0x000 SysID, 0x010 LED PIO, 0x020 PCIe+DDR4 Status PIO, 0x100..0x1FF FEC+HARQ CSRs
//   - BAR4: 256 KiB dual-port 256-bit staging RAM debug window (shared with DMA & FEC engine)
module ms1768_pcie_fec_top #(
    parameter integer STAGING_BYTES = 262144,
    parameter integer RAM_ADDR_W    = 18,
    parameter integer NUM_DEC_CORES = 4
) (
    input  wire        clk_u59,
    input  wire        clk_pcie1,
    input  wire        pcie1_perstn,
    input  wire [7:0]  pcie1_rx,
    output wire [7:0]  pcie1_tx,

    // Dual-Channel DDR4-2133 TOP (clk_y4 = J3/K3)
    input  wire        clk_y4,
    input  wire        emif_top_oct_oct_rzqin,
    output wire [0:0]  emif_top_mem_mem_ck,
    output wire [0:0]  emif_top_mem_mem_ck_n,
    output wire [16:0] emif_top_mem_mem_a,
    output wire [0:0]  emif_top_mem_mem_act_n,
    output wire [1:0]  emif_top_mem_mem_ba,
    output wire [0:0]  emif_top_mem_mem_bg,
    output wire [0:0]  emif_top_mem_mem_cke,
    output wire [0:0]  emif_top_mem_mem_cs_n,
    output wire [0:0]  emif_top_mem_mem_odt,
    output wire [0:0]  emif_top_mem_mem_reset_n,
    output wire [0:0]  emif_top_mem_mem_par,
    input  wire [0:0]  emif_top_mem_mem_alert_n,
    inout  wire [8:0]  emif_top_mem_mem_dqs,
    inout  wire [8:0]  emif_top_mem_mem_dqs_n,
    inout  wire [71:0] emif_top_mem_mem_dq,
    inout  wire [8:0]  emif_top_mem_mem_dbi_n,

    // Dual-Channel DDR4-2133 BOT (clk_y3 = AG5/AG6)
    input  wire        clk_y3,
    input  wire        emif_bot_oct_oct_rzqin,
    output wire [0:0]  emif_bot_mem_mem_ck,
    output wire [0:0]  emif_bot_mem_mem_ck_n,
    output wire [16:0] emif_bot_mem_mem_a,
    output wire [0:0]  emif_bot_mem_mem_act_n,
    output wire [1:0]  emif_bot_mem_mem_ba,
    output wire [0:0]  emif_bot_mem_mem_bg,
    output wire [0:0]  emif_bot_mem_mem_cke,
    output wire [0:0]  emif_bot_mem_mem_cs_n,
    output wire [0:0]  emif_bot_mem_mem_odt,
    output wire [0:0]  emif_bot_mem_mem_reset_n,
    output wire [0:0]  emif_bot_mem_mem_par,
    input  wire [0:0]  emif_bot_mem_mem_alert_n,
    inout  wire [8:0]  emif_bot_mem_mem_dqs,
    inout  wire [8:0]  emif_bot_mem_mem_dqs_n,
    inout  wire [71:0] emif_bot_mem_mem_dq,
    inout  wire [8:0]  emif_bot_mem_mem_dbi_n,

    output wire [8:0]  leds
);
    // Free-running 100 MHz heartbeat on leds[8]
    reg [26:0] hb = 27'd0;
    always @(posedge clk_u59) hb <= hb + 27'd1;
    assign leds[8] = hb[26];

    // Single shared power-on reset (~10.5 ms on 100 MHz clk_u59) feeding BOTH EMIFs
    // (Mandatory Quartus Error 18090 rule: never gate separately per EMIF!)
    reg [20:0] por_cnt = 21'd0;
    wire       emif_global_reset_n = por_cnt[20];
    always @(posedge clk_u59) begin
        if (!por_cnt[20]) por_cnt <= por_cnt + 21'd1;
    end

    wire        coreclk;
    wire        app_nreset;
    wire [7:0]  led_pio;
    wire [4:0]  ltssm;
    wire        dlup;
    wire [1:0]  speed;
    wire [3:0]  lane_act;
    wire        coreclk_alive;
    wire        fec_busy;
    wire        fec_err;

    // Raw DDR4 EMIF status & ECC interrupts -> 2-FF synchronized into coreclk (250 MHz)
    wire ddr4_top_cal_ok_raw;
    wire ddr4_top_cal_fail_raw;
    wire ddr4_top_ecc_irq_raw;
    wire ddr4_bot_cal_ok_raw;
    wire ddr4_bot_cal_fail_raw;
    wire ddr4_bot_ecc_irq_raw;

    (* preserve *) reg [5:0] ddr4_stat_s1 = 6'd0;
    (* preserve *) reg [5:0] ddr4_stat_s2 = 6'd0;
    always @(posedge coreclk) begin
        ddr4_stat_s1 <= {ddr4_bot_ecc_irq_raw, ddr4_top_ecc_irq_raw,
                         ddr4_bot_cal_fail_raw, ddr4_bot_cal_ok_raw,
                         ddr4_top_cal_fail_raw, ddr4_top_cal_ok_raw};
        ddr4_stat_s2 <= ddr4_stat_s1;
    end

    wire ddr4_top_cal_ok   = ddr4_stat_s2[0];
    wire ddr4_top_cal_fail = ddr4_stat_s2[1];
    wire ddr4_bot_cal_ok   = ddr4_stat_s2[2];
    wire ddr4_bot_cal_fail = ddr4_stat_s2[3];
    wire ddr4_top_ecc_irq  = ddr4_stat_s2[4];
    wire ddr4_bot_ecc_irq  = ddr4_stat_s2[5];

    // BAR2+0x20 status PIO:
    //   [4:0]   LTSSM
    //   [9:8]   currentspeed (1=Gen1, 2=Gen2, 3=Gen3)
    //   [15:12] lane_act (1/2/4/8)
    //   [16]    dlup
    //   [17]    fec_busy
    //   [18]    fec_err
    //   [23:20] port (1)
    //   [27:24] {ddr4_bot_cal_fail, ddr4_bot_cal_ok, ddr4_top_cal_fail, ddr4_top_cal_ok}
    //   [31:28] magic nibble 0x5 (Phase 5: 4x Decode + Dual DDR4 HARQ + Upper-PHY 5A/5B + 256 KiB RAM)
    wire [31:0] stat = {
        4'h5,
        ddr4_bot_cal_fail, ddr4_bot_cal_ok, ddr4_top_cal_fail, ddr4_top_cal_ok,
        4'd1, 1'b0, fec_err, fec_busy, dlup,
        lane_act, 2'd0, speed, 3'd0, ltssm
    };

    // BAR2 32-bit Avalon-MM CSR bus
    wire                  fec_csr_waitrequest;
    wire [31:0]           fec_csr_readdata;
    wire                  fec_csr_readdatavalid;
    wire [0:0]            fec_csr_burstcount;
    wire [31:0]           fec_csr_writedata;
    wire [7:0]            fec_csr_address;
    wire                  fec_csr_write;
    wire                  fec_csr_read;
    wire [3:0]            fec_csr_byteenable;
    wire                  fec_csr_debugaccess;

    // 256-bit Avalon-MM Staging RAM bus
    wire                  fec_ram_waitrequest;
    wire [255:0]          fec_ram_readdata;
    wire                  fec_ram_readdatavalid;
    wire                  fec_ram_burstcount;
    wire [255:0]          fec_ram_writedata;
    wire [RAM_ADDR_W-1:0] fec_ram_address;
    wire                  fec_ram_write;
    wire                  fec_ram_read;
    wire [31:0]           fec_ram_byteenable;

    // Dual-Channel 512-bit DDR4 HARQ Avalon-MM masters (250 MHz -> CDC bridges -> DDR4-2133 EMIFs)
    wire         ch0_amm_read;
    wire         ch0_amm_write;
    wire [24:0]  ch0_amm_address;
    wire [6:0]   ch0_amm_burstcount;
    wire [511:0] ch0_amm_writedata;
    wire [63:0]  ch0_amm_byteenable;
    wire         ch0_amm_waitrequest;
    wire [511:0] ch0_amm_readdata;
    wire         ch0_amm_readdatavalid;

    wire         ch1_amm_read;
    wire         ch1_amm_write;
    wire [24:0]  ch1_amm_address;
    wire [6:0]   ch1_amm_burstcount;
    wire [511:0] ch1_amm_writedata;
    wire [63:0]  ch1_amm_byteenable;
    wire         ch1_amm_waitrequest;
    wire [511:0] ch1_amm_readdata;
    wire         ch1_amm_readdatavalid;

    // Platform Designer PCIe + DMA + Staging RAM + Dual DDR4-2133 EMIF subsystem
    pcie_sys_a u_sys (
        .coreclk_clk                               (coreclk),
        .app_nreset_reset_n                        (app_nreset),
        .led_export                                (led_pio),
        .stat_export                               (stat),
        .refclk_clk                                (clk_pcie1),
        .npor_npor                                 (1'b1),
        .npor_pin_perst                            (pcie1_perstn),
        .hip_ctrl_test_in                          (32'd0),
        .hip_ctrl_simu_mode_pipe                   (1'b0),
        .hip_status_dlup                           (dlup),
        .hip_status_lane_act                       (lane_act),
        .hip_status_ltssmstate                     (ltssm),
        .currentspeed_currentspeed                 (speed),
        .hip_serial_rx_in0                         (pcie1_rx[0]),
        .hip_serial_rx_in1                         (pcie1_rx[1]),
        .hip_serial_rx_in2                         (pcie1_rx[2]),
        .hip_serial_rx_in3                         (pcie1_rx[3]),
        .hip_serial_rx_in4                         (pcie1_rx[4]),
        .hip_serial_rx_in5                         (pcie1_rx[5]),
        .hip_serial_rx_in6                         (pcie1_rx[6]),
        .hip_serial_rx_in7                         (pcie1_rx[7]),
        .hip_serial_tx_out0                        (pcie1_tx[0]),
        .hip_serial_tx_out1                        (pcie1_tx[1]),
        .hip_serial_tx_out2                        (pcie1_tx[2]),
        .hip_serial_tx_out3                        (pcie1_tx[3]),
        .hip_serial_tx_out4                        (pcie1_tx[4]),
        .hip_serial_tx_out5                        (pcie1_tx[5]),
        .hip_serial_tx_out6                        (pcie1_tx[6]),
        .hip_serial_tx_out7                        (pcie1_tx[7]),
        // BAR2 0x100..0x1FF -> FEC engine CSR slave
        .fec_csr_waitrequest                       (fec_csr_waitrequest),
        .fec_csr_readdata                          (fec_csr_readdata),
        .fec_csr_readdatavalid                     (fec_csr_readdatavalid),
        .fec_csr_burstcount                        (fec_csr_burstcount),
        .fec_csr_writedata                         (fec_csr_writedata),
        .fec_csr_address                           (fec_csr_address),
        .fec_csr_write                             (fec_csr_write),
        .fec_csr_read                              (fec_csr_read),
        .fec_csr_byteenable                        (fec_csr_byteenable),
        .fec_csr_debugaccess                       (fec_csr_debugaccess),
        // FEC engine 256-bit master -> Staging RAM port s2
        .fec_ram_waitrequest                       (fec_ram_waitrequest),
        .fec_ram_readdata                          (fec_ram_readdata),
        .fec_ram_readdatavalid                     (fec_ram_readdatavalid),
        .fec_ram_burstcount                        (fec_ram_burstcount),
        .fec_ram_writedata                         (fec_ram_writedata),
        .fec_ram_address                           (fec_ram_address),
        .fec_ram_write                             (fec_ram_write),
        .fec_ram_read                              (fec_ram_read),
        .fec_ram_byteenable                        (fec_ram_byteenable),
        .fec_ram_debugaccess                       (1'b0),
        // Shared EMIF power-on reset (Error 18090 compliant)
        .emif_global_reset_reset_n                 (emif_global_reset_n),
        // Dual-Channel 512-bit HARQ DDR4 bridges (byte-addressed: word_addr << 6)
        .harq_ch0_waitrequest                      (ch0_amm_waitrequest),
        .harq_ch0_readdata                         (ch0_amm_readdata),
        .harq_ch0_readdatavalid                    (ch0_amm_readdatavalid),
        .harq_ch0_burstcount                       (ch0_amm_burstcount),
        .harq_ch0_writedata                        (ch0_amm_writedata),
        .harq_ch0_address                          ({ch0_amm_address, 6'd0}),
        .harq_ch0_write                            (ch0_amm_write),
        .harq_ch0_read                             (ch0_amm_read),
        .harq_ch0_byteenable                       (ch0_amm_byteenable),
        .harq_ch0_debugaccess                      (1'b0),
        .harq_ch1_waitrequest                      (ch1_amm_waitrequest),
        .harq_ch1_readdata                         (ch1_amm_readdata),
        .harq_ch1_readdatavalid                    (ch1_amm_readdatavalid),
        .harq_ch1_burstcount                       (ch1_amm_burstcount),
        .harq_ch1_writedata                        (ch1_amm_writedata),
        .harq_ch1_address                          ({ch1_amm_address, 6'd0}),
        .harq_ch1_write                            (ch1_amm_write),
        .harq_ch1_read                             (ch1_amm_read),
        .harq_ch1_byteenable                       (ch1_amm_byteenable),
        .harq_ch1_debugaccess                      (1'b0),
        // Physical DDR4 TOP pins & status
        .emif_top_pll_ref_clk_clk                  (clk_y4),
        .emif_top_oct_oct_rzqin                    (emif_top_oct_oct_rzqin),
        .emif_top_mem_mem_ck                       (emif_top_mem_mem_ck),
        .emif_top_mem_mem_ck_n                     (emif_top_mem_mem_ck_n),
        .emif_top_mem_mem_a                        (emif_top_mem_mem_a),
        .emif_top_mem_mem_act_n                    (emif_top_mem_mem_act_n),
        .emif_top_mem_mem_ba                       (emif_top_mem_mem_ba),
        .emif_top_mem_mem_bg                       (emif_top_mem_mem_bg),
        .emif_top_mem_mem_cke                      (emif_top_mem_mem_cke),
        .emif_top_mem_mem_cs_n                     (emif_top_mem_mem_cs_n),
        .emif_top_mem_mem_odt                      (emif_top_mem_mem_odt),
        .emif_top_mem_mem_reset_n                  (emif_top_mem_mem_reset_n),
        .emif_top_mem_mem_par                      (emif_top_mem_mem_par),
        .emif_top_mem_mem_alert_n                  (emif_top_mem_mem_alert_n),
        .emif_top_mem_mem_dqs                      (emif_top_mem_mem_dqs),
        .emif_top_mem_mem_dqs_n                    (emif_top_mem_mem_dqs_n),
        .emif_top_mem_mem_dq                       (emif_top_mem_mem_dq),
        .emif_top_mem_mem_dbi_n                    (emif_top_mem_mem_dbi_n),
        .emif_top_status_local_cal_success         (ddr4_top_cal_ok_raw),
        .emif_top_status_local_cal_fail            (ddr4_top_cal_fail_raw),
        .emif_top_ecc_irq_ctrl_ecc_user_interrupt  (ddr4_top_ecc_irq_raw),
        // Physical DDR4 BOT pins & status
        .emif_bot_pll_ref_clk_clk                  (clk_y3),
        .emif_bot_oct_oct_rzqin                    (emif_bot_oct_oct_rzqin),
        .emif_bot_mem_mem_ck                       (emif_bot_mem_mem_ck),
        .emif_bot_mem_mem_ck_n                     (emif_bot_mem_mem_ck_n),
        .emif_bot_mem_mem_a                        (emif_bot_mem_mem_a),
        .emif_bot_mem_mem_act_n                    (emif_bot_mem_mem_act_n),
        .emif_bot_mem_mem_ba                       (emif_bot_mem_mem_ba),
        .emif_bot_mem_mem_bg                       (emif_bot_mem_mem_bg),
        .emif_bot_mem_mem_cke                      (emif_bot_mem_mem_cke),
        .emif_bot_mem_mem_cs_n                     (emif_bot_mem_mem_cs_n),
        .emif_bot_mem_mem_odt                      (emif_bot_mem_mem_odt),
        .emif_bot_mem_mem_reset_n                  (emif_bot_mem_mem_reset_n),
        .emif_bot_mem_mem_par                      (emif_bot_mem_mem_par),
        .emif_bot_mem_mem_alert_n                  (emif_bot_mem_mem_alert_n),
        .emif_bot_mem_mem_dqs                      (emif_bot_mem_mem_dqs),
        .emif_bot_mem_mem_dqs_n                    (emif_bot_mem_mem_dqs_n),
        .emif_bot_mem_mem_dq                       (emif_bot_mem_mem_dq),
        .emif_bot_mem_mem_dbi_n                    (emif_bot_mem_mem_dbi_n),
        .emif_bot_status_local_cal_success         (ddr4_bot_cal_ok_raw),
        .emif_bot_status_local_cal_fail            (ddr4_bot_cal_fail_raw),
        .emif_bot_ecc_irq_ctrl_ecc_user_interrupt  (ddr4_bot_ecc_irq_raw)
    );

    // Engine <-> Unified Worker wires
    wire                  wrk_soft_reset;
    wire                  harq_scrub_req;
    wire                  wrk_valid;
    wire                  wrk_ready;
    wire [15:0]           wrk_job_idx;
    wire [63:0]           wrk_cookie;
    wire [7:0]            wrk_op_type;
    wire [7:0]            wrk_flags;
    wire [7:0]            wrk_bg;
    wire [15:0]           wrk_z;
    wire [7:0]            wrk_rv;
    wire [31:0]           wrk_e;
    wire [31:0]           wrk_ncb;
    wire [15:0]           wrk_n_filler;
    wire [7:0]            wrk_q_m;
    wire [7:0]            wrk_cb_mode;
    wire [15:0]           wrk_cb_index;
    wire [7:0]            wrk_crc_req;
    wire [15:0]           wrk_iter_limit;
    wire                  wrk_early_stop;
    wire [RAM_ADDR_W-1:0] wrk_src_addr;
    wire [RAM_ADDR_W-1:0] wrk_dst_addr;
    wire [31:0]           wrk_src_len;
    wire [31:0]           wrk_dst_len;
    wire [63:0]           wrk_abs_cb_id;
    wire [63:0]           wrk_harq_id;
    wire [255:0]          wrk_ext_words;
    wire                  wrk_done;
    wire                  wrk_done_ready;
    wire [15:0]           wrk_done_job_idx;
    wire [63:0]           wrk_done_cookie;
    wire [7:0]            wrk_status;
    wire [31:0]           wrk_output_len;
    wire [7:0]            wrk_crc_result;
    wire [15:0]           wrk_actual_iters;
    wire [15:0]           wrk_err_code;
    wire [127:0]          wrk_comp_meta;
    wire [RAM_ADDR_W-1:0] wrk_ram_address;
    wire                  wrk_ram_read;
    wire                  wrk_ram_write;
    wire [31:0]           wrk_ram_byteenable;
    wire [255:0]          wrk_ram_writedata;
    wire                  wrk_ram_waitrequest;
    wire [255:0]          wrk_ram_readdata;
    wire                  wrk_ram_readdatavalid;

    // HARQ telemetry wires
    wire                  harq_scrub_busy;
    wire [31:0]           harq_rd_beats;
    wire [31:0]           harq_wr_beats;
    wire [31:0]           harq_ch0_rd_beats;
    wire [31:0]           harq_ch1_rd_beats;
    wire [31:0]           harq_ch0_wr_beats;
    wire [31:0]           harq_ch1_wr_beats;
    wire [31:0]           harq_fast_path_hits;
    wire [31:0]           harq_combine_hits;
    wire [31:0]           harq_isolation_clears;

    // DMA-first batched FEC + Upper-PHY Phase 5 engine with 4x parallel decode + dual DDR4 HARQ
    fec_avmm_engine #(
        .STAGING_BYTES   (STAGING_BYTES),
        .RAM_ADDR_W      (RAM_ADDR_W),
        .MAX_BATCH       (256),
        .HAS_EXT_WORKER  (1'b1),
        .HAS_EXT_DECODER (1'b1),
        .HAS_DDR4_HARQ   (1'b1),
        .HAS_PHASE5A     (1'b1),
        .HAS_PHASE5B     (1'b1),
        .NUM_DEC_CORES   (NUM_DEC_CORES)
    ) u_fec (
        .clk                   (coreclk),
        .rst_n                 (app_nreset),
        .csr_address           (fec_csr_address),
        .csr_read              (fec_csr_read),
        .csr_write             (fec_csr_write),
        .csr_byteenable        (fec_csr_byteenable),
        .csr_writedata         (fec_csr_writedata),
        .csr_readdata          (fec_csr_readdata),
        .csr_readdatavalid     (fec_csr_readdatavalid),
        .csr_waitrequest       (fec_csr_waitrequest),
        .ram_address           (fec_ram_address),
        .ram_read              (fec_ram_read),
        .ram_write             (fec_ram_write),
        .ram_byteenable        (fec_ram_byteenable),
        .ram_writedata         (fec_ram_writedata),
        .ram_burstcount        (fec_ram_burstcount),
        .ram_waitrequest       (fec_ram_waitrequest),
        .ram_readdata          (fec_ram_readdata),
        .ram_readdatavalid     (fec_ram_readdatavalid),
        .wrk_soft_reset        (wrk_soft_reset),
        .harq_scrub_req        (harq_scrub_req),
        .wrk_valid             (wrk_valid),
        .wrk_ready             (wrk_ready),
        .wrk_job_idx           (wrk_job_idx),
        .wrk_cookie            (wrk_cookie),
        .wrk_op_type           (wrk_op_type),
        .wrk_flags             (wrk_flags),
        .wrk_bg                (wrk_bg),
        .wrk_z                 (wrk_z),
        .wrk_rv                (wrk_rv),
        .wrk_e                 (wrk_e),
        .wrk_ncb               (wrk_ncb),
        .wrk_n_filler          (wrk_n_filler),
        .wrk_q_m               (wrk_q_m),
        .wrk_cb_mode           (wrk_cb_mode),
        .wrk_cb_index          (wrk_cb_index),
        .wrk_crc_req           (wrk_crc_req),
        .wrk_iter_limit        (wrk_iter_limit),
        .wrk_early_stop        (wrk_early_stop),
        .wrk_src_addr          (wrk_src_addr),
        .wrk_dst_addr          (wrk_dst_addr),
        .wrk_src_len           (wrk_src_len),
        .wrk_dst_len           (wrk_dst_len),
        .wrk_abs_cb_id         (wrk_abs_cb_id),
        .wrk_harq_id           (wrk_harq_id),
        .wrk_ext_words         (wrk_ext_words),
        .wrk_done              (wrk_done),
        .wrk_done_ready        (wrk_done_ready),
        .wrk_done_job_idx      (wrk_done_job_idx),
        .wrk_done_cookie       (wrk_done_cookie),
        .wrk_status            (wrk_status),
        .wrk_output_len        (wrk_output_len),
        .wrk_crc_result        (wrk_crc_result),
        .wrk_actual_iters      (wrk_actual_iters),
        .wrk_err_code          (wrk_err_code),
        .wrk_comp_meta         (wrk_comp_meta),
        .wrk_ram_address       (wrk_ram_address),
        .wrk_ram_read          (wrk_ram_read),
        .wrk_ram_write         (wrk_ram_write),
        .wrk_ram_byteenable    (wrk_ram_byteenable),
        .wrk_ram_writedata     (wrk_ram_writedata),
        .wrk_ram_waitrequest   (wrk_ram_waitrequest),
        .wrk_ram_readdata      (wrk_ram_readdata),
        .wrk_ram_readdatavalid (wrk_ram_readdatavalid),
        .ddr4_top_cal_ok       (ddr4_top_cal_ok),
        .ddr4_top_cal_fail     (ddr4_top_cal_fail),
        .ddr4_bot_cal_ok       (ddr4_bot_cal_ok),
        .ddr4_bot_cal_fail     (ddr4_bot_cal_fail),
        .ddr4_top_ecc_irq      (ddr4_top_ecc_irq),
        .ddr4_bot_ecc_irq      (ddr4_bot_ecc_irq),
        .harq_scrub_busy       (harq_scrub_busy),
        .harq_combine_hits     (harq_combine_hits),
        .harq_fast_path_hits   (harq_fast_path_hits),
        .harq_ch0_rd_beats     (harq_ch0_rd_beats),
        .harq_ch1_rd_beats     (harq_ch1_rd_beats),
        .harq_ch0_wr_beats     (harq_ch0_wr_beats),
        .harq_ch1_wr_beats     (harq_ch1_wr_beats),
        .harq_isolation_clears (harq_isolation_clears),
        .fec_busy              (fec_busy),
        .fec_err               (fec_err)
    );

    // Unified 1x Encode + 4x Parallel Decode + Dual-Channel DDR4 HARQ Worker
    fec_unified_worker #(
        .RAM_ADDR_W    (RAM_ADDR_W),
        .NUM_DEC_CORES (NUM_DEC_CORES),
        .HAS_DDR4_HARQ (1'b1)
    ) u_wrk (
        .clk                   (coreclk),
        .rst_n                 (app_nreset),
        .soft_reset            (wrk_soft_reset),
        .harq_scrub_req        (harq_scrub_req),
        .wrk_valid             (wrk_valid),
        .wrk_ready             (wrk_ready),
        .wrk_job_idx           (wrk_job_idx),
        .wrk_cookie            (wrk_cookie),
        .wrk_op_type           (wrk_op_type),
        .wrk_flags             (wrk_flags),
        .wrk_bg                (wrk_bg),
        .wrk_z                 (wrk_z),
        .wrk_rv                (wrk_rv),
        .wrk_e                 (wrk_e),
        .wrk_ncb               (wrk_ncb),
        .wrk_n_filler          (wrk_n_filler),
        .wrk_q_m               (wrk_q_m),
        .wrk_cb_mode           (wrk_cb_mode),
        .wrk_cb_index          (wrk_cb_index),
        .wrk_crc_req           (wrk_crc_req),
        .wrk_iter_limit        (wrk_iter_limit),
        .wrk_early_stop        (wrk_early_stop),
        .wrk_src_addr          (wrk_src_addr),
        .wrk_dst_addr          (wrk_dst_addr),
        .wrk_src_len           (wrk_src_len),
        .wrk_dst_len           (wrk_dst_len),
        .wrk_abs_cb_id         (wrk_abs_cb_id),
        .wrk_harq_id           (wrk_harq_id),
        .wrk_ext_words         (wrk_ext_words),
        .wrk_done              (wrk_done),
        .wrk_done_ready        (wrk_done_ready),
        .wrk_done_job_idx      (wrk_done_job_idx),
        .wrk_done_cookie       (wrk_done_cookie),
        .wrk_status            (wrk_status),
        .wrk_output_len        (wrk_output_len),
        .wrk_crc_result        (wrk_crc_result),
        .wrk_actual_iters      (wrk_actual_iters),
        .wrk_err_code          (wrk_err_code),
        .wrk_comp_meta         (wrk_comp_meta),
        .wrk_ram_address       (wrk_ram_address),
        .wrk_ram_read          (wrk_ram_read),
        .wrk_ram_write         (wrk_ram_write),
        .wrk_ram_byteenable    (wrk_ram_byteenable),
        .wrk_ram_writedata     (wrk_ram_writedata),
        .wrk_ram_waitrequest   (wrk_ram_waitrequest),
        .wrk_ram_readdata      (wrk_ram_readdata),
        .wrk_ram_readdatavalid (wrk_ram_readdatavalid),
        .ch0_amm_read          (ch0_amm_read),
        .ch0_amm_write         (ch0_amm_write),
        .ch0_amm_address       (ch0_amm_address),
        .ch0_amm_burstcount    (ch0_amm_burstcount),
        .ch0_amm_writedata     (ch0_amm_writedata),
        .ch0_amm_byteenable    (ch0_amm_byteenable),
        .ch0_amm_waitrequest   (ch0_amm_waitrequest),
        .ch0_amm_readdata      (ch0_amm_readdata),
        .ch0_amm_readdatavalid (ch0_amm_readdatavalid),
        .ch1_amm_read          (ch1_amm_read),
        .ch1_amm_write         (ch1_amm_write),
        .ch1_amm_address       (ch1_amm_address),
        .ch1_amm_burstcount    (ch1_amm_burstcount),
        .ch1_amm_writedata     (ch1_amm_writedata),
        .ch1_amm_byteenable    (ch1_amm_byteenable),
        .ch1_amm_waitrequest   (ch1_amm_waitrequest),
        .ch1_amm_readdata      (ch1_amm_readdata),
        .ch1_amm_readdatavalid (ch1_amm_readdatavalid),
        .harq_scrub_busy       (harq_scrub_busy),
        .harq_rd_beats         (harq_rd_beats),
        .harq_wr_beats         (harq_wr_beats),
        .harq_ch0_rd_beats     (harq_ch0_rd_beats),
        .harq_ch1_rd_beats     (harq_ch1_rd_beats),
        .harq_ch0_wr_beats     (harq_ch0_wr_beats),
        .harq_ch1_wr_beats     (harq_ch1_wr_beats),
        .harq_fast_path_hits   (harq_fast_path_hits),
        .harq_combine_hits     (harq_combine_hits),
        .harq_isolation_clears (harq_isolation_clears)
    );

    // Host-independent JTAG PCIe diagnostics (ISSP instance "PCIE")
    wire [127:0] probe;
    pcie_diag #(.PORT(4'd1)) u_diag (
        .clk100       (clk_u59),
        .coreclk      (coreclk),
        .perst_n      (pcie1_perstn),
        .ltssm        (ltssm),
        .dlup         (dlup),
        .currentspeed (speed),
        .lane_act     (lane_act),
        .app_nreset   (app_nreset),
        .probe        (probe)
    );
    assign coreclk_alive = probe[22];

    issp_pcie u_issp (.probe(probe));

    // LEDs[7:0]: when link up, show host LED PIO (or {fec_err, fec_busy, ddr4_bot_ok, ddr4_top_ok, 4'd0})
    assign leds[7:0] = dlup ? (|led_pio ? led_pio : {fec_err, fec_busy, ddr4_bot_cal_ok, ddr4_top_cal_ok, 4'd0})
                            : {pcie1_perstn, coreclk_alive, dlup, ltssm};
endmodule
