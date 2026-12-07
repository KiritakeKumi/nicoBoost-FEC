// SPDX-License-Identifier: GPL-3.0-only
// Unified Parallel Encode + 4x Decode + Dual-Channel DDR4 HARQ Worker for fec_avmm_engine.
//
// Features:
//   - 1x Full 3GPP TS 38.212 Encode Chain Worker (`fec_ldpc_enc_worker`)
//   - NUM_DEC_CORES (default 4) Parallel Decode Workers (`fec_ldpc_dec_worker[0..3]`)
//     executing concurrently on independent CBs inside a batch!
//   - Live Dual-Channel DDR4-2133 HARQ Context Manager (`harq_ddr4_mgr`, 131,072 x 32 KiB = 4 GiB)
//     shared cleanly across all decode workers with a single 8-M20K 1024x256b capture RAM
//   - Strict per-`absolute_cb_id` HARQ hazard serialization (zero race when two descriptors
//     in the same batch target the same HARQ slot!)
//   - Fair round-robin 256-bit Staging RAM arbiter with 8-deep read-response owner FIFO
//     (and stale-response dropping across SOFT_RESET)
//   - Per-slot completion holding buffers with out-of-order drain back to fec_avmm_engine
`timescale 1ns/1ps

`include "fec_protocol.svh"

module fec_unified_worker #(
    parameter int RAM_ADDR_W    = 18,
    parameter int NUM_DEC_CORES = 4,
    parameter bit HAS_DDR4_HARQ = 1'b1
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    soft_reset,
    input  logic                    harq_scrub_req,

    // Job interface from fec_avmm_engine
    input  logic                    wrk_valid,
    output logic                    wrk_ready,
    input  logic [15:0]             wrk_job_idx,
    input  logic [63:0]             wrk_cookie,
    input  logic [7:0]              wrk_op_type,
    input  logic [7:0]              wrk_flags,
    input  logic [7:0]              wrk_bg,
    input  logic [15:0]             wrk_z,
    input  logic [7:0]              wrk_rv,
    input  logic [31:0]             wrk_e,
    input  logic [31:0]             wrk_ncb,
    input  logic [15:0]             wrk_n_filler,
    input  logic [7:0]              wrk_q_m,
    input  logic [7:0]              wrk_cb_mode,
    input  logic [15:0]             wrk_cb_index,
    input  logic [7:0]              wrk_crc_req,
    input  logic [15:0]             wrk_iter_limit,
    input  logic                    wrk_early_stop,
    input  logic [RAM_ADDR_W-1:0]   wrk_src_addr,
    input  logic [RAM_ADDR_W-1:0]   wrk_dst_addr,
    input  logic [31:0]             wrk_src_len,
    input  logic [31:0]             wrk_dst_len,
    input  logic [63:0]             wrk_abs_cb_id,
    input  logic [63:0]             wrk_harq_id,
    input  logic [255:0]            wrk_ext_words,

    // Completion response to fec_avmm_engine (valid/ready handshake for out-of-order drain)
    output logic                    wrk_done,
    input  logic                    wrk_done_ready,
    output logic [15:0]             wrk_done_job_idx,
    output logic [63:0]             wrk_done_cookie,
    output logic [7:0]              wrk_status,
    output logic [31:0]             wrk_output_len,
    output logic [7:0]              wrk_crc_result,
    output logic [15:0]             wrk_actual_iters,
    output logic [15:0]             wrk_err_code,
    output logic [127:0]            wrk_comp_meta,

    // Shared 256-bit Staging RAM Avalon-MM master (arbitrated across enc + 4 dec cores)
    output logic [RAM_ADDR_W-1:0]   wrk_ram_address,
    output logic                    wrk_ram_read,
    output logic                    wrk_ram_write,
    output logic [31:0]             wrk_ram_byteenable,
    output logic [255:0]            wrk_ram_writedata,
    input  logic                    wrk_ram_waitrequest,
    input  logic [255:0]            wrk_ram_readdata,
    input  logic                    wrk_ram_readdatavalid,

    // Channel 0 Avalon-MM Master (TOP DDR4-2133, 512-bit, 25-bit word address)
    output logic                    ch0_amm_read,
    output logic                    ch0_amm_write,
    output logic [24:0]             ch0_amm_address,
    output logic [6:0]              ch0_amm_burstcount,
    output logic [511:0]            ch0_amm_writedata,
    output logic [63:0]             ch0_amm_byteenable,
    input  logic                    ch0_amm_waitrequest,
    input  logic [511:0]            ch0_amm_readdata,
    input  logic                    ch0_amm_readdatavalid,

    // Channel 1 Avalon-MM Master (BOT DDR4-2133, 512-bit, 25-bit word address)
    output logic                    ch1_amm_read,
    output logic                    ch1_amm_write,
    output logic [24:0]             ch1_amm_address,
    output logic [6:0]              ch1_amm_burstcount,
    output logic [511:0]            ch1_amm_writedata,
    output logic [63:0]             ch1_amm_byteenable,
    input  logic                    ch1_amm_waitrequest,
    input  logic [511:0]            ch1_amm_readdata,
    input  logic                    ch1_amm_readdatavalid,

    // HARQ Telemetry -> BAR2 CSRs
    output logic                    harq_scrub_busy,
    output logic [31:0]             harq_rd_beats,
    output logic [31:0]             harq_wr_beats,
    output logic [31:0]             harq_ch0_rd_beats,
    output logic [31:0]             harq_ch1_rd_beats,
    output logic [31:0]             harq_ch0_wr_beats,
    output logic [31:0]             harq_ch1_wr_beats,
    output logic [31:0]             harq_fast_path_hits,
    output logic [31:0]             harq_combine_hits,
    output logic [31:0]             harq_isolation_clears
);

    localparam logic [15:0] ERR_UNSUPPORTED_OP = 16'h0021;
    localparam int P5_SLOT    = 1 + NUM_DEC_CORES; // 0 = enc, 1..NUM_DEC_CORES = dec, P5_SLOT = phase5
    localparam int NUM_SLOTS  = 2 + NUM_DEC_CORES;
    localparam int DEC_IDX_W  = (NUM_DEC_CORES > 1) ? $clog2(NUM_DEC_CORES) : 1;
    localparam int SLOT_IDX_W = $clog2(NUM_SLOTS);

    // =========================================================================
    // Per-Slot Tracking & Completion Holding Buffers
    // =========================================================================
    logic [NUM_SLOTS-1:0] slot_busy;
    logic [NUM_SLOTS-1:0] slot_comp_valid;
    logic [NUM_SLOTS-1:0] slot_has_harq;
    logic [16:0]          slot_cb_id    [0:NUM_SLOTS-1];
    logic [15:0]          slot_job_idx  [0:NUM_SLOTS-1];
    logic [63:0]          slot_cookie   [0:NUM_SLOTS-1];
    logic [7:0]           slot_status   [0:NUM_SLOTS-1];
    logic [31:0]          slot_out_len  [0:NUM_SLOTS-1];
    logic [7:0]           slot_crc_res  [0:NUM_SLOTS-1];
    logic [15:0]          slot_iters    [0:NUM_SLOTS-1];
    logic [15:0]          slot_err_code [0:NUM_SLOTS-1];
    logic [127:0]         p5_comp_meta_hold;
    logic [127:0]         p5_sub_comp_meta;

    // Unsupported op holding slot
    logic        unsup_valid;
    logic [15:0] unsup_job_idx;
    logic [63:0] unsup_cookie;

    // Sub-worker staging RAM ports (0 = enc, 1..NUM_DEC_CORES = dec)
    logic [RAM_ADDR_W-1:0] sub_ram_address       [0:NUM_SLOTS-1];
    logic [NUM_SLOTS-1:0]  sub_ram_read;
    logic [NUM_SLOTS-1:0]  sub_ram_write;
    logic [31:0]           sub_ram_byteenable    [0:NUM_SLOTS-1];
    logic [255:0]          sub_ram_writedata     [0:NUM_SLOTS-1];
    logic [NUM_SLOTS-1:0]  sub_ram_waitrequest;
    logic [255:0]          wrk_rdata_r;
    logic [NUM_SLOTS-1:0]  sub_rvalid_r;

    // Sub-worker control & completion pulses
    // 1-cycle registered launch stage (sub_valid_r + l_*) breaks u_fec|d_abs_cb_id ->
    // harq_cb_hazard -> cross-die dec_wrk[3]|wstate (-1.750 ns -> pure FF-to-FF!)
    logic [NUM_SLOTS-1:0]  sub_valid_r;
    logic [NUM_SLOTS-1:0]  sub_ready;
    logic [NUM_SLOTS-1:0]  sub_done;
    logic [7:0]            sub_status       [0:NUM_SLOTS-1];
    logic [31:0]           sub_output_len   [0:NUM_SLOTS-1];
    logic [7:0]            sub_crc_result   [0:NUM_SLOTS-1];
    logic [15:0]           sub_actual_iters [0:NUM_SLOTS-1];
    logic [15:0]           sub_err_code     [0:NUM_SLOTS-1];

    logic [7:0]            l_op_type;
    logic [7:0]            l_flags;
    logic [7:0]            l_bg;
    logic [15:0]           l_z;
    logic [7:0]            l_rv;
    logic [31:0]           l_e;
    logic [31:0]           l_ncb;
    logic [15:0]           l_n_filler;
    logic [7:0]            l_q_m;
    logic [7:0]            l_cb_mode;
    logic [15:0]           l_cb_index;
    logic [7:0]            l_crc_req;
    logic [15:0]           l_iter_limit;
    logic                  l_early_stop;
    logic [RAM_ADDR_W-1:0] l_src_addr;
    logic [RAM_ADDR_W-1:0] l_dst_addr;
    logic [31:0]           l_src_len;
    logic [31:0]           l_dst_len;
    logic [63:0]           l_abs_cb_id;
    logic [63:0]           l_harq_id;
    logic [255:0]          l_ext_words;

    // Decode HARQ per-core ports
    logic [NUM_DEC_CORES-1:0] dec_harq_req;
    logic [NUM_DEC_CORES-1:0] dec_harq_gnt;
    (* preserve *) logic [NUM_DEC_CORES-1:0] dec_harq_job_done_r;
    logic [NUM_DEC_CORES-1:0] dec_harq_job_valid;
    logic [1:0]               dec_harq_job_op        [0:NUM_DEC_CORES-1];
    logic [16:0]              dec_harq_cb_id         [0:NUM_DEC_CORES-1];
    logic [15:0]              dec_harq_id            [0:NUM_DEC_CORES-1];
    logic [15:0]              dec_harq_n_llrs        [0:NUM_DEC_CORES-1];
    logic [NUM_DEC_CORES-1:0] dec_harq_flags_comb_in;
    logic [NUM_DEC_CORES-1:0] dec_harq_flags_clr_ctx;
    logic [NUM_DEC_CORES-1:0] dec_harq_rd_ready;
    logic [NUM_DEC_CORES-1:0] dec_harq_wr_valid;
    logic [255:0]             dec_harq_wr_data       [0:NUM_DEC_CORES-1];
    logic [NUM_DEC_CORES-1:0] dec_harq_wr_last;
    logic [NUM_DEC_CORES-1:0] dec_cap_wr_en;
    logic [9:0]               dec_cap_wr_addr        [0:NUM_DEC_CORES-1];
    logic [255:0]             dec_cap_wr_data        [0:NUM_DEC_CORES-1];
    logic [9:0]               dec_cap_rd_addr        [0:NUM_DEC_CORES-1];

    // =========================================================================
    // 1x Encoder Worker (slot 0)
    // =========================================================================
    fec_ldpc_enc_worker #(
        .RAM_ADDR_W (RAM_ADDR_W)
    ) u_enc_wrk (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .soft_reset            (soft_reset),
        .wrk_valid             (sub_valid_r[0]),
        .wrk_ready             (sub_ready[0]),
        .wrk_op_type           (l_op_type),
        .wrk_flags             (l_flags),
        .wrk_bg                (l_bg),
        .wrk_z                 (l_z),
        .wrk_rv                (l_rv),
        .wrk_e                 (l_e),
        .wrk_ncb               (l_ncb),
        .wrk_n_filler          (l_n_filler),
        .wrk_q_m               (l_q_m),
        .wrk_cb_mode           (l_cb_mode),
        .wrk_cb_index          (l_cb_index),
        .wrk_crc_req           (l_crc_req),
        .wrk_iter_limit        (l_iter_limit),
        .wrk_early_stop        (l_early_stop),
        .wrk_src_addr          (l_src_addr),
        .wrk_dst_addr          (l_dst_addr),
        .wrk_src_len           (l_src_len),
        .wrk_dst_len           (l_dst_len),
        .wrk_abs_cb_id         (l_abs_cb_id),
        .wrk_harq_id           (l_harq_id),
        .wrk_ext_words         (l_ext_words),
        .wrk_done              (sub_done[0]),
        .wrk_status            (sub_status[0]),
        .wrk_output_len        (sub_output_len[0]),
        .wrk_crc_result        (sub_crc_result[0]),
        .wrk_actual_iters      (sub_actual_iters[0]),
        .wrk_err_code          (sub_err_code[0]),
        .wrk_ram_address       (sub_ram_address[0]),
        .wrk_ram_read          (sub_ram_read[0]),
        .wrk_ram_write         (sub_ram_write[0]),
        .wrk_ram_byteenable    (sub_ram_byteenable[0]),
        .wrk_ram_writedata     (sub_ram_writedata[0]),
        .wrk_ram_waitrequest   (sub_ram_waitrequest[0]),
        .wrk_ram_readdata      (wrk_rdata_r),
        .wrk_ram_readdatavalid (sub_rvalid_r[0])
    );

    // =========================================================================
    // Shared Dual-Channel DDR4 HARQ Manager + 8-M20K Combined-LLR Capture RAM
    // =========================================================================
    logic                 harq_gnt_active;
    logic [DEC_IDX_W-1:0] harq_gnt_core;
    logic [DEC_IDX_W-1:0] harq_rr_ptr;
    logic                 harq_scrub_pend;
    logic                 harq_scrub_active;

    logic                 mgr_job_valid;
    logic                 mgr_job_ready;
    logic [1:0]           mgr_job_op;
    logic [16:0]          mgr_cb_id;
    logic [15:0]          mgr_harq_id;
    logic [15:0]          mgr_n_llrs;
    logic                 mgr_flags_comb_in;
    logic                 mgr_flags_clr_ctx;
    logic                 mgr_job_done;
    logic                 mgr_job_err;
    logic                 mgr_slot_was_valid;
    logic                 mgr_rd_valid;
    logic                 mgr_rd_ready;
    logic [255:0]         mgr_rd_data;
    logic                 mgr_rd_last;
    logic                 mgr_wr_valid;
    logic                 mgr_wr_ready;
    logic [255:0]         mgr_wr_data;
    logic                 mgr_wr_last;

    // Single shared 1024x256b M20K capture RAM (8 M20Ks total across all 4 decode cores!)
    // Registered write-input + registered read-output isolate 4-core routing from M20K timing!
    (* ramstyle = "M20K, no_rw_check" *) logic [255:0] harq_cap_mem [0:1023];
    logic         cap_we_r;
    logic [9:0]   cap_waddr_r;
    logic [255:0] cap_wdata_r;
    logic [9:0]   cap_mem_raddr;
    logic [255:0] cap_mem_rdata;
    logic [255:0] cap_mem_rdata_r;

    assign cap_mem_raddr = dec_cap_rd_addr[harq_gnt_core];

    always_ff @(posedge clk) begin
        if (!rst_n || soft_reset) begin
            cap_we_r <= 1'b0;
        end else begin
            cap_we_r <= harq_gnt_active ? dec_cap_wr_en[harq_gnt_core] : 1'b0;
        end
        cap_waddr_r <= dec_cap_wr_addr[harq_gnt_core];
        cap_wdata_r <= dec_cap_wr_data[harq_gnt_core];

        if (cap_we_r) begin
            harq_cap_mem[cap_waddr_r] <= cap_wdata_r;
        end
        cap_mem_rdata   <= harq_cap_mem[cap_mem_raddr];
        cap_mem_rdata_r <= cap_mem_rdata;
    end

    // Reset harq_ddr4_mgr on hard reset OR if a soft_reset aborts an active HARQ transfer
    logic mgr_rst_r;
    always_ff @(posedge clk) begin
        mgr_rst_r <= (!rst_n) || (soft_reset && harq_gnt_active);
    end

    generate
        if (HAS_DDR4_HARQ) begin : gen_harq_mgr
            logic         mgr_ch0_read, mgr_ch0_write, mgr_ch0_waitrequest, mgr_ch0_readdatavalid;
            logic [24:0]  mgr_ch0_address;
            logic [6:0]   mgr_ch0_burstcount;
            logic [511:0] mgr_ch0_writedata, mgr_ch0_readdata;
            logic [63:0]  mgr_ch0_byteenable;

            logic         mgr_ch1_read, mgr_ch1_write, mgr_ch1_waitrequest, mgr_ch1_readdatavalid;
            logic [24:0]  mgr_ch1_address;
            logic [6:0]   mgr_ch1_burstcount;
            logic [511:0] mgr_ch1_writedata, mgr_ch1_readdata;
            logic [63:0]  mgr_ch1_byteenable;

            harq_ddr4_mgr #(
                .SLOT_ADDR_W (17),
                .TAG_W       (8),
                .STREAM_W    (256),
                .EMIF_W      (512),
                .EMIF_ADDR_W (25),
                .MAX_BURST   (64),
                .MAX_N_LLRS  (32768)
            ) u_harq_mgr (
                .clk                   (clk),
                .rst                   (mgr_rst_r),
                .job_valid             (mgr_job_valid),
                .job_ready             (mgr_job_ready),
                .job_op                (mgr_job_op),
                .absolute_cb_id        (mgr_cb_id),
                .harq_id               (mgr_harq_id),
                .n_llrs                (mgr_n_llrs),
                .flags_combine_in      (mgr_flags_comb_in),
                .flags_clear_ctx       (mgr_flags_clr_ctx),
                .job_done              (mgr_job_done),
                .job_err               (mgr_job_err),
                .slot_was_valid        (mgr_slot_was_valid),
                .scrub_busy            (harq_scrub_busy),
                .harq_rd_valid         (mgr_rd_valid),
                .harq_rd_ready         (mgr_rd_ready),
                .harq_rd_data          (mgr_rd_data),
                .harq_rd_last          (mgr_rd_last),
                .harq_wr_valid         (mgr_wr_valid),
                .harq_wr_ready         (mgr_wr_ready),
                .harq_wr_data          (mgr_wr_data),
                .harq_wr_last          (mgr_wr_last),
                .ch0_amm_read          (mgr_ch0_read),
                .ch0_amm_write         (mgr_ch0_write),
                .ch0_amm_address       (mgr_ch0_address),
                .ch0_amm_burstcount    (mgr_ch0_burstcount),
                .ch0_amm_writedata     (mgr_ch0_writedata),
                .ch0_amm_byteenable    (mgr_ch0_byteenable),
                .ch0_amm_waitrequest   (mgr_ch0_waitrequest),
                .ch0_amm_readdata      (mgr_ch0_readdata),
                .ch0_amm_readdatavalid (mgr_ch0_readdatavalid),
                .ch1_amm_read          (mgr_ch1_read),
                .ch1_amm_write         (mgr_ch1_write),
                .ch1_amm_address       (mgr_ch1_address),
                .ch1_amm_burstcount    (mgr_ch1_burstcount),
                .ch1_amm_writedata     (mgr_ch1_writedata),
                .ch1_amm_byteenable    (mgr_ch1_byteenable),
                .ch1_amm_waitrequest   (mgr_ch1_waitrequest),
                .ch1_amm_readdata      (mgr_ch1_readdata),
                .ch1_amm_readdatavalid (mgr_ch1_readdatavalid),
                .rd_beats              (harq_rd_beats),
                .wr_beats              (harq_wr_beats),
                .ch0_rd_beats          (harq_ch0_rd_beats),
                .ch1_rd_beats          (harq_ch1_rd_beats),
                .ch0_wr_beats          (harq_ch0_wr_beats),
                .ch1_wr_beats          (harq_ch1_wr_beats),
                .fast_path_hits        (harq_fast_path_hits),
                .combine_hits          (harq_combine_hits),
                .isolation_clears      (harq_isolation_clears)
            );

            // 3-stage cross-die EMIF pipeline for TOP ch0 + 2-stage for BOT ch1
            fec_avmm_emif_pipe3 #(.ADDR_W(25), .DATA_W(512), .BURST_W(7)) u_ch0_pipe (
                .clk             (clk),
                .rst_n           (rst_n),
                .s_read          (mgr_ch0_read),
                .s_write         (mgr_ch0_write),
                .s_address       (mgr_ch0_address),
                .s_burstcount    (mgr_ch0_burstcount),
                .s_writedata     (mgr_ch0_writedata),
                .s_byteenable    (mgr_ch0_byteenable),
                .s_waitrequest   (mgr_ch0_waitrequest),
                .s_readdata      (mgr_ch0_readdata),
                .s_readdatavalid (mgr_ch0_readdatavalid),
                .m_read          (ch0_amm_read),
                .m_write         (ch0_amm_write),
                .m_address       (ch0_amm_address),
                .m_burstcount    (ch0_amm_burstcount),
                .m_writedata     (ch0_amm_writedata),
                .m_byteenable    (ch0_amm_byteenable),
                .m_waitrequest   (ch0_amm_waitrequest),
                .m_readdata      (ch0_amm_readdata),
                .m_readdatavalid (ch0_amm_readdatavalid)
            );

            fec_avmm_emif_pipe2 #(.ADDR_W(25), .DATA_W(512), .BURST_W(7)) u_ch1_pipe (
                .clk             (clk),
                .rst_n           (rst_n),
                .s_read          (mgr_ch1_read),
                .s_write         (mgr_ch1_write),
                .s_address       (mgr_ch1_address),
                .s_burstcount    (mgr_ch1_burstcount),
                .s_writedata     (mgr_ch1_writedata),
                .s_byteenable    (mgr_ch1_byteenable),
                .s_waitrequest   (mgr_ch1_waitrequest),
                .s_readdata      (mgr_ch1_readdata),
                .s_readdatavalid (mgr_ch1_readdatavalid),
                .m_read          (ch1_amm_read),
                .m_write         (ch1_amm_write),
                .m_address       (ch1_amm_address),
                .m_burstcount    (ch1_amm_burstcount),
                .m_writedata     (ch1_amm_writedata),
                .m_byteenable    (ch1_amm_byteenable),
                .m_waitrequest   (ch1_amm_waitrequest),
                .m_readdata      (ch1_amm_readdata),
                .m_readdatavalid (ch1_amm_readdatavalid)
            );
        end else begin : gen_no_harq_mgr
            assign mgr_job_ready         = 1'b1;
            assign mgr_job_done          = 1'b0;
            assign mgr_job_err           = 1'b0;
            assign mgr_slot_was_valid    = 1'b0;
            assign harq_scrub_busy       = 1'b0;
            assign mgr_rd_valid          = 1'b0;
            assign mgr_rd_data           = 256'd0;
            assign mgr_rd_last           = 1'b0;
            assign mgr_wr_ready          = 1'b1;
            assign ch0_amm_read          = 1'b0;
            assign ch0_amm_write         = 1'b0;
            assign ch0_amm_address       = 25'd0;
            assign ch0_amm_burstcount    = 7'd0;
            assign ch0_amm_writedata     = 512'd0;
            assign ch0_amm_byteenable    = 64'd0;
            assign ch1_amm_read          = 1'b0;
            assign ch1_amm_write         = 1'b0;
            assign ch1_amm_address       = 25'd0;
            assign ch1_amm_burstcount    = 7'd0;
            assign ch1_amm_writedata     = 512'd0;
            assign ch1_amm_byteenable    = 64'd0;
            assign harq_rd_beats         = 32'd0;
            assign harq_wr_beats         = 32'd0;
            assign harq_ch0_rd_beats     = 32'd0;
            assign harq_ch1_rd_beats     = 32'd0;
            assign harq_ch0_wr_beats     = 32'd0;
            assign harq_ch1_wr_beats     = 32'd0;
            assign harq_fast_path_hits   = 32'd0;
            assign harq_combine_hits     = 32'd0;
            assign harq_isolation_clears = 32'd0;
        end
    endgenerate

    // HARQ Manager Mux + 0-bubble AXI-Stream Skid Buffers (breaks 4-core <-> u_harq_mgr routing!)
    logic         harq_scrub_launch;
    logic         wr_skid_s_valid;
    logic         wr_skid_s_ready;
    logic [255:0] wr_skid_s_data;
    logic         wr_skid_s_last;
    logic         rd_skid_m_valid;
    logic         rd_skid_m_ready;
    logic [255:0] rd_skid_m_data;
    logic         rd_skid_m_last;

    assign harq_scrub_launch = HAS_DDR4_HARQ && !harq_gnt_active && !harq_scrub_active &&
                               harq_scrub_pend && mgr_job_ready;

    always_comb begin
        for (int k = 0; k < NUM_DEC_CORES; k++) begin
            dec_harq_gnt[k] = harq_gnt_active && (harq_gnt_core == k[DEC_IDX_W-1:0]);
        end

        if (harq_scrub_launch) begin
            mgr_job_valid     = 1'b1;
            mgr_job_op        = 2'd3; // OP_SCRUB_ALL
            mgr_cb_id         = 17'd0;
            mgr_harq_id       = 16'd0;
            mgr_n_llrs        = 16'd0;
            mgr_flags_comb_in = 1'b0;
            mgr_flags_clr_ctx = 1'b0;
            rd_skid_m_ready   = 1'b0;
            wr_skid_s_valid   = 1'b0;
            wr_skid_s_data    = 256'd0;
            wr_skid_s_last    = 1'b0;
        end else if (harq_gnt_active) begin
            mgr_job_valid     = dec_harq_job_valid[harq_gnt_core];
            mgr_job_op        = dec_harq_job_op[harq_gnt_core];
            mgr_cb_id         = dec_harq_cb_id[harq_gnt_core];
            mgr_harq_id       = dec_harq_id[harq_gnt_core];
            mgr_n_llrs        = dec_harq_n_llrs[harq_gnt_core];
            mgr_flags_comb_in = dec_harq_flags_comb_in[harq_gnt_core];
            mgr_flags_clr_ctx = dec_harq_flags_clr_ctx[harq_gnt_core];
            rd_skid_m_ready   = dec_harq_rd_ready[harq_gnt_core];
            wr_skid_s_valid   = dec_harq_wr_valid[harq_gnt_core];
            wr_skid_s_data    = dec_harq_wr_data[harq_gnt_core];
            wr_skid_s_last    = dec_harq_wr_last[harq_gnt_core];
        end else begin
            mgr_job_valid     = 1'b0;
            mgr_job_op        = 2'd0;
            mgr_cb_id         = 17'd0;
            mgr_harq_id       = 16'd0;
            mgr_n_llrs        = 16'd0;
            mgr_flags_comb_in = 1'b0;
            mgr_flags_clr_ctx = 1'b0;
            rd_skid_m_ready   = 1'b0;
            wr_skid_s_valid   = 1'b0;
            wr_skid_s_data    = 256'd0;
            wr_skid_s_last    = 1'b0;
        end
    end

    fec_axis_skid #(.DATA_W(256)) u_harq_wr_skid (
        .clk        (clk),
        .rst_n      (rst_n),
        .soft_reset (soft_reset || mgr_rst_r),
        .s_valid    (wr_skid_s_valid),
        .s_ready    (wr_skid_s_ready),
        .s_data     (wr_skid_s_data),
        .s_last     (wr_skid_s_last),
        .m_valid    (mgr_wr_valid),
        .m_ready    (mgr_wr_ready),
        .m_data     (mgr_wr_data),
        .m_last     (mgr_wr_last)
    );

    fec_axis_skid #(.DATA_W(256)) u_harq_rd_skid (
        .clk        (clk),
        .rst_n      (rst_n),
        .soft_reset (soft_reset || mgr_rst_r),
        .s_valid    (mgr_rd_valid),
        .s_ready    (mgr_rd_ready),
        .s_data     (mgr_rd_data),
        .s_last     (mgr_rd_last),
        .m_valid    (rd_skid_m_valid),
        .m_ready    (rd_skid_m_ready),
        .m_data     (rd_skid_m_data),
        .m_last     (rd_skid_m_last)
    );

    // =========================================================================
    // NUM_DEC_CORES Parallel Decoder Workers (slots 1..NUM_DEC_CORES)
    // =========================================================================
    generate
        for (genvar gk = 0; gk < NUM_DEC_CORES; gk++) begin : gen_dec_wrk
            fec_ldpc_dec_worker #(
                .RAM_ADDR_W    (RAM_ADDR_W),
                .HAS_DDR4_HARQ (HAS_DDR4_HARQ)
            ) u_dec_wrk (
                .clk                   (clk),
                .rst_n                 (rst_n),
                .soft_reset            (soft_reset),
                .wrk_valid             (sub_valid_r[1 + gk]),
                .wrk_ready             (sub_ready[1 + gk]),
                .wrk_op_type           (l_op_type),
                .wrk_flags             (l_flags),
                .wrk_bg                (l_bg),
                .wrk_z                 (l_z),
                .wrk_rv                (l_rv),
                .wrk_e                 (l_e),
                .wrk_ncb               (l_ncb),
                .wrk_n_filler          (l_n_filler),
                .wrk_q_m               (l_q_m),
                .wrk_cb_mode           (l_cb_mode),
                .wrk_cb_index          (l_cb_index),
                .wrk_crc_req           (l_crc_req),
                .wrk_iter_limit        (l_iter_limit),
                .wrk_early_stop        (l_early_stop),
                .wrk_src_addr          (l_src_addr),
                .wrk_dst_addr          (l_dst_addr),
                .wrk_src_len           (l_src_len),
                .wrk_dst_len           (l_dst_len),
                .wrk_abs_cb_id         (l_abs_cb_id),
                .wrk_harq_id           (l_harq_id),
                .wrk_done              (sub_done[1 + gk]),
                .wrk_status            (sub_status[1 + gk]),
                .wrk_output_len        (sub_output_len[1 + gk]),
                .wrk_crc_result        (sub_crc_result[1 + gk]),
                .wrk_actual_iters      (sub_actual_iters[1 + gk]),
                .wrk_err_code          (sub_err_code[1 + gk]),
                .wrk_ram_address       (sub_ram_address[1 + gk]),
                .wrk_ram_read          (sub_ram_read[1 + gk]),
                .wrk_ram_write         (sub_ram_write[1 + gk]),
                .wrk_ram_byteenable    (sub_ram_byteenable[1 + gk]),
                .wrk_ram_writedata     (sub_ram_writedata[1 + gk]),
                .wrk_ram_waitrequest   (sub_ram_waitrequest[1 + gk]),
                .wrk_ram_readdata      (wrk_rdata_r),
                .wrk_ram_readdatavalid (sub_rvalid_r[1 + gk]),
                .harq_req              (dec_harq_req[gk]),
                .harq_gnt              (dec_harq_gnt[gk]),
                .harq_job_valid        (dec_harq_job_valid[gk]),
                .harq_job_ready        (dec_harq_gnt[gk] ? mgr_job_ready : 1'b0),
                .harq_job_op           (dec_harq_job_op[gk]),
                .harq_cb_id            (dec_harq_cb_id[gk]),
                .harq_id               (dec_harq_id[gk]),
                .harq_n_llrs           (dec_harq_n_llrs[gk]),
                .harq_flags_comb_in    (dec_harq_flags_comb_in[gk]),
                .harq_flags_clr_ctx    (dec_harq_flags_clr_ctx[gk]),
                .harq_job_done         (dec_harq_job_done_r[gk]),
                .harq_job_err          (dec_harq_gnt[gk] ? mgr_job_err        : 1'b0),
                .harq_slot_was_valid   (dec_harq_gnt[gk] ? mgr_slot_was_valid : 1'b0),
                .harq_rd_valid         (dec_harq_gnt[gk] ? rd_skid_m_valid    : 1'b0),
                .harq_rd_ready         (dec_harq_rd_ready[gk]),
                .harq_rd_data          (rd_skid_m_data),
                .harq_rd_last          (dec_harq_gnt[gk] ? rd_skid_m_last     : 1'b0),
                .harq_wr_valid         (dec_harq_wr_valid[gk]),
                .harq_wr_ready         (dec_harq_gnt[gk] ? wr_skid_s_ready    : 1'b0),
                .harq_wr_data          (dec_harq_wr_data[gk]),
                .harq_wr_last          (dec_harq_wr_last[gk]),
                .cap_wr_en             (dec_cap_wr_en[gk]),
                .cap_wr_addr           (dec_cap_wr_addr[gk]),
                .cap_wr_data           (dec_cap_wr_data[gk]),
                .cap_rd_addr           (dec_cap_rd_addr[gk]),
                .cap_rd_data           (cap_mem_rdata_r)
            );
        end
    endgenerate

    // =========================================================================
    // Phase 5 Upper-PHY Worker (slot P5_SLOT: Precoder, Equalizer, Demapper, DMRS CE)
    // =========================================================================
    fec_phase5_worker #(
        .RAM_ADDR_W (RAM_ADDR_W)
    ) u_phase5_wrk (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .soft_reset            (soft_reset),
        .wrk_valid             (sub_valid_r[P5_SLOT]),
        .wrk_ready             (sub_ready[P5_SLOT]),
        .wrk_op_type           (l_op_type),
        .wrk_flags             (l_flags),
        .wrk_bg                (l_bg),
        .wrk_z                 (l_z),
        .wrk_e                 (l_e),
        .wrk_q_m               (l_q_m),
        .wrk_cb_mode           (l_cb_mode),
        .wrk_src_addr          (l_src_addr),
        .wrk_dst_addr          (l_dst_addr),
        .wrk_src_len           (l_src_len),
        .wrk_dst_len           (l_dst_len),
        .wrk_ext_words         (l_ext_words),
        .wrk_done              (sub_done[P5_SLOT]),
        .wrk_status            (sub_status[P5_SLOT]),
        .wrk_output_len        (sub_output_len[P5_SLOT]),
        .wrk_crc_result        (sub_crc_result[P5_SLOT]),
        .wrk_actual_iters      (sub_actual_iters[P5_SLOT]),
        .wrk_err_code          (sub_err_code[P5_SLOT]),
        .wrk_comp_meta         (p5_sub_comp_meta),
        .wrk_ram_address       (sub_ram_address[P5_SLOT]),
        .wrk_ram_read          (sub_ram_read[P5_SLOT]),
        .wrk_ram_write         (sub_ram_write[P5_SLOT]),
        .wrk_ram_byteenable    (sub_ram_byteenable[P5_SLOT]),
        .wrk_ram_writedata     (sub_ram_writedata[P5_SLOT]),
        .wrk_ram_waitrequest   (sub_ram_waitrequest[P5_SLOT]),
        .wrk_ram_readdata      (wrk_rdata_r),
        .wrk_ram_readdatavalid (sub_rvalid_r[P5_SLOT])
    );

    // =========================================================================
    // Dispatch Logic (Encode -> slot 0, Decode -> first free dec[0..3] with HARQ hazard check)
    // =========================================================================
    logic                 have_free_dec;
    logic [DEC_IDX_W-1:0] free_dec_idx;
    logic                 harq_cb_hazard;

    always_comb begin
        have_free_dec  = 1'b0;
        free_dec_idx   = '0;
        harq_cb_hazard = 1'b0;

        for (int k = 0; k < NUM_DEC_CORES; k++) begin
            if (!have_free_dec && !slot_busy[1 + k] && sub_ready[1 + k]) begin
                have_free_dec = 1'b1;
                free_dec_idx  = k[DEC_IDX_W-1:0];
            end
            // Serialize any two active HARQ decode jobs targeting the same absolute_cb_id
            if ((wrk_flags[1:0] != 2'b00) && slot_busy[1 + k] && slot_has_harq[1 + k] &&
                (slot_cb_id[1 + k] == wrk_abs_cb_id[16:0])) begin
                harq_cb_hazard = 1'b1;
            end
        end

        wrk_ready = 1'b0;
        if (!soft_reset && !(|sub_valid_r)) begin
            if (wrk_op_type == `FEC_OP_LDPC_ENCODE) begin
                wrk_ready = !slot_busy[0] && sub_ready[0];
            end else if (wrk_op_type == `FEC_OP_LDPC_DECODE) begin
                wrk_ready = have_free_dec && !harq_cb_hazard && !harq_scrub_active;
            end else if ((wrk_op_type == `FEC_OP_PDSCH_PRECODE) ||
                         (wrk_op_type == `FEC_OP_PUSCH_RX_FE)) begin
                wrk_ready = !slot_busy[P5_SLOT] && sub_ready[P5_SLOT];
            end else begin
                wrk_ready = !unsup_valid;
            end
        end
    end

    // =========================================================================
    // Out-of-Order Completion Drainer (slots + unsup -> fec_avmm_engine)
    // =========================================================================
    logic                  comp_sel_valid;
    logic                  comp_sel_unsup;
    logic [SLOT_IDX_W-1:0] comp_sel_slot;

    always_comb begin
        comp_sel_valid   = 1'b0;
        comp_sel_unsup   = 1'b0;
        comp_sel_slot    = '0;
        wrk_done         = 1'b0;
        wrk_done_job_idx = 16'd0;
        wrk_done_cookie  = 64'd0;
        wrk_status       = `FEC_STATUS_OK;
        wrk_output_len   = 32'd0;
        wrk_crc_result   = 8'd0;
        wrk_actual_iters = 16'd0;
        wrk_err_code     = 16'd0;
        wrk_comp_meta    = 128'd0;

        if (unsup_valid) begin
            comp_sel_valid   = 1'b1;
            comp_sel_unsup   = 1'b1;
            wrk_done         = 1'b1;
            wrk_done_job_idx = unsup_job_idx;
            wrk_done_cookie  = unsup_cookie;
            wrk_status       = `FEC_STATUS_UNSUPPORTED;
            wrk_err_code     = ERR_UNSUPPORTED_OP;
        end else begin
            for (int s = 0; s < NUM_SLOTS; s++) begin
                if (!comp_sel_valid && slot_comp_valid[s]) begin
                    comp_sel_valid   = 1'b1;
                    comp_sel_slot    = s[SLOT_IDX_W-1:0];
                    wrk_done         = 1'b1;
                    wrk_done_job_idx = slot_job_idx[s];
                    wrk_done_cookie  = slot_cookie[s];
                    wrk_status       = slot_status[s];
                    wrk_output_len   = slot_out_len[s];
                    wrk_crc_result   = slot_crc_res[s];
                    wrk_actual_iters = slot_iters[s];
                    wrk_err_code     = slot_err_code[s];
                    wrk_comp_meta    = (s == P5_SLOT) ? p5_comp_meta_hold : 128'd0;
                end
            end
        end
    end

    // =========================================================================
    // Per-Slot Registered Avalon-MM Command Skids -> 5-Way RR Arbiter -> Output Skid
    // (0 combinational path between any two workers or into fec_avmm_engine!)
    // =========================================================================
    logic [RAM_ADDR_W-1:0] skid_ram_address     [0:NUM_SLOTS-1];
    logic [NUM_SLOTS-1:0]  skid_ram_read;
    logic [NUM_SLOTS-1:0]  skid_ram_write;
    logic [31:0]           skid_ram_byteenable  [0:NUM_SLOTS-1];
    logic [255:0]          skid_ram_writedata   [0:NUM_SLOTS-1];
    logic [NUM_SLOTS-1:0]  skid_ram_waitrequest;

    generate
        for (genvar gs = 0; gs < NUM_SLOTS; gs++) begin : gen_slot_ram_skid
            logic _skid_unused_burst, _skid_unused_is_wrk, _skid_unused_stale;
            fec_avmm_cmd_skid #(
                .ADDR_W            (RAM_ADDR_W),
                .DATA_W            (256),
                .BURST_W           (1),
                .HARD_FLUSH_ON_RST (1'b1)
            ) u_slot_skid (
                .clk           (clk),
                .rst_n         (rst_n),
                .soft_reset    (soft_reset),
                .s_address     (sub_ram_address[gs]),
                .s_read        (sub_ram_read[gs]),
                .s_write       (sub_ram_write[gs]),
                .s_byteenable  (sub_ram_byteenable[gs]),
                .s_writedata   (sub_ram_writedata[gs]),
                .s_burstcount  (1'b1),
                .s_is_wrk      (1'b0),
                .s_waitrequest (sub_ram_waitrequest[gs]),
                .m_address     (skid_ram_address[gs]),
                .m_read        (skid_ram_read[gs]),
                .m_write       (skid_ram_write[gs]),
                .m_byteenable  (skid_ram_byteenable[gs]),
                .m_writedata   (skid_ram_writedata[gs]),
                .m_burstcount  (_skid_unused_burst),
                .m_is_wrk      (_skid_unused_is_wrk),
                .m_stale       (_skid_unused_stale),
                .m_waitrequest (skid_ram_waitrequest[gs])
            );
            wire _skid_u = &{1'b0, _skid_unused_burst, _skid_unused_is_wrk, _skid_unused_stale};
        end
    endgenerate

    logic [SLOT_IDX_W-1:0] ram_rr_ptr;
    logic                  ram_gnt_valid;
    logic [SLOT_IDX_W-1:0] ram_gnt_slot;

    logic [RAM_ADDR_W-1:0] arb_out_address;
    logic                  arb_out_read;
    logic                  arb_out_write;
    logic [31:0]           arb_out_byteenable;
    logic [255:0]          arb_out_writedata;
    logic                  arb_out_waitrequest;

    logic [SLOT_IDX_W-1:0] rsp_owner_fifo [0:15];
    logic [3:0]            rsp_wptr, rsp_rptr;
    logic [4:0]            rsp_cnt;

    always_comb begin
        logic [NUM_SLOTS-1:0] req_vec;
        ram_gnt_valid = 1'b0;
        ram_gnt_slot  = '0;

        for (int s = 0; s < NUM_SLOTS; s++) begin
            // Gate reads if read-response owner FIFO has >= 12 pending
            req_vec[s] = skid_ram_write[s] || (skid_ram_read[s] && (rsp_cnt < 5'd12));
        end

        for (int off = 0; off < NUM_SLOTS; off++) begin
            int idx;
            idx = (int'(ram_rr_ptr) + off) % NUM_SLOTS;
            if (!ram_gnt_valid && req_vec[idx]) begin
                ram_gnt_valid = 1'b1;
                ram_gnt_slot  = idx[SLOT_IDX_W-1:0];
            end
        end

        arb_out_address    = skid_ram_address[ram_gnt_slot];
        arb_out_read       = !soft_reset && ram_gnt_valid && skid_ram_read[ram_gnt_slot];
        arb_out_write      = !soft_reset && ram_gnt_valid && skid_ram_write[ram_gnt_slot];
        arb_out_byteenable = skid_ram_byteenable[ram_gnt_slot];
        arb_out_writedata  = skid_ram_writedata[ram_gnt_slot];

        for (int s = 0; s < NUM_SLOTS; s++) begin
            skid_ram_waitrequest[s] = (!soft_reset && ram_gnt_valid && (ram_gnt_slot == s[SLOT_IDX_W-1:0]) && req_vec[s])
                                      ? arb_out_waitrequest : 1'b1;
        end
    end

    logic _out_skid_burst, _out_skid_is_wrk, _out_skid_stale;
    fec_avmm_cmd_skid #(
        .ADDR_W            (RAM_ADDR_W),
        .DATA_W            (256),
        .BURST_W           (1),
        .HARD_FLUSH_ON_RST (1'b1)
    ) u_wrk_ram_out_skid (
        .clk           (clk),
        .rst_n         (rst_n),
        .soft_reset    (soft_reset),
        .s_address     (arb_out_address),
        .s_read        (arb_out_read),
        .s_write       (arb_out_write),
        .s_byteenable  (arb_out_byteenable),
        .s_writedata   (arb_out_writedata),
        .s_burstcount  (1'b1),
        .s_is_wrk      (1'b0),
        .s_waitrequest (arb_out_waitrequest),
        .m_address     (wrk_ram_address),
        .m_read        (wrk_ram_read),
        .m_write       (wrk_ram_write),
        .m_byteenable  (wrk_ram_byteenable),
        .m_writedata   (wrk_ram_writedata),
        .m_burstcount  (_out_skid_burst),
        .m_is_wrk      (_out_skid_is_wrk),
        .m_stale       (_out_skid_stale),
        .m_waitrequest (wrk_ram_waitrequest)
    );
    wire _out_skid_u = &{1'b0, _out_skid_burst, _out_skid_is_wrk, _out_skid_stale};

    // Reset-free registered job payload capture (pure FF-to-FF fanout to sub-workers)
    always_ff @(posedge clk) begin
        if (wrk_valid && wrk_ready) begin
            l_op_type    <= wrk_op_type;
            l_flags      <= wrk_flags;
            l_bg         <= wrk_bg;
            l_z          <= wrk_z;
            l_rv         <= wrk_rv;
            l_e          <= wrk_e;
            l_ncb        <= wrk_ncb;
            l_n_filler   <= wrk_n_filler;
            l_q_m        <= wrk_q_m;
            l_cb_mode    <= wrk_cb_mode;
            l_cb_index   <= wrk_cb_index;
            l_crc_req    <= wrk_crc_req;
            l_iter_limit <= wrk_iter_limit;
            l_early_stop <= wrk_early_stop;
            l_src_addr   <= wrk_src_addr;
            l_dst_addr   <= wrk_dst_addr;
            l_src_len    <= wrk_src_len;
            l_dst_len    <= wrk_dst_len;
            l_abs_cb_id  <= wrk_abs_cb_id;
            l_harq_id    <= wrk_harq_id;
            l_ext_words  <= wrk_ext_words;
        end
    end

    // =========================================================================
    // Sequential Control (Slot Tables, HARQ Arbiter, Read-Response Owner FIFO)
    // =========================================================================
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            sub_valid_r       <= '0;
            slot_busy         <= '0;
            slot_comp_valid   <= '0;
            slot_has_harq     <= '0;
            unsup_valid       <= 1'b0;
            unsup_job_idx     <= 16'd0;
            unsup_cookie      <= 64'd0;
            ram_rr_ptr        <= '0;
            rsp_wptr          <= 4'd0;
            rsp_rptr          <= 4'd0;
            rsp_cnt           <= 5'd0;
            sub_rvalid_r        <= '0;
            dec_harq_job_done_r <= '0;
            harq_gnt_active     <= 1'b0;
            harq_gnt_core     <= '0;
            harq_rr_ptr       <= '0;
            harq_scrub_pend   <= 1'b0;
            harq_scrub_active <= 1'b0;
            p5_comp_meta_hold <= 128'd0;
            for (int s = 0; s < NUM_SLOTS; s++) begin
                slot_cb_id[s]    <= 17'd0;
                slot_job_idx[s]  <= 16'd0;
                slot_cookie[s]   <= 64'd0;
                slot_status[s]   <= `FEC_STATUS_OK;
                slot_out_len[s]  <= 32'd0;
                slot_crc_res[s]  <= 8'd0;
                slot_iters[s]    <= 16'd0;
                slot_err_code[s] <= 16'd0;
            end
        end else begin
            logic rd_push, rd_pop;

            // 1-cycle registered per-core HARQ job_done pulse (breaks u_harq_mgr -> 4x u_dec_wrk fanout)
            for (int k = 0; k < NUM_DEC_CORES; k++) begin
                dec_harq_job_done_r[k] <= !soft_reset && dec_harq_gnt[k] && mgr_job_done;
            end

            // 1-cycle registered staging RAM read return fanout to all 5 worker slots
            wrk_rdata_r <= wrk_ram_readdata;
            for (int s = 0; s < NUM_SLOTS; s++) begin
                sub_rvalid_r[s] <= !soft_reset && wrk_ram_readdatavalid && (rsp_cnt != 5'd0) &&
                                   (rsp_owner_fifo[rsp_rptr] == s[SLOT_IDX_W-1:0]);
            end

            // Track staging RAM read-response owner FIFO
            rd_push = arb_out_read && !arb_out_waitrequest && !soft_reset;
            rd_pop  = wrk_ram_readdatavalid && (rsp_cnt != 5'd0);

            if (rd_push) begin
                rsp_owner_fifo[rsp_wptr] <= ram_gnt_slot;
                rsp_wptr                 <= rsp_wptr + 4'd1;
            end
            if (rd_pop) begin
                rsp_rptr <= rsp_rptr + 4'd1;
            end
            rsp_cnt <= rsp_cnt + {4'd0, rd_push} - {4'd0, rd_pop};

            if (ram_gnt_valid && !arb_out_waitrequest) begin
                ram_rr_ptr <= (int'(ram_gnt_slot) + 1 == NUM_SLOTS) ? '0 : (ram_gnt_slot + 1'b1);
            end

            // CSR-triggered HARQ scrub request
            if (harq_scrub_req && HAS_DDR4_HARQ) begin
                harq_scrub_pend <= 1'b1;
            end
            if (harq_scrub_launch) begin
                harq_scrub_pend   <= 1'b0;
                harq_scrub_active <= 1'b1;
            end else if (harq_scrub_active && mgr_job_done) begin
                harq_scrub_active <= 1'b0;
            end

            if (soft_reset) begin
                sub_valid_r     <= '0;
                slot_busy       <= '0;
                slot_comp_valid <= '0;
                slot_has_harq   <= '0;
                unsup_valid     <= 1'b0;
                harq_gnt_active <= 1'b0;
                // fec_avmm_engine drops all pre-reset read responses via arb_rsp_stale,
                // and wrk_can_req is gated off during wrk_soft_reset -> cleanly reset FIFO!
                rsp_wptr        <= 4'd0;
                rsp_rptr        <= 4'd0;
                rsp_cnt         <= 5'd0;
            end else begin
                // HARQ arbiter (round-robin across dec_harq_req[0..NUM_DEC_CORES-1])
                if (harq_gnt_active) begin
                    if (!dec_harq_req[harq_gnt_core]) begin
                        harq_gnt_active <= 1'b0;
                    end
                end else if (!harq_scrub_launch && !harq_scrub_active && !harq_scrub_pend) begin
                    logic found_h;
                    found_h = 1'b0;
                    for (int off = 0; off < NUM_DEC_CORES; off++) begin
                        int k;
                        k = (int'(harq_rr_ptr) + off) % NUM_DEC_CORES;
                        if (!found_h && dec_harq_req[k]) begin
                            found_h         = 1'b1;
                            harq_gnt_active <= 1'b1;
                            harq_gnt_core   <= k[DEC_IDX_W-1:0];
                            harq_rr_ptr     <= ((k + 1) % NUM_DEC_CORES);
                        end
                    end
                end

                // Clear registered sub_valid_r once target sub-worker accepts
                for (int s = 0; s < NUM_SLOTS; s++) begin
                    if (sub_valid_r[s] && sub_ready[s]) begin
                        sub_valid_r[s] <= 1'b0;
                    end
                end

                // Dispatch new job into slot (1-cycle registered launch stage!)
                if (wrk_valid && wrk_ready) begin
                    if (wrk_op_type == `FEC_OP_LDPC_ENCODE) begin
                        sub_valid_r[0]   <= 1'b1;
                        slot_busy[0]     <= 1'b1;
                        slot_has_harq[0] <= 1'b0;
                        slot_job_idx[0]  <= wrk_job_idx;
                        slot_cookie[0]   <= wrk_cookie;
                    end else if (wrk_op_type == `FEC_OP_LDPC_DECODE) begin
                        int ds;
                        ds = 1 + int'(free_dec_idx);
                        sub_valid_r[ds]   <= 1'b1;
                        slot_busy[ds]     <= 1'b1;
                        slot_has_harq[ds] <= (wrk_flags[1:0] != 2'b00);
                        slot_cb_id[ds]    <= wrk_abs_cb_id[16:0];
                        slot_job_idx[ds]  <= wrk_job_idx;
                        slot_cookie[ds]   <= wrk_cookie;
                    end else if ((wrk_op_type == `FEC_OP_PDSCH_PRECODE) ||
                                 (wrk_op_type == `FEC_OP_PUSCH_RX_FE)) begin
                        sub_valid_r[P5_SLOT]   <= 1'b1;
                        slot_busy[P5_SLOT]     <= 1'b1;
                        slot_has_harq[P5_SLOT] <= 1'b0;
                        slot_job_idx[P5_SLOT]  <= wrk_job_idx;
                        slot_cookie[P5_SLOT]   <= wrk_cookie;
                    end else begin
                        unsup_valid   <= 1'b1;
                        unsup_job_idx <= wrk_job_idx;
                        unsup_cookie  <= wrk_cookie;
                    end
                end

                // Capture sub-worker completion pulses
                for (int s = 0; s < NUM_SLOTS; s++) begin
                    if (sub_done[s]) begin
                        slot_comp_valid[s] <= 1'b1;
                        slot_status[s]     <= sub_status[s];
                        slot_out_len[s]    <= sub_output_len[s];
                        slot_crc_res[s]    <= sub_crc_result[s];
                        slot_iters[s]      <= sub_actual_iters[s];
                        slot_err_code[s]   <= sub_err_code[s];
                    end
                end
                if (sub_done[P5_SLOT]) begin
                    p5_comp_meta_hold <= p5_sub_comp_meta;
                end

                // Drain selected completion to fec_avmm_engine
                if (wrk_done && wrk_done_ready) begin
                    if (comp_sel_unsup) begin
                        unsup_valid <= 1'b0;
                    end else begin
                        slot_comp_valid[comp_sel_slot] <= 1'b0;
                        slot_busy[comp_sel_slot]       <= 1'b0;
                        slot_has_harq[comp_sel_slot]   <= 1'b0;
                    end
                end
            end
        end
    end

endmodule
