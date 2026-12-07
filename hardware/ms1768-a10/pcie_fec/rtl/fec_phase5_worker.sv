// SPDX-License-Identifier: GPL-3.0-only
// Phase 5 Upper-PHY Hardware Worker (Plan A: 5A + 5B) for fec_unified_worker (256-bit @ 250 MHz).
//
// Executes:
//   - OP_PDSCH_PRECODE (3):
//       1-2 layer x 1-4 port ci8_t -> cbf16_t complex precoder (`nr_pdsch_precoder`, 32 DSPs).
//       Runs 1 pass per port into a continuous 32-bit->256-bit packer for bit-exact port-planar
//       output across ANY nof_re (including non-multiples of 8) with 0 extra M20Ks.
//   - OP_PUSCH_RX_FE (4) + FEC_FLAG_UL_BYPASS_EQ (0x08):
//       Standalone Max-Log-MAP QPSK/16/64/256QAM soft demapper + TS 38.211 Gold descrambler
//       (`nr_qam_demapper`, 23 DSPs) + 3-way FP24 SINR telemetry accumulator (0 DSPs).
//       Input: nof_re x 8B ({fp32 nvar, cbf16_t sym}). Output: nof_re * q_m int8 LLRs.
//       Completion bytes 28..35: {uint32 sinr_valid_cnt, fp32 sinr_nvar_sum}.
//   - OP_PUSCH_RX_FE (4) + FEC_FLAG_UL_DO_EQ (0x10):
//       Fused MIMO equalizer (`nr_mimo_equalizer`, 55 DSPs) -> 72-bit skid -> `nr_qam_demapper`.
//       Input wire layout (port/layer-planar cbf16_t, 4B/RE/plane):
//         Planes 0..P-1       : Y[p][0..nof_re-1]       at src_addr + p * nof_re * 4
//         Planes P..P+L*P-1   : H[p][l][0..nof_re-1]    at src_addr + (P + p*L + l) * nof_re * 4
//       Matches nr_dmrs_ch_est output order directly (zero host transposition!).
//       Uses an 8-RE register tile loader handling arbitrary unaligned plane boundaries with 0 M20Ks.
//       Output: nof_re * L * q_m int8 LLRs (layer-interleaved per RE).
//       Completion bytes 28..35: {uint32 sinr_valid_cnt, fp32 sinr_nvar_sum}.
//   - OP_PUSCH_RX_FE (4) + FEC_FLAG_UL_DO_DMRS_CE (0x20):
//       TS 38.211 Type 1 DMRS LS channel estimator + CDM + linear freq interp + noise var
//       (`nr_dmrs_ch_est`, 10 DSPs).
//       Input: P contiguous port planes of 6*nof_prb cbf16_t pilots.
//       Output: P*L contiguous H[p][l][0..12*nof_prb-1] cbf16_t planes.
//       Completion bytes 28..43: estimated fp32 noise_var[0..3].
`timescale 1ns/1ps

`include "fec_protocol.svh"

module fec_phase5_worker #(
    parameter int RAM_ADDR_W = 18
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    soft_reset,

    // Job interface from fec_unified_worker
    input  logic                    wrk_valid,
    output logic                    wrk_ready,
    input  logic [7:0]              wrk_op_type,
    input  logic [7:0]              wrk_flags,
    input  logic [7:0]              wrk_bg,          // nof_layers (1 or 2)
    input  logic [15:0]             wrk_z,           // [7:0]=nof_ports (1/2/4), [15:8]=dmrs_cfg
    input  logic [31:0]             wrk_e,           // nof_re (1..32768) or nof_prb (1..275)
    input  logic [7:0]              wrk_q_m,         // 2, 4, 6, 8
    input  logic [7:0]              wrk_cb_mode,     // scram_en (0 or 1)
    input  logic [RAM_ADDR_W-1:0]   wrk_src_addr,
    input  logic [RAM_ADDR_W-1:0]   wrk_dst_addr,
    input  logic [31:0]             wrk_src_len,
    input  logic [31:0]             wrk_dst_len,
    input  logic [255:0]            wrk_ext_words,   // descriptor bytes 80..111

    // Completion response
    output logic                    wrk_done,
    output logic [7:0]              wrk_status,
    output logic [31:0]             wrk_output_len,
    output logic [7:0]              wrk_crc_result,
    output logic [15:0]             wrk_actual_iters,
    output logic [15:0]             wrk_err_code,
    output logic [127:0]            wrk_comp_meta,   // completion bytes 28..43

    // 256-bit Staging RAM Avalon-MM master (isolated via fec_avmm_cmd_skid in fec_unified_worker)
    output logic [RAM_ADDR_W-1:0]   wrk_ram_address,
    output logic                    wrk_ram_read,
    output logic                    wrk_ram_write,
    output logic [31:0]             wrk_ram_byteenable,
    output logic [255:0]            wrk_ram_writedata,
    input  logic                    wrk_ram_waitrequest,
    input  logic [255:0]            wrk_ram_readdata,
    input  logic                    wrk_ram_readdatavalid
);
    import nr_fp24_pkg::*;

    localparam logic [15:0] ERR_NONE           = 16'h0000;
    localparam logic [15:0] ERR_BAD_LDPC_PARAM = 16'h0015;
    localparam logic [15:0] ERR_UNSUPPORTED_OP = 16'h0021;

    localparam logic [1:0] MODE_PRECODE = 2'd0;
    localparam logic [1:0] MODE_BYPASS  = 2'd1;
    localparam logic [1:0] MODE_DO_EQ   = 2'd2;
    localparam logic [1:0] MODE_DMRS    = 2'd3;

    wire _unused_ok = &{1'b0, wrk_bg[7:2], wrk_z[15:3], wrk_e[31:20],
                        wrk_q_m[7:4], wrk_cb_mode[7:1], wrk_src_len};

    // Dedicated local high-fanout synchronous reset FF for Phase 5 datapaths
    (* maxfan = 64 *) logic p5_rst_r;
    always_ff @(posedge clk) begin
        p5_rst_r <= (!rst_n) || soft_reset;
    end

    // =========================================================================
    // Latched Job State
    // =========================================================================
    logic [1:0]            j_mode;
    logic [1:0]            j_nof_layers;
    logic [2:0]            j_nof_ports;
    logic [19:0]           j_nof_re;
    logic [8:0]            j_nof_prb;
    logic [11:0]           j_n_pil;       // 6 * nof_prb
    logic [3:0]            j_q_m;
    logic                  j_scram_en;
    logic [RAM_ADDR_W-1:0] j_src_addr;
    logic [RAM_ADDR_W-1:0] j_dst_addr;
    logic [31:0]           j_dst_len;
    logic [31:0]           j_ext_w [0:7];
    logic [19:0]           j_plane_bytes; // nof_re * 4 (max 131072 -> 18 bits)
    logic [3:0]            j_n_planes;    // (1 + L) * P in {2,4,6,8,12}

    logic [31:0]           meta_words [0:3];
    logic [1:0]            cur_port;

    // =========================================================================
    // Sub-Core 1: PDSCH Precoder (32 DSPs)
    // =========================================================================
    logic                  prec_start;
    logic [0:3][0:1][15:0] prec_w_re;
    logic [0:3][0:1][15:0] prec_w_im;
    logic                  prec_in_valid;
    logic                  prec_in_ready;
    logic signed [7:0]     prec_in_l0_re, prec_in_l0_im, prec_in_l1_re, prec_in_l1_im;
    logic                  prec_in_last;
    logic                  prec_out_valid;
    logic                  prec_out_ready;
    logic [0:3][15:0]      prec_out_re;
    logic [0:3][15:0]      prec_out_im;
    logic                  prec_out_last;
    logic                  prec_busy, prec_done, prec_error;

    always_comb begin
        for (int p = 0; p < 4; p++) begin
            for (int l = 0; l < 2; l++) begin
                prec_w_re[p][l] = j_ext_w[p*2 + l][15:0];
                prec_w_im[p][l] = j_ext_w[p*2 + l][31:16];
            end
        end
    end

    nr_pdsch_precoder u_prec (
        .clk           (clk),
        .rst           (p5_rst_r),
        .start         (prec_start),
        .nof_re        (j_nof_re),
        .nof_layers    (j_nof_layers),
        .nof_ports     (j_nof_ports),
        .w_re_bf16     (prec_w_re),
        .w_im_bf16     (prec_w_im),
        .in_valid      (prec_in_valid),
        .in_ready      (prec_in_ready),
        .in_l0_re      (prec_in_l0_re),
        .in_l0_im      (prec_in_l0_im),
        .in_l1_re      (prec_in_l1_re),
        .in_l1_im      (prec_in_l1_im),
        .in_last       (prec_in_last),
        .out_valid     (prec_out_valid),
        .out_ready     (prec_out_ready),
        .out_p_re_bf16 (prec_out_re),
        .out_p_im_bf16 (prec_out_im),
        .out_last      (prec_out_last),
        .busy          (prec_busy),
        .done          (prec_done),
        .error         (prec_error)
    );

    // =========================================================================
    // Sub-Core 2: MIMO Equalizer (55 DSPs) -> 72-bit Registered Skid
    // =========================================================================
    logic             eq_start;
    logic             eq_in_valid;
    logic             eq_in_ready;
    logic [0:3][15:0] eq_in_y_re, eq_in_y_im;
    logic [0:3][15:0] eq_in_h0_re, eq_in_h0_im;
    logic [0:3][15:0] eq_in_h1_re, eq_in_h1_im;
    logic             eq_in_last;
    logic             eq_out_valid;
    logic             eq_out_ready;
    logic [23:0]      eq_out_re, eq_out_im, eq_out_nvar;
    logic             eq_out_last;
    logic [31:0]      eq_sinr_sum_fp32;
    logic [31:0]      eq_sinr_valid_cnt;
    logic             eq_busy, eq_done, eq_error;

    nr_mimo_equalizer u_eq (
        .clk                (clk),
        .rst                (p5_rst_r),
        .start              (eq_start),
        .nof_re             (j_nof_re),
        .nof_layers         (j_nof_layers),
        .nof_ports          (j_nof_ports),
        .tx_scaling_fp24    (fp32_to_fp24(j_ext_w[2])),
        .nvar0_fp24         (fp32_to_fp24(j_ext_w[4])),
        .nvar1_fp24         (fp32_to_fp24(j_ext_w[5])),
        .nvar2_fp24         (fp32_to_fp24(j_ext_w[6])),
        .nvar3_fp24         (fp32_to_fp24(j_ext_w[7])),
        .in_valid           (eq_in_valid),
        .in_ready           (eq_in_ready),
        .in_y_re            (eq_in_y_re),
        .in_y_im            (eq_in_y_im),
        .in_h0_re           (eq_in_h0_re),
        .in_h0_im           (eq_in_h0_im),
        .in_h1_re           (eq_in_h1_re),
        .in_h1_im           (eq_in_h1_im),
        .in_last            (eq_in_last),
        .out_valid          (eq_out_valid),
        .out_ready          (eq_out_ready),
        .out_re_fp24        (eq_out_re),
        .out_im_fp24        (eq_out_im),
        .out_nvar_fp24      (eq_out_nvar),
        .out_last           (eq_out_last),
        .sinr_nvar_sum_fp32 (eq_sinr_sum_fp32),
        .sinr_valid_cnt     (eq_sinr_valid_cnt),
        .busy               (eq_busy),
        .done               (eq_done),
        .error              (eq_error)
    );

    logic        eq_skid_valid;
    logic        eq_skid_ready;
    logic [71:0] eq_skid_data;
    logic        eq_skid_last;

    fec_axis_skid #(.DATA_W(72)) u_eq_demap_skid (
        .clk        (clk),
        .rst_n      (rst_n),
        .soft_reset (soft_reset || p5_rst_r),
        .s_valid    (eq_out_valid),
        .s_ready    (eq_out_ready),
        .s_data     ({eq_out_nvar, eq_out_im, eq_out_re}),
        .s_last     (eq_out_last),
        .m_valid    (eq_skid_valid),
        .m_ready    (eq_skid_ready),
        .m_data     (eq_skid_data),
        .m_last     (eq_skid_last)
    );

    // =========================================================================
    // Sub-Core 3: Max-Log-MAP QAM Soft Demapper + Gold Descrambler (23 DSPs)
    // =========================================================================
    logic         demap_start;
    logic [19:0]  demap_nof_re;
    logic         demap_in_valid;
    logic         demap_in_ready;
    logic [23:0]  demap_in_re, demap_in_im, demap_in_nvar;
    logic         demap_in_last;
    logic         demap_out_re_valid_unused;
    logic [63:0]  demap_out_re_llrs_unused;
    logic         demap_out_re_last_unused;
    logic         demap_out_valid;
    logic         demap_out_ready;
    logic [255:0] demap_out_data;
    logic         demap_out_last;
    logic         demap_busy, demap_done, demap_error;

    assign demap_nof_re = ((j_mode == MODE_DO_EQ) && (j_nof_layers == 2'd2))
                          ? (j_nof_re << 1) : j_nof_re;

    nr_qam_demapper u_demap (
        .clk          (clk),
        .rst          (p5_rst_r),
        .start        (demap_start),
        .nof_re       (demap_nof_re),
        .q_m          (j_q_m),
        .scram_en     (j_scram_en),
        .c_init       (j_ext_w[0][30:0]),
        .scram_offset (j_ext_w[1][20:0]),
        .in_valid     (demap_in_valid),
        .in_ready     (demap_in_ready),
        .in_re_fp24   (demap_in_re),
        .in_im_fp24   (demap_in_im),
        .in_nvar_fp24 (demap_in_nvar),
        .in_last      (demap_in_last),
        .out_re_valid (demap_out_re_valid_unused),
        .out_re_llrs  (demap_out_re_llrs_unused),
        .out_re_last  (demap_out_re_last_unused),
        .out_valid    (demap_out_valid),
        .out_ready    (demap_out_ready),
        .out_data     (demap_out_data),
        .out_last     (demap_out_last),
        .busy         (demap_busy),
        .done         (demap_done),
        .error        (demap_error)
    );

    // =========================================================================
    // Sub-Core 4: Type 1 DMRS Channel Estimator (10 DSPs)
    // =========================================================================
    logic        dmrs_start;
    logic        dmrs_in_valid;
    logic        dmrs_in_ready;
    logic [15:0] dmrs_in_y_re, dmrs_in_y_im;
    logic        dmrs_in_last;
    logic        dmrs_out_valid;
    logic        dmrs_out_ready;
    logic        dmrs_out_layer_unused;
    logic [15:0] dmrs_out_h_re, dmrs_out_h_im;
    logic        dmrs_out_last;
    logic [31:0] dmrs_nvar_fp32;
    logic        dmrs_busy, dmrs_done, dmrs_error;

    nr_dmrs_ch_est u_dmrs (
        .clk             (clk),
        .rst             (p5_rst_r),
        .start           (dmrs_start),
        .nof_prb         (j_nof_prb),
        .nof_layers      (j_nof_layers),
        .c_init          (j_ext_w[0][30:0]),
        .pilot_offset    (j_ext_w[1][11:0]),
        .beta_scale_fp24 (fp32_to_fp24(j_ext_w[2])),
        .in_valid        (dmrs_in_valid),
        .in_ready        (dmrs_in_ready),
        .in_y_re_bf16    (dmrs_in_y_re),
        .in_y_im_bf16    (dmrs_in_y_im),
        .in_last         (dmrs_in_last),
        .out_valid       (dmrs_out_valid),
        .out_ready       (dmrs_out_ready),
        .out_layer       (dmrs_out_layer_unused),
        .out_h_re_bf16   (dmrs_out_h_re),
        .out_h_im_bf16   (dmrs_out_h_im),
        .out_last        (dmrs_out_last),
        .noise_var_fp32  (dmrs_nvar_fp32),
        .busy            (dmrs_busy),
        .done            (dmrs_done),
        .error           (dmrs_error)
    );

    wire _unused_sub = &{1'b0, demap_out_re_valid_unused, demap_out_re_llrs_unused,
                         demap_out_re_last_unused, demap_done, dmrs_out_layer_unused, prec_done};

    // =========================================================================
    // Sub-Core 5: 5-Way FP24 SINR Accumulator for UL_BYPASS_EQ (5-cyc add, 0 DSPs)
    // =========================================================================
    typedef enum logic [1:0] {
        SACC_IDLE  = 2'd0,
        SACC_RUN   = 2'd1,
        SACC_FLUSH = 2'd2,
        SACC_MERGE = 2'd3
    } sacc_state_t;

    sacc_state_t sacc_state;
    logic        byp_re_fire;
    logic [23:0] byp_re_nvar;
    logic        byp_re_nv_ok;
    logic        byp_re_last;
    logic        byp_sacc_done;
    logic [31:0] byp_sinr_sum_fp32;
    logic [31:0] byp_sinr_valid_cnt;

    logic        sacc_en;
    logic [23:0] sacc_a, sacc_b, sacc_y;
    logic [4:0]  sacc_sp_v;
    logic [23:0] sacc_partial [0:4];
    logic [4:0]  sacc_step;

    always_comb begin
        sacc_en = 1'b0;
        sacc_a  = FP24_ZERO;
        sacc_b  = FP24_ZERO;
        case (sacc_state)
            SACC_RUN: begin
                sacc_en = byp_re_fire;
                sacc_a  = sacc_sp_v[4] ? sacc_y : FP24_ZERO;
                sacc_b  = byp_re_nv_ok ? byp_re_nvar : FP24_ZERO;
            end
            SACC_FLUSH: begin
                sacc_en = 1'b1;
                sacc_a  = FP24_ZERO;
                sacc_b  = FP24_ZERO;
            end
            SACC_MERGE: begin
                sacc_en = 1'b1;
                if (sacc_step == 5'd0) begin
                    sacc_a = sacc_partial[0];
                    sacc_b = sacc_partial[1];
                end else if (sacc_step == 5'd5) begin
                    sacc_a = sacc_y;
                    sacc_b = sacc_partial[2];
                end else if (sacc_step == 5'd10) begin
                    sacc_a = sacc_y;
                    sacc_b = sacc_partial[3];
                end else if (sacc_step == 5'd15) begin
                    sacc_a = sacc_y;
                    sacc_b = sacc_partial[4];
                end
            end
            default: ;
        endcase
    end

    nr_fp24_add u_byp_sinr_acc (
        .clk (clk),
        .en  (sacc_en),
        .a   (sacc_a),
        .b   (sacc_b),
        .y   (sacc_y)
    );

    // =========================================================================
    // Shared 2-Entry Output Write FIFO + Continuous 32-bit -> 256-bit Packer
    // (Write priority over reads guarantees 0 deadlocks across all 4 modes!)
    // =========================================================================
    (* ramstyle = "logic" *) logic [255:0] wr_fifo_data [0:1];
    logic                  wr_fifo_last [0:1];
    logic                  wr_wptr, wr_rptr;
    logic [1:0]            wr_cnt;
    logic [15:0]           out_wr_idx;
    logic                  wr_last_done;

    logic [255:0]          pk_buf;
    logic [2:0]            pk_widx;

    logic                  wr_push;
    logic [255:0]          wr_push_data;
    logic                  wr_push_last;
    logic                  wr_fire;

    logic [31:0]           out_wr_be;
    always_comb begin
        logic [31:0] base_byte;
        base_byte = {11'd0, out_wr_idx, 5'd0};
        for (int b = 0; b < 32; b++) begin
            out_wr_be[b] = ((base_byte + b[31:0]) < j_dst_len);
        end
    end

    assign wr_fire = (wr_cnt != 2'd0) && !wrk_ram_waitrequest;

    // =========================================================================
    // Main Worker FSM + Sequential Reader & 8-RE DO_EQ Tile Loader
    // =========================================================================
    typedef enum logic [3:0] {
        W_IDLE          = 4'd0,
        W_INIT_PLANES   = 4'd1,
        W_START_CORE    = 4'd2,
        W_START_WAIT    = 4'd3,
        W_STREAM_RUN    = 4'd4, // PRECODE, BYPASS_EQ, DMRS_CE streaming
        W_EQ_TILE_RD0   = 4'd5, // DO_EQ: read beat_lo for tile_pl
        W_EQ_TILE_WAIT0 = 4'd6,
        W_EQ_TILE_RD1   = 4'd7, // DO_EQ: optional read beat_hi if unaligned span
        W_EQ_TILE_WAIT1 = 4'd8,
        W_EQ_TILE_PACK  = 4'd9, // DO_EQ: 1-cycle registered shift/align into tile_buf
        W_EQ_TILE_FEED  = 4'd10,// DO_EQ: feed tile_len REs into u_eq
        W_WAIT_DRAIN    = 4'd11 // Wait for wr_fifo + telemetry completion
    } wstate_t;

    wstate_t wstate;

    // Sequential 256-bit reader state (used by PRECODE, BYPASS_EQ, DMRS_CE)
    logic [255:0]          rd_word;
    logic                  rd_word_valid;
    logic                  rd_req_pending;
    logic [RAM_ADDR_W-1:0] rd_cur_addr;
    logic [3:0]            rd_elem_idx; // 0..15 (2B), 0..7 (4B), or 0..3 (8B)
    logic [19:0]           in_sent_cnt;
    logic [19:0]           in_target_cnt;
    logic                  pass_out_done;

    // DO_EQ 8-RE Tile Loader state (0 extra M20Ks!)
    logic [19:0]           pl_byte_off [0:11]; // Running byte offset from j_src_addr per plane
    logic [3:0]            init_pl_idx;
    logic [19:0]           tile_re_rem;
    logic [3:0]            tile_len;           // 1..8 REs in current tile
    logic [3:0]            tile_pl_idx;        // 0..j_n_planes-1
    logic [3:0]            tile_feed_idx;      // 0..tile_len-1
    logic [255:0]          tile_beat_lo;
    logic [255:0]          tile_beat_hi;
    logic [2:0]            tile_start_w;       // byte_addr[4:2] (0..7)
    logic                  tile_need_hi;
    logic [RAM_ADDR_W-1:0] tile_addr_lo;
    logic [RAM_ADDR_W-1:0] tile_addr_hi;
    (* ramstyle = "logic" *) logic [31:0] tile_buf [0:11][0:7];

    logic                  eq_done_seen;
    logic                  dmrs_done_seen;
    logic                  wrk_ready_r;

    // 1-Cycle Stall-Aware Pipeline Register Stages for 250 MHz Closure:
    //   1) byp_pipe_*: breaks 4:1 rd_word mux -> u_byp_sinr_acc / u_demap (-2.447 ns)
    //   2) eq_pipe_* : breaks 12x8 tile_buf mux -> u_eq|fe_hi (-1.697 ns)
    logic                  byp_src_valid;
    logic                  byp_pipe_ready;
    logic                  byp_pipe_valid;
    logic [23:0]           byp_pipe_re, byp_pipe_im, byp_pipe_nvar;
    logic                  byp_pipe_nv_ok;
    logic                  byp_pipe_last;
    logic [23:0]           byp_mux_re, byp_mux_im, byp_mux_nvar;
    logic                  byp_mux_nv_ok;
    logic                  byp_mux_last;

    logic                  eq_src_valid;
    logic                  eq_pipe_ready;
    logic                  eq_pipe_valid;
    logic [0:3][15:0]      eq_pipe_y_re, eq_pipe_y_im;
    logic [0:3][15:0]      eq_pipe_h0_re, eq_pipe_h0_im;
    logic [0:3][15:0]      eq_pipe_h1_re, eq_pipe_h1_im;
    logic                  eq_pipe_last;
    logic [0:3][15:0]      eq_mux_y_re, eq_mux_y_im;
    logic [0:3][15:0]      eq_mux_h0_re, eq_mux_h0_im;
    logic [0:3][15:0]      eq_mux_h1_re, eq_mux_h1_im;
    logic                  eq_mux_last;

    assign wrk_ready        = wrk_ready_r;
    assign wrk_crc_result   = 8'd0;
    assign wrk_actual_iters = 16'd0;
    assign wrk_comp_meta    = {meta_words[3], meta_words[2], meta_words[1], meta_words[0]};

    // Read issue request (gated off whenever wr_cnt != 0 so writes ALWAYS take priority!)
    logic        want_seq_rd;
    logic        want_tile_rd0;
    logic        want_tile_rd1;
    logic        ram_rd_fire;

    assign want_seq_rd   = (wstate == W_STREAM_RUN) && !rd_word_valid && !rd_req_pending &&
                           (in_sent_cnt < in_target_cnt);
    assign want_tile_rd0 = (wstate == W_EQ_TILE_RD0);
    assign want_tile_rd1 = (wstate == W_EQ_TILE_RD1);

    always_comb begin
        wrk_ram_address    = '0;
        wrk_ram_read       = 1'b0;
        wrk_ram_write      = 1'b0;
        wrk_ram_byteenable = 32'hFFFF_FFFF;
        wrk_ram_writedata  = 256'd0;

        if (wr_cnt != 2'd0) begin
            // Priority 1: Drain output write FIFO (prevents any pipeline deadlock!)
            wrk_ram_address    = RAM_ADDR_W'({{(32-RAM_ADDR_W){1'b0}}, j_dst_addr} + ({16'd0, out_wr_idx} << 5));
            wrk_ram_write      = 1'b1;
            wrk_ram_byteenable = out_wr_be;
            wrk_ram_writedata  = wr_fifo_data[wr_rptr];
        end else if (want_seq_rd) begin
            wrk_ram_address = rd_cur_addr;
            wrk_ram_read    = 1'b1;
        end else if (want_tile_rd0) begin
            wrk_ram_address = tile_addr_lo;
            wrk_ram_read    = 1'b1;
        end else if (want_tile_rd1) begin
            wrk_ram_address = tile_addr_hi;
            wrk_ram_read    = 1'b1;
        end
    end

    assign ram_rd_fire = wrk_ram_read && !wrk_ram_waitrequest;

    // =========================================================================
    // Sub-Core Input Stream Wiring (with 1-cycle registered BYPASS & DO_EQ pipes)
    // =========================================================================
    always_comb begin
        logic [15:0] ci8_l0, ci8_l1;
        logic [63:0] byp_word64;
        logic [23:0] byp_nv_f24;
        logic [31:0] dmrs_word32;

        // PRECODE input unpack (16 REs/beat for 1L, 8 REs/beat for 2L)
        if (j_nof_layers == 2'd2) begin
            ci8_l0 = rd_word[int'(rd_elem_idx[2:0])*32 +: 16];
            ci8_l1 = rd_word[int'(rd_elem_idx[2:0])*32 + 16 +: 16];
        end else begin
            ci8_l0 = rd_word[int'(rd_elem_idx[3:0])*16 +: 16];
            ci8_l1 = 16'd0;
        end
        prec_in_valid = (wstate == W_STREAM_RUN) && (j_mode == MODE_PRECODE) &&
                        rd_word_valid && (in_sent_cnt < in_target_cnt);
        prec_in_l0_re = $signed(ci8_l0[7:0]);
        prec_in_l0_im = $signed(ci8_l0[15:8]);
        prec_in_l1_re = $signed(ci8_l1[7:0]);
        prec_in_l1_im = $signed(ci8_l1[15:8]);
        prec_in_last  = ((in_sent_cnt + 20'd1) == in_target_cnt);

        // BYPASS_EQ unpack stage -> feeds registered byp_pipe_* (breaks 4:1 mux -> u_byp_sinr_acc!)
        byp_word64     = rd_word[int'(rd_elem_idx[1:0])*64 +: 64];
        byp_nv_f24     = fp32_to_fp24(byp_word64[63:32]);
        byp_src_valid  = (wstate == W_STREAM_RUN) && (j_mode == MODE_BYPASS) &&
                         rd_word_valid && (in_sent_cnt < in_target_cnt);
        byp_pipe_ready = (!byp_pipe_valid) || demap_in_ready;
        byp_mux_re     = bf16_to_fp24(byp_word64[15:0]);
        byp_mux_im     = bf16_to_fp24(byp_word64[31:16]);
        byp_mux_nvar   = byp_nv_f24;
        byp_mux_nv_ok  = (!fp24_is_zero(byp_nv_f24)) && (!fp24_is_inf(byp_nv_f24)) && (!byp_nv_f24[23]);
        byp_mux_last   = ((in_sent_cnt + 20'd1) == in_target_cnt);

        // Demapper input mux: BYPASS_EQ (registered byp_pipe_*) vs DO_EQ (registered eq_skid)
        if (j_mode == MODE_DO_EQ) begin
            demap_in_valid = eq_skid_valid;
            demap_in_re    = eq_skid_data[23:0];
            demap_in_im    = eq_skid_data[47:24];
            demap_in_nvar  = eq_skid_data[71:48];
            demap_in_last  = eq_skid_last;
            eq_skid_ready  = demap_in_ready;
        end else begin
            demap_in_valid = (j_mode == MODE_BYPASS) && byp_pipe_valid;
            demap_in_re    = byp_pipe_re;
            demap_in_im    = byp_pipe_im;
            demap_in_nvar  = byp_pipe_nvar;
            demap_in_last  = byp_pipe_last;
            eq_skid_ready  = 1'b0;
        end

        byp_re_fire  = (j_mode == MODE_BYPASS) && byp_pipe_valid && demap_in_ready;
        byp_re_nvar  = byp_pipe_nvar;
        byp_re_nv_ok = byp_pipe_nv_ok;
        byp_re_last  = byp_pipe_last;

        // DMRS_CE unpack (8 cbf16_t pilots/beat)
        dmrs_word32   = rd_word[int'(rd_elem_idx[2:0])*32 +: 32];
        dmrs_in_valid = (wstate == W_STREAM_RUN) && (j_mode == MODE_DMRS) &&
                        rd_word_valid && (in_sent_cnt < in_target_cnt);
        dmrs_in_y_re  = dmrs_word32[15:0];
        dmrs_in_y_im  = dmrs_word32[31:16];
        dmrs_in_last  = ((in_sent_cnt + 20'd1) == in_target_cnt);

        // DO_EQ tile mux -> feeds registered eq_pipe_* -> u_eq (breaks tile_buf -> u_eq|fe_hi!)
        eq_src_valid  = (wstate == W_EQ_TILE_FEED) && (tile_feed_idx < tile_len);
        eq_pipe_ready = (!eq_pipe_valid) || eq_in_ready;
        eq_mux_last   = (tile_re_rem == {16'd0, tile_len}) && ((tile_feed_idx + 4'd1) == tile_len);
        for (int p = 0; p < 4; p++) begin
            logic [31:0] yw, h0w, h1w;
            yw  = 32'd0;
            h0w = 32'd0;
            h1w = 32'd0;
            if (p < int'(j_nof_ports)) begin
                yw = tile_buf[p][tile_feed_idx[2:0]];
                if (j_nof_layers == 2'd2) begin
                    h0w = tile_buf[int'(j_nof_ports) + p*2 + 0][tile_feed_idx[2:0]];
                    h1w = tile_buf[int'(j_nof_ports) + p*2 + 1][tile_feed_idx[2:0]];
                end else begin
                    h0w = tile_buf[int'(j_nof_ports) + p][tile_feed_idx[2:0]];
                end
            end
            eq_mux_y_re[p]  = yw[15:0];
            eq_mux_y_im[p]  = yw[31:16];
            eq_mux_h0_re[p] = h0w[15:0];
            eq_mux_h0_im[p] = h0w[31:16];
            eq_mux_h1_re[p] = h1w[15:0];
            eq_mux_h1_im[p] = h1w[31:16];
        end

        // Registered outputs directly into u_eq (0 comb LUTs!)
        eq_in_valid = eq_pipe_valid;
        eq_in_y_re  = eq_pipe_y_re;
        eq_in_y_im  = eq_pipe_y_im;
        eq_in_h0_re = eq_pipe_h0_re;
        eq_in_h0_im = eq_pipe_h0_im;
        eq_in_h1_re = eq_pipe_h1_re;
        eq_in_h1_im = eq_pipe_h1_im;
        eq_in_last  = eq_pipe_last;
    end

    // =========================================================================
    // Output Stream -> Continuous 32-bit Packer (PRECODE/DMRS) or Direct 256-bit (DEMAP) -> wr_fifo
    // =========================================================================
    logic        pk_word_valid;
    logic        pk_word_ready;
    logic [31:0] pk_word_data;
    logic        pk_word_is_final; // Very last word of the entire job!
    logic        pk_word_fire;
    logic        is_last_port;

    assign is_last_port = ({1'b0, cur_port} + 3'd1 == j_nof_ports);

    always_comb begin
        pk_word_valid    = 1'b0;
        pk_word_data     = 32'd0;
        pk_word_is_final = 1'b0;
        prec_out_ready   = 1'b0;
        dmrs_out_ready   = 1'b0;
        demap_out_ready  = 1'b0;

        pk_word_ready = (wr_cnt < 2'd2);

        if ((wstate == W_STREAM_RUN) && (j_mode == MODE_PRECODE)) begin
            pk_word_valid    = prec_out_valid;
            pk_word_data     = {prec_out_im[cur_port], prec_out_re[cur_port]};
            pk_word_is_final = prec_out_last && is_last_port;
            prec_out_ready   = pk_word_ready;
        end else if ((wstate == W_STREAM_RUN) && (j_mode == MODE_DMRS)) begin
            pk_word_valid    = dmrs_out_valid;
            pk_word_data     = {dmrs_out_h_im, dmrs_out_h_re};
            pk_word_is_final = dmrs_out_last && is_last_port;
            dmrs_out_ready   = pk_word_ready;
        end else if ((j_mode == MODE_BYPASS) || (j_mode == MODE_DO_EQ)) begin
            demap_out_ready  = (wstate != W_IDLE) && (wr_cnt < 2'd2);
        end

        pk_word_fire = pk_word_valid && pk_word_ready;

        // Form wr_fifo push
        wr_push      = 1'b0;
        wr_push_data = 256'd0;
        wr_push_last = 1'b0;

        if ((j_mode == MODE_BYPASS) || (j_mode == MODE_DO_EQ)) begin
            wr_push      = demap_out_valid && demap_out_ready;
            wr_push_data = demap_out_data;
            wr_push_last = demap_out_last;
        end else if (pk_word_fire && ((pk_widx == 3'd7) || pk_word_is_final)) begin
            logic [255:0] merged;
            merged = pk_buf;
            merged[int'(pk_widx)*32 +: 32] = pk_word_data;
            // Zero-fill any unused upper words on final partial beat
            for (int w = 0; w < 8; w++) begin
                if (w > int'(pk_widx)) begin
                    merged[w*32 +: 32] = 32'd0;
                end
            end
            wr_push      = 1'b1;
            wr_push_data = merged;
            wr_push_last = pk_word_is_final;
        end
    end

    // Wide write-FIFO data storage (no synchronous reset)
    always_ff @(posedge clk) begin
        if (wr_push) begin
            wr_fifo_data[wr_wptr] <= wr_push_data;
            wr_fifo_last[wr_wptr] <= wr_push_last;
        end
    end

    // =========================================================================
    // Main Sequential Control
    // =========================================================================
    always_ff @(posedge clk) begin
        if ((!rst_n) || soft_reset || p5_rst_r) begin
            wstate             <= W_IDLE;
            wrk_ready_r        <= 1'b0;
            wrk_done           <= 1'b0;
            wrk_status         <= `FEC_STATUS_OK;
            wrk_output_len     <= 32'd0;
            wrk_err_code       <= ERR_NONE;
            j_mode             <= MODE_PRECODE;
            j_nof_layers       <= 2'd1;
            j_nof_ports        <= 3'd1;
            j_nof_re           <= 20'd0;
            j_nof_prb          <= 9'd0;
            j_n_pil            <= 12'd0;
            j_q_m              <= 4'd2;
            j_scram_en         <= 1'b0;
            j_src_addr         <= '0;
            j_dst_addr         <= '0;
            j_dst_len          <= 32'd0;
            j_plane_bytes      <= 20'd0;
            j_n_planes         <= 4'd0;
            for (int k = 0; k < 8; k++) j_ext_w[k] <= 32'd0;
            for (int k = 0; k < 4; k++) meta_words[k] <= 32'd0;
            cur_port           <= 2'd0;
            prec_start         <= 1'b0;
            eq_start           <= 1'b0;
            demap_start        <= 1'b0;
            dmrs_start         <= 1'b0;
            wr_wptr            <= 1'b0;
            wr_rptr            <= 1'b0;
            wr_cnt             <= 2'd0;
            out_wr_idx         <= 16'd0;
            wr_last_done       <= 1'b0;
            pk_buf             <= 256'd0;
            pk_widx            <= 3'd0;
            rd_word            <= 256'd0;
            rd_word_valid      <= 1'b0;
            rd_req_pending     <= 1'b0;
            rd_cur_addr        <= '0;
            rd_elem_idx        <= 4'd0;
            in_sent_cnt        <= 20'd0;
            in_target_cnt      <= 20'd0;
            pass_out_done      <= 1'b0;
            init_pl_idx        <= 4'd0;
            tile_re_rem        <= 20'd0;
            tile_len           <= 4'd0;
            tile_pl_idx        <= 4'd0;
            tile_feed_idx      <= 4'd0;
            tile_start_w       <= 3'd0;
            tile_need_hi       <= 1'b0;
            tile_addr_lo       <= '0;
            tile_addr_hi       <= '0;
            eq_done_seen       <= 1'b0;
            dmrs_done_seen     <= 1'b0;
            byp_pipe_valid     <= 1'b0;
            byp_pipe_re        <= FP24_ZERO;
            byp_pipe_im        <= FP24_ZERO;
            byp_pipe_nvar      <= FP24_ZERO;
            byp_pipe_nv_ok     <= 1'b0;
            byp_pipe_last      <= 1'b0;
            eq_pipe_valid      <= 1'b0;
            eq_pipe_last       <= 1'b0;
            for (int p = 0; p < 4; p++) begin
                eq_pipe_y_re[p]  <= 16'd0;
                eq_pipe_y_im[p]  <= 16'd0;
                eq_pipe_h0_re[p] <= 16'd0;
                eq_pipe_h0_im[p] <= 16'd0;
                eq_pipe_h1_re[p] <= 16'd0;
                eq_pipe_h1_im[p] <= 16'd0;
            end
            sacc_state         <= SACC_IDLE;
            sacc_sp_v          <= 5'd0;
            sacc_step          <= 5'd0;
            for (int k = 0; k < 5; k++) sacc_partial[k] <= FP24_ZERO;
            byp_sacc_done      <= 1'b0;
            byp_sinr_sum_fp32  <= 32'd0;
            byp_sinr_valid_cnt <= 32'd0;
        end else begin
            prec_start  <= 1'b0;
            eq_start    <= 1'b0;
            demap_start <= 1'b0;
            dmrs_start  <= 1'b0;
            wrk_done    <= 1'b0;
            wrk_ready_r <= (wstate == W_IDLE) && !(wrk_valid && wrk_ready_r) &&
                           !prec_busy && !eq_busy && !demap_busy && !dmrs_busy && !p5_rst_r;

            // 1-cycle stall-aware BYPASS_EQ input pipeline register
            if (byp_pipe_ready) begin
                byp_pipe_valid <= byp_src_valid;
                if (byp_src_valid) begin
                    byp_pipe_re    <= byp_mux_re;
                    byp_pipe_im    <= byp_mux_im;
                    byp_pipe_nvar  <= byp_mux_nvar;
                    byp_pipe_nv_ok <= byp_mux_nv_ok;
                    byp_pipe_last  <= byp_mux_last;
                end
            end

            // 1-cycle stall-aware DO_EQ input pipeline register
            if (eq_pipe_ready) begin
                eq_pipe_valid <= eq_src_valid;
                if (eq_src_valid) begin
                    eq_pipe_y_re  <= eq_mux_y_re;
                    eq_pipe_y_im  <= eq_mux_y_im;
                    eq_pipe_h0_re <= eq_mux_h0_re;
                    eq_pipe_h0_im <= eq_mux_h0_im;
                    eq_pipe_h1_re <= eq_mux_h1_re;
                    eq_pipe_h1_im <= eq_mux_h1_im;
                    eq_pipe_last  <= eq_mux_last;
                end
            end

            // -----------------------------------------------------------------
            // Shared Output Write FIFO Pointer Updates (runs across all active states)
            // -----------------------------------------------------------------
            if (wstate != W_IDLE) begin
                if (wr_push) begin
                    wr_wptr <= ~wr_wptr;
                end
                if (wr_fire) begin
                    wr_rptr    <= ~wr_rptr;
                    out_wr_idx <= out_wr_idx + 16'd1;
                    if (wr_fifo_last[wr_rptr]) begin
                        wr_last_done <= 1'b1;
                    end
                end
                wr_cnt <= wr_cnt + {1'b0, wr_push} - {1'b0, wr_fire};

                // Update 32-bit -> 256-bit packer buffer
                if (pk_word_fire) begin
                    if ((pk_widx == 3'd7) || pk_word_is_final) begin
                        pk_widx <= 3'd0;
                        pk_buf  <= 256'd0;
                    end else begin
                        pk_buf[int'(pk_widx)*32 +: 32] <= pk_word_data;
                        pk_widx                        <= pk_widx + 3'd1;
                    end
                end
            end

            // Capture equalizer telemetry as soon as u_eq pulses done
            if (eq_done && (j_mode == MODE_DO_EQ)) begin
                eq_done_seen  <= 1'b1;
                meta_words[0] <= eq_sinr_sum_fp32;
                meta_words[1] <= eq_sinr_valid_cnt;
            end

            // Capture DMRS noise variance as soon as u_dmrs pulses done
            if (dmrs_done && (j_mode == MODE_DMRS)) begin
                dmrs_done_seen       <= 1'b1;
                meta_words[cur_port] <= dmrs_nvar_fp32;
            end

            // -----------------------------------------------------------------
            // BYPASS_EQ 5-Way FP24 SINR Accumulator FSM (for 5-cycle nr_fp24_add)
            // -----------------------------------------------------------------
            case (sacc_state)
                SACC_RUN: begin
                    if (byp_re_fire) begin
                        sacc_sp_v <= {sacc_sp_v[3:0], 1'b1};
                        if (byp_re_nv_ok) begin
                            byp_sinr_valid_cnt <= byp_sinr_valid_cnt + 32'd1;
                        end
                        if (byp_re_last) begin
                            sacc_step  <= 5'd0;
                            sacc_state <= SACC_FLUSH;
                        end
                    end
                end
                SACC_FLUSH: begin
                    sacc_sp_v                    <= {sacc_sp_v[3:0], 1'b0};
                    sacc_partial[sacc_step[2:0]] <= sacc_sp_v[4] ? sacc_y : FP24_ZERO;
                    if (sacc_step == 5'd4) begin
                        sacc_step  <= 5'd0;
                        sacc_state <= SACC_MERGE;
                    end else begin
                        sacc_step <= sacc_step + 5'd1;
                    end
                end
                SACC_MERGE: begin
                    if (sacc_step == 5'd20) begin
                        byp_sinr_sum_fp32 <= fp24_to_fp32(sacc_y);
                        meta_words[0]     <= fp24_to_fp32(sacc_y);
                        meta_words[1]     <= byp_sinr_valid_cnt;
                        byp_sacc_done     <= 1'b1;
                        sacc_state        <= SACC_IDLE;
                    end else begin
                        sacc_step <= sacc_step + 5'd1;
                    end
                end
                default: ;
            endcase

            // -----------------------------------------------------------------
            // Main Worker FSM
            // -----------------------------------------------------------------
            case (wstate)
                W_IDLE: begin
                    if (wrk_valid && wrk_ready) begin
                        logic [1:0]  m_sel;
                        logic [3:0]  n_pl;
                        logic [11:0] npil;

                        if (wrk_op_type == `FEC_OP_PDSCH_PRECODE) begin
                            m_sel = MODE_PRECODE;
                        end else if (wrk_flags == `FEC_FLAG_UL_BYPASS_EQ) begin
                            m_sel = MODE_BYPASS;
                        end else if (wrk_flags == `FEC_FLAG_UL_DO_EQ) begin
                            m_sel = MODE_DO_EQ;
                        end else begin
                            m_sel = MODE_DMRS;
                        end

                        if (wrk_bg[1:0] == 2'd2) begin
                            n_pl = (wrk_z[2:0] == 3'd4) ? 4'd12 : 4'd6;
                        end else begin
                            n_pl = (wrk_z[2:0] == 3'd4) ? 4'd8 :
                                   (wrk_z[2:0] == 3'd2) ? 4'd4 : 4'd2;
                        end
                        npil = ({3'd0, wrk_e[8:0]} << 2) + ({3'd0, wrk_e[8:0]} << 1);

                        j_mode        <= m_sel;
                        j_nof_layers  <= wrk_bg[1:0];
                        j_nof_ports   <= wrk_z[2:0];
                        j_nof_re      <= wrk_e[19:0];
                        j_nof_prb     <= wrk_e[8:0];
                        j_n_pil       <= npil;
                        j_q_m         <= wrk_q_m[3:0];
                        j_scram_en    <= wrk_cb_mode[0];
                        j_src_addr    <= wrk_src_addr;
                        j_dst_addr    <= wrk_dst_addr;
                        j_dst_len     <= wrk_dst_len;
                        j_plane_bytes <= {wrk_e[17:0], 2'b00};
                        j_n_planes    <= n_pl;
                        for (int k = 0; k < 8; k++) begin
                            j_ext_w[k] <= wrk_ext_words[k*32 +: 32];
                        end
                        for (int k = 0; k < 4; k++) begin
                            meta_words[k] <= 32'd0;
                        end

                        cur_port           <= 2'd0;
                        wr_wptr            <= 1'b0;
                        wr_rptr            <= 1'b0;
                        wr_cnt             <= 2'd0;
                        out_wr_idx         <= 16'd0;
                        wr_last_done       <= 1'b0;
                        pk_buf             <= 256'd0;
                        pk_widx            <= 3'd0;
                        rd_word_valid      <= 1'b0;
                        rd_req_pending     <= 1'b0;
                        rd_cur_addr        <= wrk_src_addr;
                        rd_elem_idx        <= 4'd0;
                        in_sent_cnt        <= 20'd0;
                        pass_out_done      <= 1'b0;
                        eq_done_seen       <= 1'b0;
                        dmrs_done_seen     <= 1'b0;
                        byp_sacc_done      <= 1'b0;
                        byp_sinr_sum_fp32  <= 32'd0;
                        byp_sinr_valid_cnt <= 32'd0;
                        byp_pipe_valid     <= 1'b0;
                        eq_pipe_valid      <= 1'b0;
                        sacc_sp_v          <= 5'd0;
                        sacc_step          <= 5'd0;
                        for (int k = 0; k < 5; k++) sacc_partial[k] <= FP24_ZERO;

                        if (m_sel == MODE_DO_EQ) begin
                            pl_byte_off[0] <= 20'd0;
                            init_pl_idx    <= 4'd1;
                            tile_re_rem    <= wrk_e[19:0];
                            wstate         <= W_INIT_PLANES;
                        end else begin
                            wstate         <= W_START_CORE;
                        end
                    end
                end

                // Compute running plane byte offsets iteratively (1 adder, <= 11 cycles)
                W_INIT_PLANES: begin
                    if (init_pl_idx < j_n_planes) begin
                        pl_byte_off[init_pl_idx] <= pl_byte_off[init_pl_idx - 4'd1] + j_plane_bytes;
                        init_pl_idx              <= init_pl_idx + 4'd1;
                    end else begin
                        wstate <= W_START_CORE;
                    end
                end

                W_START_CORE: begin
                    in_sent_cnt    <= 20'd0;
                    pass_out_done  <= 1'b0;
                    dmrs_done_seen <= 1'b0;
                    case (j_mode)
                        MODE_PRECODE: begin
                            // Reset sequential reader to src_addr for every port pass
                            rd_word_valid  <= 1'b0;
                            rd_req_pending <= 1'b0;
                            rd_cur_addr    <= j_src_addr;
                            rd_elem_idx    <= 4'd0;
                            in_target_cnt  <= j_nof_re;
                            prec_start     <= 1'b1;
                        end
                        MODE_BYPASS: begin
                            in_target_cnt  <= j_nof_re;
                            demap_start    <= 1'b1;
                            sacc_state     <= SACC_RUN;
                        end
                        MODE_DO_EQ: begin
                            eq_start       <= 1'b1;
                            demap_start    <= 1'b1;
                        end
                        MODE_DMRS: begin
                            // Keep rd_word_valid / rd_cur_addr / rd_elem_idx continuous across ports!
                            in_target_cnt  <= {8'd0, j_n_pil};
                            dmrs_start     <= 1'b1;
                        end
                    endcase
                    wstate <= W_START_WAIT;
                end

                W_START_WAIT: begin
                    // 1-cycle check for any immediate sub-core config error
                    if (((j_mode == MODE_PRECODE) && prec_error) ||
                        ((j_mode == MODE_BYPASS)  && demap_error) ||
                        ((j_mode == MODE_DO_EQ)   && (eq_error || demap_error)) ||
                        ((j_mode == MODE_DMRS)    && dmrs_error)) begin
                        sacc_state     <= SACC_IDLE;
                        wrk_done       <= 1'b1;
                        wrk_status     <= `FEC_STATUS_INVALID;
                        wrk_output_len <= 32'd0;
                        wrk_err_code   <= ERR_BAD_LDPC_PARAM;
                        wstate         <= W_IDLE;
                    end else if (j_mode == MODE_DO_EQ) begin
                        // Prepare first 8-RE tile
                        logic [3:0]              tlen;
                        logic [RAM_ADDR_W-1:0]   b_addr;
                        logic [2:0]              sw;
                        tlen         = (tile_re_rem >= 20'd8) ? 4'd8 : tile_re_rem[3:0];
                        b_addr       = RAM_ADDR_W'({{(32-RAM_ADDR_W){1'b0}}, j_src_addr} + {12'd0, pl_byte_off[0]});
                        sw           = b_addr[4:2];
                        tile_len     <= tlen;
                        tile_pl_idx  <= 4'd0;
                        tile_start_w <= sw;
                        tile_need_hi <= (({1'b0, sw} + tlen) > 4'd8);
                        tile_addr_lo <= {b_addr[RAM_ADDR_W-1:5], 5'd0};
                        tile_addr_hi <= {b_addr[RAM_ADDR_W-1:5], 5'd0} + RAM_ADDR_W'(32);
                        wstate       <= W_EQ_TILE_RD0;
                    end else begin
                        wstate <= W_STREAM_RUN;
                    end
                end

                // -------------------------------------------------------------
                // Streaming Engine for PRECODE, BYPASS_EQ, and DMRS_CE
                // -------------------------------------------------------------
                W_STREAM_RUN: begin
                    logic       in_step;
                    logic [3:0] max_elem;

                    if (want_seq_rd && ram_rd_fire) begin
                        rd_req_pending <= 1'b1;
                        rd_cur_addr    <= rd_cur_addr + RAM_ADDR_W'(32);
                    end
                    if (rd_req_pending && wrk_ram_readdatavalid) begin
                        rd_req_pending <= 1'b0;
                        rd_word        <= wrk_ram_readdata;
                        rd_word_valid  <= 1'b1;
                        rd_elem_idx    <= 4'd0;
                    end

                    in_step  = 1'b0;
                    max_elem = 4'd7;
                    case (j_mode)
                        MODE_PRECODE: begin
                            in_step  = prec_in_valid && prec_in_ready;
                            max_elem = (j_nof_layers == 2'd2) ? 4'd7 : 4'd15;
                        end
                        MODE_BYPASS: begin
                            in_step  = byp_src_valid && byp_pipe_ready;
                            max_elem = 4'd3;
                        end
                        MODE_DMRS: begin
                            in_step  = dmrs_in_valid && dmrs_in_ready;
                            max_elem = 4'd7;
                        end
                        default: ;
                    endcase

                    if (in_step) begin
                        in_sent_cnt <= in_sent_cnt + 20'd1;
                        if (rd_elem_idx == max_elem) begin
                            rd_word_valid <= 1'b0;
                            rd_elem_idx   <= 4'd0;
                        end else begin
                            rd_elem_idx <= rd_elem_idx + 4'd1;
                        end
                    end

                    // Per-mode pass completion check
                    if (j_mode == MODE_PRECODE) begin
                        if (prec_out_valid && prec_out_ready && prec_out_last) begin
                            if (is_last_port) begin
                                wstate <= W_WAIT_DRAIN;
                            end else begin
                                cur_port <= cur_port + 2'd1;
                                wstate   <= W_START_CORE;
                            end
                        end
                    end else if (j_mode == MODE_DMRS) begin
                        if (dmrs_out_valid && dmrs_out_ready && dmrs_out_last) begin
                            pass_out_done <= 1'b1;
                        end
                        if ((pass_out_done || (dmrs_out_valid && dmrs_out_ready && dmrs_out_last)) &&
                            (dmrs_done_seen || dmrs_done)) begin
                            if (is_last_port) begin
                                wstate <= W_WAIT_DRAIN;
                            end else begin
                                cur_port <= cur_port + 2'd1;
                                wstate   <= W_START_CORE;
                            end
                        end
                    end else if (j_mode == MODE_BYPASS) begin
                        if (in_step && ((in_sent_cnt + 20'd1) == in_target_cnt)) begin
                            wstate <= W_WAIT_DRAIN;
                        end
                    end
                end

                // -------------------------------------------------------------
                // DO_EQ: 8-RE Unaligned-Safe Planar Tile Loader -> u_eq
                // -------------------------------------------------------------
                W_EQ_TILE_RD0: begin
                    if (ram_rd_fire) begin
                        wstate <= W_EQ_TILE_WAIT0;
                    end
                end

                W_EQ_TILE_WAIT0: begin
                    if (wrk_ram_readdatavalid) begin
                        tile_beat_lo <= wrk_ram_readdata;
                        if (tile_need_hi) begin
                            wstate <= W_EQ_TILE_RD1;
                        end else begin
                            tile_beat_hi <= 256'd0;
                            wstate       <= W_EQ_TILE_PACK;
                        end
                    end
                end

                W_EQ_TILE_RD1: begin
                    if (ram_rd_fire) begin
                        wstate <= W_EQ_TILE_WAIT1;
                    end
                end

                W_EQ_TILE_WAIT1: begin
                    if (wrk_ram_readdatavalid) begin
                        tile_beat_hi <= wrk_ram_readdata;
                        wstate       <= W_EQ_TILE_PACK;
                    end
                end

                W_EQ_TILE_PACK: begin
                    logic [3:0] next_pl;
                    // Align 8 consecutive 32-bit cbf16_t words starting at tile_start_w (<= 2 LUT lvls)
                    for (int k = 0; k < 8; k++) begin
                        logic [3:0] w_pos;
                        w_pos = {1'b0, tile_start_w} + k[3:0];
                        if (w_pos < 4'd8) begin
                            tile_buf[tile_pl_idx][k] <= tile_beat_lo[int'(w_pos[2:0])*32 +: 32];
                        end else begin
                            tile_buf[tile_pl_idx][k] <= tile_beat_hi[int'(w_pos[2:0])*32 +: 32];
                        end
                    end

                    // Advance plane's running byte offset by 4 * tile_len (32 bytes for full tile)
                    pl_byte_off[tile_pl_idx] <= pl_byte_off[tile_pl_idx] + {14'd0, tile_len, 2'b00};

                    next_pl = tile_pl_idx + 4'd1;
                    if (next_pl < j_n_planes) begin
                        logic [RAM_ADDR_W-1:0] b_addr;
                        logic [2:0]            sw;
                        b_addr       = RAM_ADDR_W'({{(32-RAM_ADDR_W){1'b0}}, j_src_addr} + {12'd0, pl_byte_off[next_pl]});
                        sw           = b_addr[4:2];
                        tile_pl_idx  <= next_pl;
                        tile_start_w <= sw;
                        tile_need_hi <= (({1'b0, sw} + tile_len) > 4'd8);
                        tile_addr_lo <= {b_addr[RAM_ADDR_W-1:5], 5'd0};
                        tile_addr_hi <= {b_addr[RAM_ADDR_W-1:5], 5'd0} + RAM_ADDR_W'(32);
                        wstate       <= W_EQ_TILE_RD0;
                    end else begin
                        tile_feed_idx <= 4'd0;
                        wstate        <= W_EQ_TILE_FEED;
                    end
                end

                W_EQ_TILE_FEED: begin
                    if (eq_src_valid && eq_pipe_ready) begin
                        if ((tile_feed_idx + 4'd1) == tile_len) begin
                            logic [19:0] rem_next;
                            rem_next    = tile_re_rem - {16'd0, tile_len};
                            tile_re_rem <= rem_next;
                            if (rem_next == 20'd0) begin
                                wstate <= W_WAIT_DRAIN;
                            end else begin
                                logic [3:0]            tlen;
                                logic [RAM_ADDR_W-1:0] b_addr;
                                logic [2:0]            sw;
                                tlen         = (rem_next >= 20'd8) ? 4'd8 : rem_next[3:0];
                                b_addr       = RAM_ADDR_W'({{(32-RAM_ADDR_W){1'b0}}, j_src_addr} + {12'd0, pl_byte_off[0]});
                                sw           = b_addr[4:2];
                                tile_len     <= tlen;
                                tile_pl_idx  <= 4'd0;
                                tile_start_w <= sw;
                                tile_need_hi <= (({1'b0, sw} + tlen) > 4'd8);
                                tile_addr_lo <= {b_addr[RAM_ADDR_W-1:5], 5'd0};
                                tile_addr_hi <= {b_addr[RAM_ADDR_W-1:5], 5'd0} + RAM_ADDR_W'(32);
                                wstate       <= W_EQ_TILE_RD0;
                            end
                        end else begin
                            tile_feed_idx <= tile_feed_idx + 4'd1;
                        end
                    end
                end

                // -------------------------------------------------------------
                // Wait for final write beat AND mode telemetry before wrk_done
                // -------------------------------------------------------------
                W_WAIT_DRAIN: begin
                    logic wr_all_done;
                    logic meta_all_done;
                    wr_all_done   = wr_last_done || (wr_fire && wr_fifo_last[wr_rptr]);
                    meta_all_done = (j_mode == MODE_PRECODE) ? 1'b1 :
                                    (j_mode == MODE_DMRS)    ? 1'b1 :
                                    (j_mode == MODE_BYPASS)  ? byp_sacc_done :
                                                               (eq_done_seen || eq_done);
                    if (wr_all_done && meta_all_done) begin
                        wrk_done       <= 1'b1;
                        wrk_status     <= `FEC_STATUS_OK;
                        wrk_output_len <= j_dst_len;
                        wrk_err_code   <= ERR_NONE;
                        wstate         <= W_IDLE;
                    end
                end

                default: wstate <= W_IDLE;
            endcase
        end
    end

endmodule
