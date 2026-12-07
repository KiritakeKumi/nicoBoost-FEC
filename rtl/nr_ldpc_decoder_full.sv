// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// Full 3GPP TS 38.212 Layered Normalized Min-Sum NR LDPC Decoder
// (Compact 1-Edge/Cycle P=64 M20K-Only Arria 10 250+ MHz Pipelined RTL, 0 DSPs)
// ============================================================================
// Normative Specification: docs/ldpc-decoder-spec.md (Frozen Baseline v1.0)
//   - Coverage: BOTH BG1 (46x68, 316 edges) and BG2 (42x52, 197 edges) across
//     ALL 51 lifting sizes Z in {2..384} (8 lifting sets i_LS = 0..7)
//   - Frozen Fixed-Point Profile:
//       * W_CH = 8  (signed symmetric [-127, +127], -128 clamped to -127)
//       * W_V  = 10 (parameterizable, signed symmetric [-511, +511])
//       * W_C  = 8  (signed symmetric [-127, +127])
//       * Row-Layered NMS alpha = 0.75 = (mag * 3) >> 2 (unsigned floor, 0 DSPs)
//       * Compressed 38-bit C2V state: {min1[6:0], min2[6:0], min1_idx[4:0], signs[18:0]}
//   - Timing-Closed Arria 10 250+ MHz Pipeline (0 M20K-to-M20K paths, <=4 LUT lvls):
//       * EVERY M20K read/write address, enable, and data input is driven from
//         pure registered FFs (with (* maxfan = 16 *) on 64-lane v_mem controls)
//       * EVERY M20K read output is immediately registered into (* preserve *)
//         fabric FFs (v_rd_pipe, g0_col_r/g0_shift_r, g2_q_pipe, c2v_cur)
//       * 4-stage pipelined variable-Z edge geometry (G_ADDR -> G_MEM -> G0 ->
//         G1 -> G2 -> G3) completely eliminates deep combinational address/mask
//         arithmetic
//       * 2-stage pipelined 64-bit syndrome popcount & 8-entry 64b output FIFO
//         decoupling ST_OUT backpressure from v_mem M20Ks
//       * ZERO MLABs, ZERO DSPs, NO sync reset on RAMs or wide datapath FFs
// ============================================================================
module nr_ldpc_decoder_full #(
    parameter int P                     = 64,   // Parallel lifted lanes (fixed power-of-2 = 64)
    parameter int W_CH                  = 8,    // Channel LLR width (8-bit signed)
    parameter int W_V                   = 10,   // Variable / APP LLR width (default 10-bit)
    parameter int W_C                   = 8,    // Check-to-variable message width (8-bit)
    parameter int IN_DATA_WIDTH         = 256,  // 32 signed int8 LLRs/beat
    parameter int OUT_DATA_WIDTH        = 256,  // 256 hard bits/beat
    parameter bit BIT_ORDER_MSB_IN_BYTE = 1'b0
) (
    input  logic                      clk,
    input  logic                      rst,
    // Control & configuration (latched on start && !busy)
    input  logic                      start,
    input  logic                      basegraph,       // 1 = BG1, 0 = BG2
    input  logic [8:0]                z,               // Lifting size Z in {2..384}
    input  logic [14:0]               n_cb,            // Circular buffer length (0 -> n_short*Z)
    input  logic [13:0]               n_filler,        // Trailing systematic filler bits [0..K]
    input  logic [5:0]                iteration_limit, // Max layered iterations (0..63)
    input  logic                      early_stop,      // 1 = stop when syn==0 (& CRC ok)
    input  logic                      force_full_rows, // 0 = active-row truncation, 1 = full M
    input  logic [1:0]                crc_mode,        // 0=NONE, 1=CHECK_24B, 2=DROP_24B
    // Channel LLR input stream (n_cb signed int8 LLRs, byte k at in_data[k*8 +: 8])
    input  logic                      in_valid,
    output logic                      in_ready,
    input  logic [IN_DATA_WIDTH-1:0]  in_data,
    // Decoded hard-bit output stream (K_out bits, ceil(K_out/OUT_DATA_WIDTH) beats)
    output logic                      out_valid,
    input  logic                      out_ready,
    output logic [OUT_DATA_WIDTH-1:0] out_data,
    output logic                      out_last,
    // Status & telemetry (held valid on done until next start)
    output logic                      busy,
    output logic                      done,
    output logic                      error,
    output logic                      converged,
    output logic                      crc_pass,
    output logic [5:0]                actual_iters,
    output logic [14:0]               syndrome_weight,
    output logic [5:0]                active_rows
);
    `include "nr_ldpc_dec_tables.svh"

    localparam int IN_BYTES      = IN_DATA_WIDTH / 8;                 // 32
    localparam int IN_B_LOG2     = $clog2(IN_BYTES);                  // 5
    localparam int IN_SLOTS      = 4;                                 // 4-entry 128-byte non-shifting ring FIFO
    localparam int OUT_DW_LOG2   = $clog2(OUT_DATA_WIDTH);            // 8
    localparam int OUT_BUF_W     = OUT_DATA_WIDTH + P;                // 320
    localparam int V_MAX_INT     = (1 << (W_V - 1)) - 1;              // 511 for W_V=10
    localparam int Q_W           = W_V + 1;                           // 11-bit signed extrinsic

    localparam logic signed [W_V-1:0] V_MAX_S = V_MAX_INT[W_V-1:0];
    localparam logic signed [W_V-1:0] V_MIN_S = -V_MAX_INT[W_V-1:0];

    localparam logic [1:0] GMODE_P1  = 2'd0;
    localparam logic [1:0] GMODE_P2  = 2'd1;
    localparam logic [1:0] GMODE_SYN = 2'd2;

    // ------------------------------------------------------------------------
    // Pure helper functions (0 DSPs, divider-free, synthesizable)
    // ------------------------------------------------------------------------
    function automatic logic [OUT_DATA_WIDTH-1:0] swizzle_out_word(
        input logic [OUT_DATA_WIDTH-1:0] w
    );
        logic [OUT_DATA_WIDTH-1:0] res;
        if (BIT_ORDER_MSB_IN_BYTE) begin
            for (int b = 0; b < OUT_DATA_WIDTH / 8; b++) begin
                for (int i = 0; i < 8; i++) begin
                    res[b*8 + i] = w[b*8 + (7 - i)];
                end
            end
        end else begin
            res = w;
        end
        return res;
    endfunction

    function automatic logic [3:0] decode_z(input logic [8:0] z_val);
        case (z_val)
            9'd2,  9'd4,  9'd8,  9'd16, 9'd32, 9'd64, 9'd128, 9'd256: decode_z = {1'b1, 3'd0};
            9'd3,  9'd6,  9'd12, 9'd24, 9'd48, 9'd96, 9'd192, 9'd384: decode_z = {1'b1, 3'd1};
            9'd5,  9'd10, 9'd20, 9'd40, 9'd80, 9'd160, 9'd320:        decode_z = {1'b1, 3'd2};
            9'd7,  9'd14, 9'd28, 9'd56, 9'd112, 9'd224:               decode_z = {1'b1, 3'd3};
            9'd9,  9'd18, 9'd36, 9'd72, 9'd144, 9'd288:               decode_z = {1'b1, 3'd4};
            9'd11, 9'd22, 9'd44, 9'd88, 9'd176, 9'd352:               decode_z = {1'b1, 3'd5};
            9'd13, 9'd26, 9'd52, 9'd104, 9'd208:                      decode_z = {1'b1, 3'd6};
            9'd15, 9'd30, 9'd60, 9'd120, 9'd240:                      decode_z = {1'b1, 3'd7};
            default:                                                  decode_z = {1'b0, 3'd0};
        endcase
    endfunction

    function automatic logic [8:0] mod_z_step(
        input logic [8:0] rem_in,
        input logic [8:0] z_val,
        input int         k
    );
        logic [15:0] sub;
        sub = {7'd0, z_val} << k;
        if ((sub[15:9] == 7'd0) && (rem_in >= sub[8:0])) begin
            return rem_in - sub[8:0];
        end else begin
            return rem_in;
        end
    endfunction

    function automatic logic [8:0] mod_z_k65(input logic [8:0] v, input logic [8:0] z_val);
        return mod_z_step(mod_z_step(v, z_val, 6), z_val, 5);
    endfunction

    function automatic logic [8:0] mod_z_k43(input logic [8:0] v, input logic [8:0] z_val);
        return mod_z_step(mod_z_step(v, z_val, 4), z_val, 3);
    endfunction

    function automatic logic [8:0] mod_z_k21(input logic [8:0] v, input logic [8:0] z_val);
        return mod_z_step(mod_z_step(v, z_val, 2), z_val, 1);
    endfunction

    function automatic logic [8:0] mod_z_k0(input logic [8:0] v, input logic [8:0] z_val);
        return mod_z_step(v, z_val, 0);
    endfunction

    function automatic logic [8:0] calc_v_addr(input logic [6:0] col_v, input logic [2:0] word_v);
        return ({col_v, 2'b00} + {1'b0, col_v, 1'b0}) + {6'd0, word_v};
    endfunction

    function automatic logic signed [W_V-1:0] clamp_ch_to_v(input logic signed [7:0] x);
        logic signed [7:0] c;
        c = (x == -8'sd128) ? -8'sd127 : x;
        return {{(W_V - 8){c[7]}}, c};
    endfunction

    function automatic logic signed [W_V-1:0] sat_v(input logic signed [W_V+1:0] x);
        if (x > $signed({2'b00, V_MAX_S})) begin
            return V_MAX_S;
        end else if (x < $signed({2'b11, V_MIN_S})) begin
            return V_MIN_S;
        end else begin
            return x[W_V-1:0];
        end
    endfunction

    function automatic logic [6:0] nms_scale_075(input logic [9:0] mag);
        logic [11:0] mag3;
        logic [9:0]  scaled;
        mag3   = {2'b00, mag} + {1'b0, mag, 1'b0};
        scaled = mag3[11:2];
        if (scaled > 10'd127) begin
            return 7'd127;
        end else begin
            return scaled[6:0];
        end
    endfunction

    function automatic logic [3:0] popcount8(input logic [7:0] v);
        return {3'd0, v[0]} + {3'd0, v[1]} + {3'd0, v[2]} + {3'd0, v[3]} +
               {3'd0, v[4]} + {3'd0, v[5]} + {3'd0, v[6]} + {3'd0, v[7]};
    endfunction

    // ------------------------------------------------------------------------
    // FSM & Configuration Registers
    // ------------------------------------------------------------------------
    typedef enum logic [4:0] {
        ST_IDLE         = 5'd0,
        ST_VAL          = 5'd25,
        ST_VAL1         = 5'd27,
        ST_PREP         = 5'd1,
        ST_CLEAR_PREP   = 5'd2,
        ST_LOAD         = 5'd3,
        ST_LOAD_DRAIN   = 5'd4,
        ST_FILLER_LOC   = 5'd5,
        ST_FILLER_CALC  = 5'd26,
        ST_FILLER_WR    = 5'd6,
        ST_FILLER_DRAIN = 5'd7,
        ST_START_DECODE = 5'd8,
        ST_SB_PREP      = 5'd9,
        ST_SB_WAIT      = 5'd10,
        ST_SB_LATCH     = 5'd11,
        ST_P1_RUN       = 5'd12,
        ST_P1_DRAIN     = 5'd13,
        ST_SB_FINAL     = 5'd14,
        ST_SB_C2V_WR    = 5'd15,
        ST_P2_RUN       = 5'd16,
        ST_P2_DRAIN     = 5'd17,
        ST_SYN_RUN      = 5'd18,
        ST_SYN_DRAIN    = 5'd19,
        ST_EVAL_STOP    = 5'd20,
        ST_CRC_RUN      = 5'd21,
        ST_CRC_WAIT     = 5'd22,
        ST_OUT_SETUP    = 5'd23,
        ST_OUT          = 5'd24
    } state_t;

    state_t state;

    logic        bg_reg;
    logic [8:0]  z_reg;
    logic        z_ok_r;
    logic [14:0] n_short_r;
    logic [2:0]  i_ls_reg;
    logic [5:0]  kb_reg;
    logic [5:0]  m_reg;
    logic [6:0]  n_full_reg;
    logic [13:0] k_bits_reg;
    logic [14:0] n_cb_reg;
    logic [13:0] n_filler_reg;
    logic [13:0] k_prime_reg;
    logic [13:0] k_out_reg;
    logic [5:0]  iter_limit_reg;
    logic        early_stop_reg;
    logic        force_full_reg;
    logic [1:0]  crc_mode_reg;
    logic [2:0]  num_sb_reg;
    logic [10:0] in_beats_total;
    logic [9:0]  out_beats_total;
    logic [8:0]  edge_start_reg;
    logic [8:0]  edge_end_reg;
    logic        prep_step;

    // Telemetry registers
    logic        converged_reg;
    logic        crc_pass_reg;
    logic [5:0]  actual_iters_reg;
    logic [14:0] syn_weight_reg;
    logic [5:0]  active_rows_reg;
    logic [5:0]  max_active_row;

    // ------------------------------------------------------------------------
    // ST_CLEAR_PREP: Unified v_mem Clear + 4-Stage Divider-Free mod_z Precomp
    // ------------------------------------------------------------------------
    logic [6:0]  clr_v_col;
    logic [2:0]  clr_v_sb;
    logic        clr_v_done;

    logic [8:0]  mod_edge_idx;
    logic        mod_issue_done;

    logic        f0_valid;
    logic [8:0]  f0_eidx;
    logic [4:0]  f0_col;
    logic [8:0]  f0_raw_shift;

    logic        f0b_valid;
    logic [8:0]  f0b_eidx;
    logic [4:0]  f0b_col;
    logic [8:0]  f0b_raw_shift;

    logic        f1_valid;
    logic [8:0]  f1_eidx;
    logic [4:0]  f1_col;
    logic [8:0]  f1_rem;

    logic        f2_valid;
    logic [8:0]  f2_eidx;
    logic [4:0]  f2_col;
    logic [8:0]  f2_rem;

    logic        f3_valid;
    logic [8:0]  f3_eidx;
    logic [4:0]  f3_col;
    logic [8:0]  f3_rem;

    logic        f3b_valid;
    logic [8:0]  f3b_eidx;
    logic [4:0]  f3b_col;
    logic [8:0]  f3b_eff_shift;

    // ------------------------------------------------------------------------
    // Unified Simple Dual-Port (1R/1W) M20K Memories (ALL 0-LUT FF Inputs!)
    // ------------------------------------------------------------------------
    // 1) Precomputed core-edge cache: 512 x 14-bit M20K ({col[4:0], eff_shift[8:0]})
    logic        g_advance;
    logic [8:0]  em_rd_addr_r;
    logic [13:0] edge_meta_rd_data;
    (* ramstyle = "M20K, no_rw_check" *) logic [13:0] edge_meta_mem [0:DEC_EDGE_STRIDE-1];
    always_ff @(posedge clk) begin
        if (f3b_valid) begin
            edge_meta_mem[f3b_eidx] <= {f3b_col, f3b_eff_shift};
        end
        if (g_advance) begin
            edge_meta_rd_data <= edge_meta_mem[em_rd_addr_r];
        end
    end

    // 2) Unified Variable (APP) RAM: 512 words x 64 lanes x W_V bits (64 M20Ks, 0 MLABs!)
    //    Driven EXCLUSIVELY from pure registered FFs (* maxfan = 16 *) -> 0 LUTs into all 64 M20Ks!
    (* maxfan = 16 *) logic                  v_wr_en_r;
    (* maxfan = 16 *) logic [8:0]            v_wr_addr_r;
    logic [P-1:0]                            v_wr_lane_en_r;
    logic signed [W_V-1:0]                   v_wr_data_r [0:P-1]; // No sync reset
    (* maxfan = 16 *) logic                  v_rd_en_r;
    (* maxfan = 16 *) logic [8:0]            v_rd_addr_r;
    logic signed [W_V-1:0]                   v_rd_data   [0:P-1];
    // (* preserve *) fabric FF stage decoupling ALL 64 M20K outputs from shifters/CRC/out
    (* preserve *) logic signed [W_V-1:0]    v_rd_pipe   [0:P-1]; // No sync reset

    generate
        for (genvar gp = 0; gp < P; gp++) begin : gen_v_mem_lane
            (* ramstyle = "M20K, no_rw_check" *) logic signed [W_V-1:0] mem [0:511];
            always_ff @(posedge clk) begin
                if (v_wr_en_r && v_wr_lane_en_r[gp]) begin
                    mem[v_wr_addr_r] <= v_wr_data_r[gp];
                end
                if (v_rd_en_r) begin
                    v_rd_data[gp] <= mem[v_rd_addr_r];
                end
            end
        end
    endgenerate

    // 3) Compressed C2V Check-Node State RAM: 512 words x (64 x 38 = 2432 bits) (61 M20Ks)
    logic             c2v_wr_en_r;
    logic [8:0]       c2v_wr_addr_r;
    logic [P*38-1:0]  c2v_wr_word_r; // No sync reset
    logic [8:0]       c2v_rd_addr_r;
    logic [P*38-1:0]  c2v_rd_word;

    (* ramstyle = "M20K, no_rw_check" *) logic [P*38-1:0] c2v_mem [0:511];
    always_ff @(posedge clk) begin
        if (c2v_wr_en_r) begin
            c2v_mem[c2v_wr_addr_r] <= c2v_wr_word_r;
        end
        c2v_rd_word <= c2v_mem[c2v_rd_addr_r];
    end

    // 4) Extrinsic Q Buffer (Pass 1 -> Pass 2): 32 words x (64 x 11 = 704 bits) (18 M20Ks)
    logic             q_wr_en_r;
    logic [4:0]       q_wr_addr_r;
    logic [P*Q_W-1:0] q_wr_word_r;   // No sync reset
    logic [4:0]       q_rd_addr_r;
    logic [P*Q_W-1:0] q_rd_word;

    (* ramstyle = "M20K, no_rw_check" *) logic [P*Q_W-1:0] q_buf_mem [0:31];
    always_ff @(posedge clk) begin
        if (q_wr_en_r) begin
            q_buf_mem[q_wr_addr_r] <= q_wr_word_r;
        end
        if (g_advance) begin
            q_rd_word <= q_buf_mem[q_rd_addr_r];
        end
    end

    // ------------------------------------------------------------------------
    // ST_LOAD: 4-Entry Non-Shifting Ring FIFO + 3-Stage Extractor (L0 -> L1 -> v_wr_*_r)
    // ------------------------------------------------------------------------
    logic [IN_DATA_WIDTH-1:0] in_ring [0:IN_SLOTS-1]; // No sync reset; written in-place, never shifted
    logic [1:0]  in_wptr;
    logic [1:0]  in_rptr;
    logic [2:0]  in_slots;
    logic [4:0]  in_pos;
    logic [10:0] in_beats_rcvd;
    logic        in_beats_done_r;
    logic [6:0]  load_col;
    logic [8:0]  load_elem;
    logic [8:0]  load_rem_col_r;
    logic [14:0] load_rem;
    logic        load_rem_nz_r;

    logic        l0_valid;
    logic [6:0]  l0_col;
    logic [2:0]  l0_word;
    logic [5:0]  l0_lane;
    logic [5:0]  l0_take;
    logic [2:0]  l0_fine_in;
    logic [7:0]  l0_bytes [0:38]; // No sync reset

    logic        l1_valid;
    logic [6:0]  l1_col;
    logic [2:0]  l1_word;
    logic [5:0]  l1_lane;
    logic [5:0]  l1_take;
    logic        l1_any_nz;
    logic signed [W_V-1:0] l1_lanes [0:P-1]; // No sync reset

    // Filler locator / writer state
    logic [13:0] fill_rem_loc;
    logic [5:0]  fill_col;
    logic [8:0]  fill_elem;
    logic [13:0] fill_rem_wr;
    logic [6:0]  fill_take_r;

    // ------------------------------------------------------------------------
    // Iteration / Row / Sub-Block Control & Pipelined Edge Geometry (GA -> GM -> G0 -> G1 -> G2 -> G3)
    // ------------------------------------------------------------------------
    logic [5:0]  iter_cnt;
    logic [5:0]  cur_row;
    logic [2:0]  cur_sb;
    logic [4:0]  cur_eslot;

    // Latched current-sub-block C2V state ((* preserve *) breaks c2v_mem Tco!)
    (* preserve *) logic [37:0] c2v_cur [0:P-1]; // No sync reset
    logic [9:0]  run_min1     [0:P-1]; // No sync reset
    logic [9:0]  run_min2     [0:P-1]; // No sync reset
    logic [4:0]  run_min1_idx [0:P-1]; // No sync reset
    logic [P-1:0] run_parity;
    logic [18:0] run_signs    [0:P-1]; // No sync reset

    // Finalized NMS scaled check state for current (row, sb)
    logic [6:0]  fin_min1_sc   [0:P-1]; // No sync reset
    logic [6:0]  fin_min2_sc   [0:P-1]; // No sync reset
    logic [18:0] fin_out_signs [0:P-1]; // No sync reset

    // Edge-Geometry Pipeline (GA: addr presented to edge_meta_mem -> GM: M20K out -> G0..G3)
    logic        ga_valid;
    logic [1:0]  ga_mode;
    logic        ga_is_ext;
    logic [6:0]  ga_ext_col;
    logic [4:0]  ga_eslot;
    logic [2:0]  ga_sb;
    logic [6:0]  ga_L_valid;
    logic        ga_first_edge;
    logic        ga_last_edge;

    logic        gm_valid;
    logic [1:0]  gm_mode;
    logic        gm_is_ext;
    logic [6:0]  gm_ext_col;
    logic [4:0]  gm_eslot;
    logic [2:0]  gm_sb;
    logic [6:0]  gm_L_valid;
    logic        gm_first_edge;
    logic        gm_last_edge;

    // (* preserve *) fabric registers breaking edge_meta_mem M20K Tco!
    logic                        g0_valid;
    logic [1:0]                  g0_mode;
    (* preserve *) logic [6:0]   g0_col_r;
    (* preserve *) logic [8:0]   g0_shift_r;
    logic [4:0]                  g0_eslot;
    logic [2:0]                  g0_sb;
    logic [6:0]                  g0_L_valid;
    logic                        g0_first_edge;
    logic                        g0_last_edge;

    logic        g1_valid;
    logic [1:0]  g1_mode;
    logic [8:0]  g1_col6;
    logic [8:0]  g1_base;
    logic [4:0]  g1_eslot;
    logic [6:0]  g1_L_valid;
    logic        g1_first_edge;
    logic        g1_last_edge;

    logic        g2_valid;
    logic [1:0]  g2_mode;
    logic [8:0]  g2_col6;
    logic [2:0]  g2_w0;
    logic [5:0]  g2_off0;
    logic [8:0]  g2_rem_z;
    logic [6:0]  g2_rem_w0;
    logic [6:0]  g2_len0;
    logic [4:0]  g2_eslot;
    logic [6:0]  g2_L_valid;
    logic        g2_first_edge;
    logic        g2_last_edge;
    // (* preserve *) fabric FF breaking q_buf_mem M20K Tco before VNU!
    (* preserve *) logic [P*Q_W-1:0] g2_q_pipe; // No sync reset

    logic        g3_valid;
    logic [1:0]  g3_mode;
    logic [8:0]  g3_col6;
    logic [2:0]  g3_w0;
    logic [5:0]  g3_off0;
    logic [5:0]  g3_rem_z_lo;
    logic [6:0]  g3_len0;
    logic [6:0]  g3_len1;
    logic [6:0]  g3_len2;
    logic [1:0]  g3_max_beat;
    logic [1:0]  g3_beat;
    logic [4:0]  g3_eslot;
    logic [6:0]  g3_L_valid;
    logic        g3_first_edge;
    logic        g3_last_edge;
    logic signed [W_V-1:0] g3_v_new [0:P-1]; // No sync reset

    // Forward Gather Pipeline after G3 (RA: v_rd_addr_r -> RM: M20K out -> RP: v_rd_pipe -> S0 -> S1 -> C0 -> C1)
    logic        ra_valid;
    logic        ra_is_syn;
    logic [1:0]  ra_beat;
    logic        ra_last_beat;
    logic [4:0]  ra_eslot;
    logic        ra_first_edge;
    logic        ra_last_edge;
    logic [6:0]  ra_L_valid;
    logic [5:0]  ra_sh;
    logic [5:0]  ra_dst_start;
    logic [6:0]  ra_seg_len;

    logic        rm_valid;
    logic        rm_is_syn;
    logic [1:0]  rm_beat;
    logic        rm_last_beat;
    logic [4:0]  rm_eslot;
    logic        rm_first_edge;
    logic        rm_last_edge;
    logic [6:0]  rm_L_valid;
    logic [5:0]  rm_sh;
    logic [5:0]  rm_dst_start;
    logic [6:0]  rm_seg_len;

    logic        rp_valid;
    logic        rp_is_syn;
    logic [1:0]  rp_beat;
    logic        rp_last_beat;
    logic [4:0]  rp_eslot;
    logic        rp_first_edge;
    logic        rp_last_edge;
    logic [6:0]  rp_L_valid;
    logic [5:0]  rp_sh;
    logic [5:0]  rp_dst_start;
    logic [6:0]  rp_seg_len;

    logic        s0_valid;
    logic        s0_is_syn;
    logic [1:0]  s0_beat;
    logic        s0_last_beat;
    logic [4:0]  s0_eslot;
    logic        s0_first_edge;
    logic        s0_last_edge;
    logic [6:0]  s0_L_valid;
    logic [2:0]  s0_fine_sh;
    logic [5:0]  s0_dst_start;
    logic [6:0]  s0_seg_len;
    logic signed [W_V-1:0] s0_v [0:P-1]; // No sync reset

    logic signed [W_V-1:0] v_asm [0:P-1]; // No sync reset

    // Pass 1 CNU stages C0 -> C1
    logic        c0_valid;
    logic [4:0]  c0_eslot;
    logic signed [W_V-1:0] c0_v   [0:P-1]; // No sync reset
    logic signed [7:0]     c0_old [0:P-1]; // Pre-extracted signed C2V msg in S0->C0 (no sync reset)
    logic signed [7:0]     g2_c_new [0:P-1]; // Pre-extracted signed C2V msg in G1->G2 (no sync reset)

    logic        c1_valid;
    logic [4:0]  c1_eslot;
    logic [9:0]  c1_mag [0:P-1]; // No sync reset
    logic [P-1:0] c1_sgn;

    // 2-Stage Pipelined Syndrome Popcount Accumulator
    logic [63:0] syn_acc;
    logic        syn_pop1_valid;
    logic [63:0] syn_lane_par;
    logic        syn_pop2_valid;
    logic [3:0]  syn_pop8 [0:7];
    logic [14:0] syn_weight_acc;

    // Pass 2 Inverse Scatter Pipeline: G3 -> W0 (Coarse 8:1) -> W1 (Fine 8:1 -> v_wr_*_r)
    logic        w0_valid;
    logic [1:0]  w0_beat;
    logic [8:0]  w0_v_addr;
    logic [2:0]  w0_fine_sh;
    logic [5:0]  w0_wr_start;
    logic [6:0]  w0_seg_len;
    logic signed [W_V-1:0] w0_v [0:P-1]; // No sync reset

    // ------------------------------------------------------------------------
    // CRC-24B Companion Instance (64 bits/cycle, fed from (* preserve *) v_rd_pipe!)
    // ------------------------------------------------------------------------
    logic        crc_init;
    logic        crc_in_valid;
    logic [63:0] crc_in_data;
    logic [6:0]  crc_in_nbits;
    logic        crc_in_last;
    logic        crc_out_valid;
    logic [23:0] crc_out_rem;

    nr_crc24b #(.DATA_WIDTH(64)) u_crc24b (
        .clk          (clk),
        .rst          (rst),
        .init         (crc_init),
        .in_valid     (crc_in_valid),
        .in_data      (crc_in_data),
        .in_bit_count (crc_in_nbits),
        .in_last      (crc_in_last),
        .crc_valid    (crc_out_valid),
        .crc_out      (crc_out_rem)
    );

    logic [4:0]  crc_col;
    logic [2:0]  crc_sb;
    logic [13:0] crc_rem_bits;
    logic        crc_m0_valid;
    logic [6:0]  crc_m0_nbits;
    logic        crc_m0_last;
    logic        crc_m1_valid;
    logic [6:0]  crc_m1_nbits;
    logic        crc_m1_last;
    logic        crc_s1_valid;
    logic [6:0]  crc_s1_nbits;
    logic        crc_s1_last;
    // Dedicated (* preserve *) fabric FF breaking M20K v_rd_pipe -> u_crc24b GF(2) matrix
    logic        crc_s2_valid;
    logic [6:0]  crc_s2_nbits;
    logic        crc_s2_last;
    (* preserve *) logic [63:0] crc_s2_data; // No sync reset

    // ------------------------------------------------------------------------
    // ST_OUT: Decoupled 8-Entry 64b Register FIFO + Position-Invariant Packer
    // ------------------------------------------------------------------------
    logic [OUT_BUF_W-1:0]   out_buf; // No sync reset
    logic [9:0]             out_fill;
    logic [9:0]             out_beats_sent;
    logic [4:0]             out_rd_col;
    logic [2:0]             out_rd_sb;
    logic [13:0]            out_rd_rem;
    logic                   out_rd_done;
    logic [OUT_DW_LOG2-1:0] out_plan_mod;

    // Decoupled M20K read pipeline for ST_OUT (never stalls v_mem!)
    logic        om0_valid;
    logic [6:0]  om0_nbits;
    logic        om0_last;
    logic        om1_valid;
    logic [6:0]  om1_nbits;
    logic        om1_last;
    logic        om2_valid;
    logic [6:0]  om2_nbits;
    logic        om2_last;

    logic [71:0] o_fifo [0:7]; // {last[0], nbits[6:0], hard64[63:0]}
    logic [3:0]  o_fifo_wptr;
    logic [3:0]  o_fifo_rptr;

    logic                  o1_valid;
    logic [6:0]            o1_nbits;
    logic [5:0]            o1_amt;
    logic                  o1_last_chunk;
    logic [OUT_BUF_W-1:0]  o1_vec; // No sync reset

    logic                  o2_valid;
    logic [6:0]            o2_nbits;
    logic [2:0]            o2_amt;
    logic                  o2_last_chunk;
    logic [OUT_BUF_W-1:0]  o2_vec; // No sync reset

    logic                  o3_valid;
    logic [6:0]            o3_nbits;
    logic                  o3_last_chunk;
    logic [OUT_BUF_W-1:0]  o3_vec; // No sync reset
    logic                  out_all_pushed;

    // ------------------------------------------------------------------------
    // Combinational Datapath & Control Signals (all <= 4 LUT levels!)
    // ------------------------------------------------------------------------
    logic [3:0]  z_dec_start;
    logic        z_ok_start;
    logic [2:0]  z_ils_start;
    logic [13:0] k_bits_start;
    logic [14:0] n_short_start;
    logic [14:0] n_cb_eff_start;
    logic        start_params_ok;

    // Row table lookups
    logic [8:0]  cur_row_start;
    logic [4:0]  cur_row_core_cnt;
    logic [4:0]  cur_row_deg;
    logic [8:0]  iss_sb_start;
    logic [8:0]  iss_rem_z_sb;
    logic [6:0]  iss_L_valid;

    // Geometry stage combinational helpers
    logic        g3_beat_last;
    logic [2:0]  g3_word_addr;
    logic [5:0]  g3_sh;
    logic [5:0]  g3_dst_start;
    logic [5:0]  g3_wr_start;
    logic [6:0]  g3_seg_len;
    logic [8:0]  g3_v_addr;

    // G2 -> G3 VNU combinational output
    logic signed [W_V-1:0] g2_v_new_comb [0:P-1];

    // ST_LOAD helpers (shallow 3-way parallel 6-bit min, zero 768-bit shift mux!)
    logic [5:0]  load_rem_col_c;
    logic [5:0]  load_rem_word_c;
    logic [5:0]  load_rem_tot_c;
    logic        load_c_le_w;
    logic        load_c_le_t;
    logic        load_w_le_t;
    logic [5:0]  load_take;
    logic [5:0]  in_need_bytes;
    logic        load_has_bytes;
    logic        load_extract_en;
    logic        load_push_in;
    logic        load_adv_slot;
    logic signed [W_V-1:0] l2_lanes [0:P-1];
    logic [P-1:0]          l2_lane_we;

    // Stage S1 assembly & C0 V2C combinational outputs
    logic signed [W_V-1:0] s1_v_asm_next [0:P-1];
    logic [63:0]           s1_edge_hard;
    logic [63:0]           s1_syn_next;
    logic [P*Q_W-1:0]      c0_q_word_comb;
    logic [9:0]            c0_mag_comb [0:P-1];
    logic [P-1:0]          c0_sgn_comb;

    // Stage W1 fine inverse shift combinational outputs
    logic signed [W_V-1:0] w1_v [0:P-1];
    logic [P-1:0]          w1_we;

    // Pipeline busy flags
    logic mod_pipe_busy;
    logic geo_pipe_busy;
    logic p1_pipe_busy;
    logic p2_pipe_busy;
    logic syn_pipe_busy;

    // ST_OUT helpers
    logic [3:0]            o_fifo_cnt;
    logic [3:0]            o_in_flight;
    logic                  o_issue_rd;
    logic [6:0]            o_rd_nbits;
    logic                  o_fifo_pop;
    logic [71:0]           o_fifo_head;
    logic [63:0]           om2_masked64;
    logic                  pop_out_beat;
    logic [9:0]            fill_after_pop;
    logic [OUT_BUF_W-1:0]  buf_after_pop;
    logic                  can_push_out;
    logic                  o_pipe_en;

    always_comb begin
        // --------------------------------------------------------------------
        // Registered-input parameter validation in ST_VAL (0 DSPs, 0 LUTs on start!)
        // --------------------------------------------------------------------
        z_dec_start = decode_z(z_reg);
        z_ok_start  = z_dec_start[3];
        z_ils_start = z_dec_start[2:0];
        if (bg_reg) begin
            k_bits_start  = ({5'd0, z_reg} << 4) + ({5'd0, z_reg} << 2) + ({5'd0, z_reg} << 1); // 22 * z
            n_short_start = ({6'd0, z_reg} << 6) + ({6'd0, z_reg} << 1);                        // 66 * z
        end else begin
            k_bits_start  = ({5'd0, z_reg} << 3) + ({5'd0, z_reg} << 1);                        // 10 * z
            n_short_start = ({6'd0, z_reg} << 5) + ({6'd0, z_reg} << 4) + ({6'd0, z_reg} << 1); // 50 * z
        end
        n_cb_eff_start  = (n_cb_reg == 15'd0) ? n_short_r : n_cb_reg;
        start_params_ok = z_ok_r &&
                          (n_cb_eff_start != 15'd0) && (n_cb_eff_start <= n_short_r) &&
                          (n_filler_reg <= k_bits_reg) &&
                          (crc_mode_reg != 2'd3) &&
                          ((crc_mode_reg == 2'd0) || ((k_bits_reg - n_filler_reg) >= 14'd24));

        // Status & telemetry
        busy            = (state != ST_IDLE);
        converged       = converged_reg;
        crc_pass        = crc_pass_reg;
        actual_iters    = actual_iters_reg;
        syndrome_weight = syn_weight_reg;
        active_rows     = active_rows_reg;

        mod_pipe_busy = f0_valid || f0b_valid || f1_valid || f2_valid || f3_valid || f3b_valid;
        geo_pipe_busy = ga_valid || gm_valid || g0_valid || g1_valid || g2_valid || g3_valid;
        p1_pipe_busy  = geo_pipe_busy || ra_valid || rm_valid || rp_valid || s0_valid || c0_valid || c1_valid || q_wr_en_r;
        p2_pipe_busy  = geo_pipe_busy || w0_valid || v_wr_en_r;
        syn_pipe_busy = geo_pipe_busy || ra_valid || rm_valid || rp_valid || s0_valid || syn_pop1_valid || syn_pop2_valid;

        // --------------------------------------------------------------------
        // Current Row Table Lookup & Geometry Pipeline Control
        // --------------------------------------------------------------------
        cur_row_start    = bg_reg ? DEC_BG1_ROW_START[cur_row]    : DEC_BG2_ROW_START[cur_row];
        cur_row_core_cnt = bg_reg ? DEC_BG1_ROW_CORE_CNT[cur_row] : DEC_BG2_ROW_CORE_CNT[cur_row];
        cur_row_deg      = cur_row_core_cnt + ((cur_row >= 6'd4) ? 5'd1 : 5'd0);

        iss_sb_start = {cur_sb, 6'd0};
        iss_rem_z_sb = z_reg - iss_sb_start;
        iss_L_valid  = (iss_rem_z_sb >= 9'd64) ? 7'd64 : iss_rem_z_sb[6:0];

        g3_beat_last = (g3_beat == g3_max_beat);
        g_advance    = (!g3_valid) || g3_beat_last;

        // Stage G3: Ultra-shallow 3:1 beat selection + 9-bit col6 + word_addr (<=3 LUTs!)
        g3_word_addr = g3_w0;
        g3_sh        = g3_off0;
        g3_dst_start = 6'd0;
        g3_wr_start  = g3_off0;
        g3_seg_len   = g3_len0;
        if (g3_beat == 2'd1) begin
            if (g3_len1 != 7'd0) begin
                g3_word_addr = g3_w0 + 3'd1;
                g3_sh        = g3_len0[5:0];
                g3_dst_start = g3_len0[5:0];
                g3_wr_start  = 6'd0;
                g3_seg_len   = g3_len1;
            end else begin
                g3_word_addr = 3'd0;
                g3_sh        = g3_rem_z_lo;
                g3_dst_start = g3_rem_z_lo;
                g3_wr_start  = 6'd0;
                g3_seg_len   = g3_len2;
            end
        end else if (g3_beat == 2'd2) begin
            g3_word_addr = 3'd0;
            g3_sh        = g3_rem_z_lo;
            g3_dst_start = g3_rem_z_lo;
            g3_wr_start  = 6'd0;
            g3_seg_len   = g3_len2;
        end
        g3_v_addr = g3_col6 + {6'd0, g3_word_addr};

        // Pass 2 Stage G2 -> G3: 64-lane VNU Add + Sat10 from pure FF g2_q_pipe + g2_c_new!
        for (int p = 0; p < P; p++) begin
            logic signed [Q_W-1:0] q_val;
            logic signed [W_V+1:0] v_sum;

            q_val            = g2_q_pipe[p * Q_W +: Q_W];
            v_sum            = {q_val[Q_W-1], q_val} + {{(W_V + 2 - 8){g2_c_new[p][7]}}, g2_c_new[p]};
            g2_v_new_comb[p] = sat_v(v_sum);
        end

        // --------------------------------------------------------------------
        // ST_LOAD 4-Slot Non-Shifting Ring FIFO & Shallow 3-Way Parallel Extractor
        // --------------------------------------------------------------------
        in_ready        = (state == ST_LOAD) && !in_beats_done_r && (in_slots < IN_SLOTS[2:0]);
        load_push_in    = in_valid && in_ready;

        // Clamp each of the 3 bounds to [1..32] independently in 1 LUT level
        load_rem_col_c  = (load_rem_col_r[8:5] != 4'd0) ? 6'd32 : {1'b0, load_rem_col_r[4:0]};
        load_rem_word_c = (!load_elem[5] || (load_elem[4:0] == 5'd0))
                        ? 6'd32
                        : (6'd32 - {1'b0, load_elem[4:0]});
        load_rem_tot_c  = (load_rem[14:5] != 10'd0) ? 6'd32 : {1'b0, load_rem[4:0]};

        // 3-way parallel 6-bit minimum (1 carry chain + 3:1 mux)
        load_c_le_w = (load_rem_col_c  <= load_rem_word_c);
        load_c_le_t = (load_rem_col_c  <= load_rem_tot_c);
        load_w_le_t = (load_rem_word_c <= load_rem_tot_c);
        if (load_c_le_w && load_c_le_t) begin
            load_take = load_rem_col_c;
        end else if (!load_c_le_w && load_w_le_t) begin
            load_take = load_rem_word_c;
        end else begin
            load_take = load_rem_tot_c;
        end

        // in_pos in [0..31], load_take in [1..32] -> in_need_bytes in [1..63] (6 bits!)
        in_need_bytes   = {1'b0, in_pos} + load_take;
        load_has_bytes  = (in_slots >= 3'd2) ||
                          ((in_slots == 3'd1) && (!in_need_bytes[5] || (in_need_bytes[4:0] == 5'd0))) ||
                          (in_beats_done_r && (in_slots != 3'd0));
        load_extract_en = (state == ST_LOAD) && load_rem_nz_r && load_has_bytes;
        load_adv_slot   = load_extract_en && in_need_bytes[5];

        for (int p = 0; p < P; p++) begin
            l2_lanes[p]   = (p >= int'(l1_lane[2:0])) ? l1_lanes[p - int'(l1_lane[2:0])] : '0;
            l2_lane_we[p] = (p >= int'(l1_lane)) && (p < int'({1'b0, l1_lane} + {1'b0, l1_take}));
        end

        // --------------------------------------------------------------------
        // Stage S1: Fine 8:1 Forward Barrel Shift + Merge into v_asm
        // --------------------------------------------------------------------
        for (int p = 0; p < P; p++) begin
            logic signed [W_V-1:0] fine_val;
            if (s0_beat == 2'd0) begin
                fine_val         = (p + int'(s0_fine_sh) < P) ? s0_v[p + int'(s0_fine_sh)] : '0;
                s1_v_asm_next[p] = (p < int'(s0_seg_len)) ? fine_val : '0;
            end else begin
                fine_val = (p >= int'(s0_fine_sh)) ? s0_v[p - int'(s0_fine_sh)] : '0;
                if ((p >= int'(s0_dst_start)) && (p < int'({1'b0, s0_dst_start} + s0_seg_len))) begin
                    s1_v_asm_next[p] = fine_val;
                end else begin
                    s1_v_asm_next[p] = v_asm[p];
                end
            end
            s1_edge_hard[p] = (p < int'(s0_L_valid)) ? s1_v_asm_next[p][W_V-1] : 1'b0;
        end
        s1_syn_next = s0_first_edge ? s1_edge_hard : (syn_acc ^ s1_edge_hard);

        // --------------------------------------------------------------------
        // Stage C0: 64-Lane V2C Subtract (from pre-extracted c0_old!) -> q_wr_word_r & c1_*
        // --------------------------------------------------------------------
        c0_q_word_comb = '0;
        for (int p = 0; p < P; p++) begin
            logic signed [Q_W-1:0] q_val;
            logic signed [Q_W-1:0] q_neg;

            q_val = {c0_v[p][W_V-1], c0_v[p]} - {{(Q_W - 8){c0_old[p][7]}}, c0_old[p]};
            q_neg = -q_val;

            c0_mag_comb[p]                   = q_val[Q_W-1] ? q_neg[9:0] : q_val[9:0];
            c0_sgn_comb[p]                   = q_val[Q_W-1];
            c0_q_word_comb[p * Q_W +: Q_W]   = q_val;
        end

        // --------------------------------------------------------------------
        // Pass 2 Stage W1: Fine 8:1 Inverse Barrel Shift -> Registered into v_wr_*_r
        // --------------------------------------------------------------------
        for (int p = 0; p < P; p++) begin
            if (w0_beat == 2'd0) begin
                w1_v[p]  = (p >= int'(w0_fine_sh)) ? w0_v[p - int'(w0_fine_sh)] : '0;
                w1_we[p] = (p >= int'(w0_wr_start)) && (p < int'({1'b0, w0_wr_start} + w0_seg_len));
            end else begin
                w1_v[p]  = (p + int'(w0_fine_sh) < P) ? w0_v[p + int'(w0_fine_sh)] : '0;
                w1_we[p] = (p < int'(w0_seg_len));
            end
        end

        // --------------------------------------------------------------------
        // CRC-24B Companion Feeder (from dedicated local fabric FF crc_s2_data!)
        // --------------------------------------------------------------------
        crc_init     = (state == ST_EVAL_STOP);
        crc_in_valid = crc_s2_valid;
        crc_in_nbits = crc_s2_nbits;
        crc_in_last  = crc_s2_last;
        crc_in_data  = crc_s2_data;

        // --------------------------------------------------------------------
        // ST_OUT Decoupled 8-Entry 64b FIFO & Position-Invariant Packer Control
        // --------------------------------------------------------------------
        o_fifo_cnt  = o_fifo_wptr - o_fifo_rptr;
        o_in_flight = o_fifo_cnt + {3'd0, om0_valid} + {3'd0, om1_valid} + {3'd0, om2_valid};
        o_issue_rd  = (state == ST_OUT) && !out_rd_done && (o_in_flight < 4'd8);

        begin
            logic [8:0] rem_col_o;
            logic [6:0] rem_col_cap;
            rem_col_o   = z_reg - {out_rd_sb, 6'd0};
            rem_col_cap = (rem_col_o >= 9'd64) ? 7'd64 : rem_col_o[6:0];
            o_rd_nbits  = (out_rd_rem < {7'd0, rem_col_cap}) ? out_rd_rem[6:0] : rem_col_cap;
        end

        om2_masked64 = 64'd0;
        for (int p = 0; p < P; p++) begin
            om2_masked64[p] = (p < int'(om2_nbits)) ? v_rd_pipe[p][W_V-1] : 1'b0;
        end

        out_valid = (state == ST_OUT) &&
                    ((out_fill >= OUT_DATA_WIDTH[9:0]) ||
                     (out_all_pushed && (out_fill != 10'd0)));
        out_last  = out_valid && ((out_beats_sent + 10'd1) == out_beats_total);
        out_data  = swizzle_out_word(out_buf[OUT_DATA_WIDTH-1:0]);

        pop_out_beat   = out_valid && out_ready;
        fill_after_pop = pop_out_beat
                       ? ((out_fill >= OUT_DATA_WIDTH[9:0]) ? (out_fill - OUT_DATA_WIDTH[9:0]) : 10'd0)
                       : out_fill;
        buf_after_pop  = pop_out_beat
                       ? {{OUT_DATA_WIDTH{1'b0}}, out_buf[OUT_BUF_W-1:OUT_DATA_WIDTH]}
                       : out_buf;

        can_push_out = (state == ST_OUT) && (!out_valid || out_ready) && (fill_after_pop < OUT_DATA_WIDTH[9:0]);
        o_pipe_en    = (state == ST_OUT) && (!o3_valid || can_push_out);
        o_fifo_pop   = o_pipe_en && (o_fifo_cnt != 4'd0);
        o_fifo_head  = o_fifo[o_fifo_rptr[2:0]];
    end

    // ------------------------------------------------------------------------
    // Wide Datapath & (* preserve *) M20K-Boundary Registers (NO sync reset!)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        // (* preserve *) fabric FF on ALL 64 v_mem M20K outputs (0 LUTs after M20K!)
        if (rm_valid || crc_m1_valid || om1_valid) begin
            for (int p = 0; p < P; p++) begin
                v_rd_pipe[p] <= v_rd_data[p];
            end
        end
        // Dedicated 64-bit fabric FF stage breaking M20K -> u_crc24b GF(2) matrix
        if (crc_s1_valid) begin
            for (int p = 0; p < P; p++) begin
                crc_s2_data[p] <= v_rd_pipe[p][W_V-1];
            end
        end

        // Registered v_wr_data_r driving ALL 64 v_mem M20K write ports (0 LUTs into M20K!)
        if (state == ST_CLEAR_PREP && !clr_v_done) begin
            for (int p = 0; p < P; p++) begin
                v_wr_data_r[p] <= '0;
            end
        end else if (l1_valid) begin
            for (int p = 0; p < P; p++) begin
                v_wr_data_r[p] <= l2_lanes[p];
            end
        end else if (state == ST_FILLER_WR) begin
            for (int p = 0; p < P; p++) begin
                v_wr_data_r[p] <= V_MAX_S;
            end
        end else if (w0_valid) begin
            for (int p = 0; p < P; p++) begin
                v_wr_data_r[p] <= w1_v[p];
            end
        end

        // ST_LOAD 4-Slot Ring FIFO (in-place write, zero shift) & Free-Running L0 Extraction
        if (load_push_in) begin
            in_ring[in_wptr] <= in_data;
        end
        begin
            logic [IN_DATA_WIDTH-1:0]   slot0;
            logic [IN_DATA_WIDTH-1:0]   slot1;
            logic [2*IN_DATA_WIDTH-1:0] pair_bytes;
            slot0      = in_ring[in_rptr];
            slot1      = in_ring[in_rptr + 2'd1];
            pair_bytes = {slot1, slot0};
            // Downstream L1 is gated by l0_valid <= load_extract_en, so l0_bytes needs NO enable!
            for (int k = 0; k < 39; k++) begin
                case (in_pos[4:3])
                    2'd0: l0_bytes[k] <= pair_bytes[(k +  0)*8 +: 8];
                    2'd1: l0_bytes[k] <= pair_bytes[(k +  8)*8 +: 8];
                    2'd2: l0_bytes[k] <= pair_bytes[(k + 16)*8 +: 8];
                    2'd3: l0_bytes[k] <= pair_bytes[(k + 24)*8 +: 8];
                endcase
            end
        end
        if (l0_valid) begin
            logic signed [W_V-1:0] aligned32 [0:31];
            logic any_nz;
            any_nz = 1'b0;
            for (int k = 0; k < 32; k++) begin
                logic signed [7:0] raw_b;
                raw_b        = l0_bytes[k + int'(l0_fine_in)];
                aligned32[k] = clamp_ch_to_v(raw_b);
                if ((k < int'(l0_take)) && (raw_b != 8'sd0)) begin
                    any_nz = 1'b1;
                end
            end
            l1_any_nz <= any_nz;
            for (int p = 0; p < P; p++) begin
                int src_idx;
                src_idx = p - int'({l0_lane[5:3], 3'd0});
                l1_lanes[p] <= ((src_idx >= 0) && (src_idx < 32)) ? aligned32[src_idx] : '0;
            end
        end

        // Latch compressed C2V state into (* preserve *) c2v_cur & init CNU accumulators
        if (state == ST_SB_LATCH) begin
            for (int p = 0; p < P; p++) begin
                c2v_cur[p]      <= c2v_rd_word[p * 38 +: 38];
                run_min1[p]     <= 10'd1023;
                run_min2[p]     <= 10'd1023;
                run_min1_idx[p] <= 5'd31;
                run_signs[p]    <= 19'd0;
            end
        end

        // (* preserve *) fabric FF stages for edge_meta_mem & q_buf_mem outputs
        if (g_advance) begin
            if (gm_valid) begin
                g0_col_r   <= gm_is_ext ? gm_ext_col : {2'b00, edge_meta_rd_data[13:9]};
                g0_shift_r <= gm_is_ext ? 9'd0       : edge_meta_rd_data[8:0];
            end
            if (g1_valid && (g1_mode == GMODE_P2)) begin
                g2_q_pipe <= q_rd_word;
                for (int p = 0; p < P; p++) begin
                    logic [6:0] u_new;
                    logic       s_new;
                    u_new       = (g1_eslot == run_min1_idx[p]) ? fin_min2_sc[p] : fin_min1_sc[p];
                    s_new       = fin_out_signs[p][g1_eslot];
                    g2_c_new[p] <= s_new ? -$signed({1'b0, u_new}) : $signed({1'b0, u_new});
                end
            end
            if (g2_valid && (g2_mode == GMODE_P2)) begin
                for (int p = 0; p < P; p++) begin
                    g3_v_new[p] <= g2_v_new_comb[p];
                end
            end
        end

        // Single Coarse 8:1 Forward Barrel Shifter (RP -> S0, from pure FF v_rd_pipe!)
        if (rp_valid) begin
            for (int p = 0; p < P; p++) begin
                if (rp_beat == 2'd0) begin
                    int idx;
                    idx     = p + int'({rp_sh[5:3], 3'd0});
                    s0_v[p] <= (idx < P) ? v_rd_pipe[idx] : '0;
                end else begin
                    int idx;
                    idx     = p - int'({rp_sh[5:3], 3'd0});
                    s0_v[p] <= (idx >= 0) ? v_rd_pipe[idx] : '0;
                end
            end
        end

        // Stage S0 -> S1: Merge into v_asm & feed C0 or Syndrome accumulator
        if (s0_valid) begin
            for (int p = 0; p < P; p++) begin
                v_asm[p] <= s1_v_asm_next[p];
            end
            if (s0_last_beat) begin
                if (s0_is_syn) begin
                    syn_acc <= s1_syn_next;
                    if (s0_last_edge) begin
                        syn_lane_par <= s1_syn_next;
                    end
                end else begin
                    for (int p = 0; p < P; p++) begin
                        logic [6:0] u_old;
                        logic       s_old;
                        c0_v[p] <= s1_v_asm_next[p];
                        if (iter_cnt == 6'd1) begin
                            c0_old[p] <= 8'sd0;
                        end else begin
                            u_old     = (s0_eslot == c2v_cur[p][23:19]) ? c2v_cur[p][30:24] : c2v_cur[p][37:31];
                            s_old     = c2v_cur[p][s0_eslot];
                            c0_old[p] <= s_old ? -$signed({1'b0, u_old}) : $signed({1'b0, u_old});
                        end
                    end
                end
            end
        end

        // Stage C0 -> C1 & Registered q_buf_mem Write Data (0 LUTs into q_buf_mem!)
        if (c0_valid) begin
            q_wr_word_r <= c0_q_word_comb;
            for (int p = 0; p < P; p++) begin
                c1_mag[p] <= c0_mag_comb[p];
            end
            c1_sgn <= c0_sgn_comb;
        end

        // Stage C1: Running 64-lane Min1/Min2/Idx/Sign Update
        if (c1_valid) begin
            for (int p = 0; p < P; p++) begin
                if (c1_mag[p] < run_min1[p]) begin
                    run_min2[p]     <= run_min1[p];
                    run_min1[p]     <= c1_mag[p];
                    run_min1_idx[p] <= c1_eslot;
                end else if (c1_mag[p] < run_min2[p]) begin
                    run_min2[p]     <= c1_mag[p];
                end
                run_signs[p][c1_eslot] <= c1_sgn[p];
            end
        end

        // Finalize Sub-Block: NMS alpha=0.75 Scaling & Registered c2v_wr_word_r (0 LUTs into c2v_mem!)
        if (state == ST_SB_FINAL) begin
            for (int p = 0; p < P; p++) begin
                logic [6:0]  m1s;
                logic [6:0]  m2s;
                logic [18:0] osgn;
                m1s  = nms_scale_075(run_min1[p]);
                m2s  = nms_scale_075(run_min2[p]);
                osgn = run_signs[p] ^ {19{run_parity[p]}};
                fin_min1_sc[p]   <= m1s;
                fin_min2_sc[p]   <= m2s;
                fin_out_signs[p] <= osgn;
                c2v_wr_word_r[p * 38 +: 38] <= {m1s, m2s, run_min1_idx[p], osgn};
            end
        end

        // Pass 2 Stage G3 -> W0: Single Coarse 8:1 Inverse Barrel Shifter from pure FF g3_v_new!
        if (g3_valid && (g3_mode == GMODE_P2)) begin
            for (int p = 0; p < P; p++) begin
                if (g3_beat == 2'd0) begin
                    int idx;
                    idx     = p - int'({g3_sh[5:3], 3'd0});
                    w0_v[p] <= (idx >= 0) ? g3_v_new[idx] : '0;
                end else begin
                    int idx;
                    idx     = p + int'({g3_sh[5:3], 3'd0});
                    w0_v[p] <= (idx < P) ? g3_v_new[idx] : '0;
                end
            end
        end

        // 2-Stage Pipelined Syndrome Popcount (Stage 1: 8 x 8-bit popcounts)
        if (syn_pop1_valid) begin
            for (int k = 0; k < 8; k++) begin
                syn_pop8[k] <= popcount8(syn_lane_par[k*8 +: 8]);
            end
        end

        // ST_OUT 8-entry 64b FIFO & 3-stage streaming shifter (O1 -> O2 -> O3) + out_buf
        if (om2_valid) begin
            o_fifo[o_fifo_wptr[2:0]] <= {om2_last, om2_nbits, om2_masked64};
        end
        if (state == ST_OUT_SETUP) begin
            out_buf <= '0;
        end else if (state == ST_OUT) begin
            if (o_pipe_en) begin
                if (o_fifo_pop) begin
                    o1_vec <= {{OUT_DATA_WIDTH{1'b0}}, o_fifo_head[63:0]} << {out_plan_mod[7:6], 6'd0};
                end
                if (o1_valid) begin
                    o2_vec <= o1_vec << {o1_amt[5:3], 3'd0};
                end
                if (o2_valid) begin
                    o3_vec <= o2_vec << o2_amt[2:0];
                end
            end
            if (pop_out_beat && out_last) begin
                out_buf <= '0;
            end else if (o3_valid && can_push_out) begin
                out_buf <= buf_after_pop | o3_vec;
            end else if (pop_out_beat) begin
                out_buf <= buf_after_pop;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Control FSM & Compact Metadata Registers (compact synchronous reset)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state            <= ST_IDLE;
            done             <= 1'b0;
            error            <= 1'b0;
            bg_reg           <= 1'b1;
            z_reg            <= 9'd2;
            z_ok_r           <= 1'b0;
            n_short_r        <= 15'd0;
            i_ls_reg         <= 3'd0;
            kb_reg           <= 6'd22;
            m_reg            <= 6'd46;
            n_full_reg       <= 7'd68;
            k_bits_reg       <= 14'd0;
            n_cb_reg         <= 15'd0;
            n_filler_reg     <= 14'd0;
            k_prime_reg      <= 14'd0;
            k_out_reg        <= 14'd0;
            iter_limit_reg   <= 6'd0;
            early_stop_reg   <= 1'b1;
            force_full_reg   <= 1'b0;
            crc_mode_reg     <= 2'd0;
            num_sb_reg       <= 3'd1;
            in_beats_total   <= 11'd0;
            out_beats_total  <= 10'd0;
            edge_start_reg   <= 9'd0;
            edge_end_reg     <= 9'd0;
            prep_step        <= 1'b0;
            converged_reg    <= 1'b0;
            crc_pass_reg     <= 1'b0;
            actual_iters_reg <= 6'd0;
            syn_weight_reg   <= 15'd0;
            active_rows_reg  <= 6'd4;
            max_active_row   <= 6'd4;
            clr_v_col        <= 7'd0;
            clr_v_sb         <= 3'd0;
            clr_v_done       <= 1'b0;
            mod_edge_idx     <= 9'd0;
            mod_issue_done   <= 1'b0;
            f0_valid         <= 1'b0;
            f0_eidx          <= 9'd0;
            f0_col           <= 5'd0;
            f0_raw_shift     <= 9'd0;
            f0b_valid        <= 1'b0;
            f0b_eidx         <= 9'd0;
            f0b_col          <= 5'd0;
            f0b_raw_shift    <= 9'd0;
            f1_valid         <= 1'b0;
            f1_eidx          <= 9'd0;
            f1_col           <= 5'd0;
            f1_rem           <= 9'd0;
            f2_valid         <= 1'b0;
            f2_eidx          <= 9'd0;
            f2_col           <= 5'd0;
            f2_rem           <= 9'd0;
            f3_valid         <= 1'b0;
            f3_eidx          <= 9'd0;
            f3_col           <= 5'd0;
            f3_rem           <= 9'd0;
            f3b_valid        <= 1'b0;
            f3b_eidx         <= 9'd0;
            f3b_col          <= 5'd0;
            f3b_eff_shift    <= 9'd0;
            em_rd_addr_r     <= 9'd0;
            v_wr_en_r        <= 1'b0;
            v_wr_addr_r      <= 9'd0;
            v_wr_lane_en_r   <= '0;
            v_rd_en_r        <= 1'b0;
            v_rd_addr_r      <= 9'd0;
            c2v_wr_en_r      <= 1'b0;
            c2v_wr_addr_r    <= 9'd0;
            c2v_rd_addr_r    <= 9'd0;
            q_wr_en_r        <= 1'b0;
            q_wr_addr_r      <= 5'd0;
            q_rd_addr_r      <= 5'd0;
            in_wptr          <= 2'd0;
            in_rptr          <= 2'd0;
            in_slots         <= 3'd0;
            in_pos           <= 5'd0;
            in_beats_rcvd    <= 11'd0;
            in_beats_done_r  <= 1'b0;
            load_col         <= 7'd2;
            load_elem        <= 9'd0;
            load_rem_col_r   <= 9'd0;
            load_rem         <= 15'd0;
            load_rem_nz_r    <= 1'b0;
            l0_valid         <= 1'b0;
            l0_col           <= 7'd0;
            l0_word          <= 3'd0;
            l0_lane          <= 6'd0;
            l0_take          <= 6'd0;
            l0_fine_in       <= 3'd0;
            l1_valid         <= 1'b0;
            l1_col           <= 7'd0;
            l1_word          <= 3'd0;
            l1_lane          <= 6'd0;
            l1_take          <= 6'd0;
            fill_rem_loc     <= 14'd0;
            fill_col         <= 6'd0;
            fill_elem        <= 9'd0;
            fill_rem_wr      <= 14'd0;
            fill_take_r      <= 7'd0;
            iter_cnt         <= 6'd0;
            cur_row          <= 6'd0;
            cur_sb           <= 3'd0;
            cur_eslot        <= 5'd0;
            run_parity       <= '0;
            ga_valid         <= 1'b0;
            ga_mode          <= GMODE_P1;
            ga_is_ext        <= 1'b0;
            ga_ext_col       <= 7'd0;
            ga_eslot         <= 5'd0;
            ga_sb            <= 3'd0;
            ga_L_valid       <= 7'd0;
            ga_first_edge    <= 1'b0;
            ga_last_edge     <= 1'b0;
            gm_valid         <= 1'b0;
            gm_mode          <= GMODE_P1;
            gm_is_ext        <= 1'b0;
            gm_ext_col       <= 7'd0;
            gm_eslot         <= 5'd0;
            gm_sb            <= 3'd0;
            gm_L_valid       <= 7'd0;
            gm_first_edge    <= 1'b0;
            gm_last_edge     <= 1'b0;
            g0_valid         <= 1'b0;
            g0_mode          <= GMODE_P1;
            g0_eslot         <= 5'd0;
            g0_sb            <= 3'd0;
            g0_L_valid       <= 7'd0;
            g0_first_edge    <= 1'b0;
            g0_last_edge     <= 1'b0;
            g1_valid         <= 1'b0;
            g1_mode          <= GMODE_P1;
            g1_col6          <= 9'd0;
            g1_base          <= 9'd0;
            g1_eslot         <= 5'd0;
            g1_L_valid       <= 7'd0;
            g1_first_edge    <= 1'b0;
            g1_last_edge     <= 1'b0;
            g2_valid         <= 1'b0;
            g2_mode          <= GMODE_P1;
            g2_col6          <= 9'd0;
            g2_w0            <= 3'd0;
            g2_off0          <= 6'd0;
            g2_rem_z         <= 9'd0;
            g2_rem_w0        <= 7'd0;
            g2_len0          <= 7'd0;
            g2_eslot         <= 5'd0;
            g2_L_valid       <= 7'd0;
            g2_first_edge    <= 1'b0;
            g2_last_edge     <= 1'b0;
            g3_valid         <= 1'b0;
            g3_mode          <= GMODE_P1;
            g3_col6          <= 9'd0;
            g3_w0            <= 3'd0;
            g3_off0          <= 6'd0;
            g3_rem_z_lo      <= 6'd0;
            g3_len0          <= 7'd0;
            g3_len1          <= 7'd0;
            g3_len2          <= 7'd0;
            g3_max_beat      <= 2'd0;
            g3_beat          <= 2'd0;
            g3_eslot         <= 5'd0;
            g3_L_valid       <= 7'd0;
            g3_first_edge    <= 1'b0;
            g3_last_edge     <= 1'b0;
            ra_valid         <= 1'b0;
            ra_is_syn        <= 1'b0;
            ra_beat          <= 2'd0;
            ra_last_beat     <= 1'b0;
            ra_eslot         <= 5'd0;
            ra_first_edge    <= 1'b0;
            ra_last_edge     <= 1'b0;
            ra_L_valid       <= 7'd0;
            ra_sh            <= 6'd0;
            ra_dst_start     <= 6'd0;
            ra_seg_len       <= 7'd0;
            rm_valid         <= 1'b0;
            rm_is_syn        <= 1'b0;
            rm_beat          <= 2'd0;
            rm_last_beat     <= 1'b0;
            rm_eslot         <= 5'd0;
            rm_first_edge    <= 1'b0;
            rm_last_edge     <= 1'b0;
            rm_L_valid       <= 7'd0;
            rm_sh            <= 6'd0;
            rm_dst_start     <= 6'd0;
            rm_seg_len       <= 7'd0;
            rp_valid         <= 1'b0;
            rp_is_syn        <= 1'b0;
            rp_beat          <= 2'd0;
            rp_last_beat     <= 1'b0;
            rp_eslot         <= 5'd0;
            rp_first_edge    <= 1'b0;
            rp_last_edge     <= 1'b0;
            rp_L_valid       <= 7'd0;
            rp_sh            <= 6'd0;
            rp_dst_start     <= 6'd0;
            rp_seg_len       <= 7'd0;
            s0_valid         <= 1'b0;
            s0_is_syn        <= 1'b0;
            s0_beat          <= 2'd0;
            s0_last_beat     <= 1'b0;
            s0_eslot         <= 5'd0;
            s0_first_edge    <= 1'b0;
            s0_last_edge     <= 1'b0;
            s0_L_valid       <= 7'd0;
            s0_fine_sh       <= 3'd0;
            s0_dst_start     <= 6'd0;
            s0_seg_len       <= 7'd0;
            c0_valid         <= 1'b0;
            c0_eslot         <= 5'd0;
            c1_valid         <= 1'b0;
            c1_eslot         <= 5'd0;
            syn_pop1_valid   <= 1'b0;
            syn_pop2_valid   <= 1'b0;
            syn_weight_acc   <= 15'd0;
            w0_valid         <= 1'b0;
            w0_beat          <= 2'd0;
            w0_v_addr        <= 9'd0;
            w0_fine_sh       <= 3'd0;
            w0_wr_start      <= 6'd0;
            w0_seg_len       <= 7'd0;
            crc_col          <= 5'd0;
            crc_sb           <= 3'd0;
            crc_rem_bits     <= 14'd0;
            crc_m0_valid     <= 1'b0;
            crc_m0_nbits     <= 7'd0;
            crc_m0_last      <= 1'b0;
            crc_m1_valid     <= 1'b0;
            crc_m1_nbits     <= 7'd0;
            crc_m1_last      <= 1'b0;
            crc_s1_valid     <= 1'b0;
            crc_s1_nbits     <= 7'd0;
            crc_s1_last      <= 1'b0;
            crc_s2_valid     <= 1'b0;
            crc_s2_nbits     <= 7'd0;
            crc_s2_last      <= 1'b0;
            out_fill         <= 10'd0;
            out_beats_sent   <= 10'd0;
            out_rd_col       <= 5'd0;
            out_rd_sb        <= 3'd0;
            out_rd_rem       <= 14'd0;
            out_rd_done      <= 1'b0;
            out_plan_mod     <= '0;
            om0_valid        <= 1'b0;
            om0_nbits        <= 7'd0;
            om0_last         <= 1'b0;
            om1_valid        <= 1'b0;
            om1_nbits        <= 7'd0;
            om1_last         <= 1'b0;
            om2_valid        <= 1'b0;
            om2_nbits        <= 7'd0;
            om2_last         <= 1'b0;
            o_fifo_wptr      <= 4'd0;
            o_fifo_rptr      <= 4'd0;
            o1_valid         <= 1'b0;
            o1_nbits         <= 7'd0;
            o1_amt           <= 6'd0;
            o1_last_chunk    <= 1'b0;
            o2_valid         <= 1'b0;
            o2_nbits         <= 7'd0;
            o2_amt           <= 3'd0;
            o2_last_chunk    <= 1'b0;
            o3_valid         <= 1'b0;
            o3_nbits         <= 7'd0;
            o3_last_chunk    <= 1'b0;
            out_all_pushed   <= 1'b0;
        end else begin
            // Default single-cycle pulses
            done           <= 1'b0;
            f0_valid       <= 1'b0;
            l0_valid       <= 1'b0;
            v_wr_en_r      <= 1'b0;
            v_rd_en_r      <= 1'b0;
            c2v_wr_en_r    <= 1'b0;
            q_wr_en_r      <= 1'b0;
            ra_valid       <= 1'b0;
            rm_valid       <= 1'b0;
            rp_valid       <= 1'b0;
            s0_valid       <= 1'b0;
            c0_valid       <= 1'b0;
            c1_valid       <= 1'b0;
            syn_pop1_valid <= 1'b0;
            syn_pop2_valid <= 1'b0;
            w0_valid       <= 1'b0;
            crc_m0_valid   <= 1'b0;
            om0_valid      <= 1'b0;

            // ----------------------------------------------------------------
            // 4-Stage Divider-Free mod_z Pipeline (F0 -> F0B -> F1 -> F2 -> F3 -> F3B)
            // ----------------------------------------------------------------
            f0b_valid <= f0_valid;
            if (f0_valid) begin
                f0b_eidx      <= f0_eidx;
                f0b_col       <= f0_col;
                f0b_raw_shift <= f0_raw_shift;
            end
            f1_valid <= f0b_valid;
            if (f0b_valid) begin
                f1_eidx <= f0b_eidx;
                f1_col  <= f0b_col;
                f1_rem  <= mod_z_k65(f0b_raw_shift, z_reg);
            end
            f2_valid <= f1_valid;
            if (f1_valid) begin
                f2_eidx <= f1_eidx;
                f2_col  <= f1_col;
                f2_rem  <= mod_z_k43(f1_rem, z_reg);
            end
            f3_valid <= f2_valid;
            if (f2_valid) begin
                f3_eidx <= f2_eidx;
                f3_col  <= f2_col;
                f3_rem  <= mod_z_k21(f2_rem, z_reg);
            end
            f3b_valid <= f3_valid;
            if (f3_valid) begin
                f3b_eidx      <= f3_eidx;
                f3b_col       <= f3_col;
                f3b_eff_shift <= mod_z_k0(f3_rem, z_reg);
            end

            // ----------------------------------------------------------------
            // ST_LOAD Extractor Metadata Pipeline (L0 -> L1 -> v_wr_*_r)
            // ----------------------------------------------------------------
            if (load_extract_en) begin
                l0_valid   <= 1'b1;
                l0_col     <= load_col;
                l0_word    <= load_elem[8:6];
                l0_lane    <= load_elem[5:0];
                l0_take    <= load_take;
                l0_fine_in <= in_pos[2:0];
            end
            l1_valid <= l0_valid;
            if (l0_valid) begin
                l1_col  <= l0_col;
                l1_word <= l0_word;
                l1_lane <= l0_lane;
                l1_take <= l0_take;
            end
            if (l1_valid) begin
                v_wr_en_r      <= 1'b1;
                v_wr_addr_r    <= calc_v_addr(l1_col, l1_word);
                v_wr_lane_en_r <= l2_lane_we;
                if (l1_any_nz && (l1_col >= ({1'b0, kb_reg} + 7'd4))) begin
                    logic [5:0] cand_active;
                    cand_active = (l1_col[5:0] - kb_reg) + 6'd1;
                    if (cand_active > max_active_row) begin
                        max_active_row <= cand_active;
                    end
                end
            end

            // ----------------------------------------------------------------
            // 4-Stage Pipelined Edge-Geometry Engine (GA -> GM -> G0 -> G1 -> G2 -> G3)
            // ----------------------------------------------------------------
            if (g_advance) begin
                // GA -> GM (edge_meta_mem sync read completes)
                gm_valid      <= ga_valid;
                gm_mode       <= ga_mode;
                gm_is_ext     <= ga_is_ext;
                gm_ext_col    <= ga_ext_col;
                gm_eslot      <= ga_eslot;
                gm_sb         <= ga_sb;
                gm_L_valid    <= ga_L_valid;
                gm_first_edge <= ga_first_edge;
                gm_last_edge  <= ga_last_edge;
                ga_valid      <= 1'b0; // Default cleared unless re-issued by FSM below

                // GM -> G0 (edge_meta_rd_data latched into (* preserve *) g0_col_r/g0_shift_r)
                g0_valid      <= gm_valid;
                g0_mode       <= gm_mode;
                g0_eslot      <= gm_eslot;
                g0_sb         <= gm_sb;
                g0_L_valid    <= gm_L_valid;
                g0_first_edge <= gm_first_edge;
                g0_last_edge  <= gm_last_edge;
                if (gm_valid && (gm_mode == GMODE_P2)) begin
                    q_rd_addr_r <= gm_eslot;
                end

                // G0 -> G1 (compute base = (sb*64 + shift) % Z and col*6, <=4 LUTs!)
                g1_valid      <= g0_valid;
                g1_mode       <= g0_mode;
                g1_eslot      <= g0_eslot;
                g1_L_valid    <= g0_L_valid;
                g1_first_edge <= g0_first_edge;
                g1_last_edge  <= g0_last_edge;
                if (g0_valid) begin
                    logic [9:0] sum_s;
                    sum_s   = {1'b0, g0_sb, 6'd0} + {1'b0, g0_shift_r};
                    g1_base <= (sum_s >= {1'b0, z_reg}) ? (sum_s - {1'b0, z_reg}) : sum_s[8:0];
                    g1_col6 <= ({g0_col_r, 2'b00} + {1'b0, g0_col_r, 1'b0});
                end

                // G1 -> G2 (compute rem_z, rem_w0, len0, <=4 LUTs!)
                g2_valid      <= g1_valid;
                g2_mode       <= g1_mode;
                g2_col6       <= g1_col6;
                g2_eslot      <= g1_eslot;
                g2_L_valid    <= g1_L_valid;
                g2_first_edge <= g1_first_edge;
                g2_last_edge  <= g1_last_edge;
                if (g1_valid) begin
                    logic [8:0] rz;
                    logic [6:0] rw0;
                    logic [6:0] l0t;
                    rz        = z_reg - g1_base;
                    rw0       = 7'd64 - {1'b0, g1_base[5:0]};
                    l0t       = (rz < {2'd0, rw0}) ? rz[6:0] : rw0;
                    g2_w0     <= g1_base[8:6];
                    g2_off0   <= g1_base[5:0];
                    g2_rem_z  <= rz;
                    g2_rem_w0 <= rw0;
                    g2_len0   <= (g1_L_valid < l0t) ? g1_L_valid : l0t;
                end

                // G2 -> G3 (compute len1, len2, max_beat, <=4 LUTs!)
                g3_valid      <= g2_valid;
                g3_mode       <= g2_mode;
                g3_col6       <= g2_col6;
                g3_w0         <= g2_w0;
                g3_off0       <= g2_off0;
                g3_rem_z_lo   <= g2_rem_z[5:0];
                g3_len0       <= g2_len0;
                g3_eslot      <= g2_eslot;
                g3_L_valid    <= g2_L_valid;
                g3_first_edge <= g2_first_edge;
                g3_last_edge  <= g2_last_edge;
                g3_beat       <= 2'd0;
                if (g2_valid) begin
                    logic [8:0] rza0;
                    logic [6:0] rla0;
                    logic [6:0] l1v;
                    logic [6:0] l2v;
                    rza0 = g2_rem_z - {2'd0, g2_len0};
                    rla0 = g2_L_valid - g2_len0;
                    if (({2'd0, g2_rem_w0} < g2_rem_z) && (g2_len0 < g2_L_valid)) begin
                        l1v = ({2'd0, rla0} < rza0) ? rla0 : rza0[6:0];
                    end else begin
                        l1v = 7'd0;
                    end
                    l2v = (g2_rem_z < {2'd0, g2_L_valid}) ? (g2_L_valid - g2_rem_z[6:0]) : 7'd0;
                    g3_len1     <= l1v;
                    g3_len2     <= l2v;
                    g3_max_beat <= (l1v == 7'd0 && l2v == 7'd0) ? 2'd0 :
                                   (l1v != 7'd0 && l2v != 7'd0) ? 2'd2 : 2'd1;
                end
            end else if (g3_valid) begin
                g3_beat <= g3_beat + 2'd1;
            end

            // ----------------------------------------------------------------
            // Stage G3 Dispatch -> Read Pipeline (P1/SYN) OR Write Pipeline (P2)
            // ----------------------------------------------------------------
            if (g3_valid) begin
                if (g3_mode == GMODE_P2) begin
                    // Launch Pass 2 W0 (coarse shift done in wide always_ff)
                    w0_valid    <= 1'b1;
                    w0_beat     <= g3_beat;
                    w0_v_addr   <= g3_v_addr;
                    w0_fine_sh  <= g3_sh[2:0];
                    w0_wr_start <= g3_wr_start;
                    w0_seg_len  <= g3_seg_len;
                end else begin
                    // Launch Pass 1 / Syndrome pure-FF v_mem read (0 LUTs into M20K!)
                    v_rd_en_r     <= 1'b1;
                    v_rd_addr_r   <= g3_v_addr;
                    ra_valid      <= 1'b1;
                    ra_is_syn     <= (g3_mode == GMODE_SYN);
                    ra_beat       <= g3_beat;
                    ra_last_beat  <= g3_beat_last;
                    ra_eslot      <= g3_eslot;
                    ra_first_edge <= g3_first_edge;
                    ra_last_edge  <= g3_last_edge;
                    ra_L_valid    <= g3_L_valid;
                    ra_sh         <= g3_sh;
                    ra_dst_start  <= g3_dst_start;
                    ra_seg_len    <= g3_seg_len;
                end
            end

            // Pass 2 W0 -> W1 pure-FF v_mem write (0 LUTs into ALL 64 M20Ks!)
            if (w0_valid) begin
                v_wr_en_r      <= 1'b1;
                v_wr_addr_r    <= w0_v_addr;
                v_wr_lane_en_r <= w1_we;
            end

            // Forward Read Pipeline: RA (addr) -> RM (M20K out) -> RP (v_rd_pipe) -> S0 -> C0 -> C1
            if (ra_valid) begin
                rm_valid      <= 1'b1;
                rm_is_syn     <= ra_is_syn;
                rm_beat       <= ra_beat;
                rm_last_beat  <= ra_last_beat;
                rm_eslot      <= ra_eslot;
                rm_first_edge <= ra_first_edge;
                rm_last_edge  <= ra_last_edge;
                rm_L_valid    <= ra_L_valid;
                rm_sh         <= ra_sh;
                rm_dst_start  <= ra_dst_start;
                rm_seg_len    <= ra_seg_len;
            end

            if (rm_valid) begin
                rp_valid      <= 1'b1;
                rp_is_syn     <= rm_is_syn;
                rp_beat       <= rm_beat;
                rp_last_beat  <= rm_last_beat;
                rp_eslot      <= rm_eslot;
                rp_first_edge <= rm_first_edge;
                rp_last_edge  <= rm_last_edge;
                rp_L_valid    <= rm_L_valid;
                rp_sh         <= rm_sh;
                rp_dst_start  <= rm_dst_start;
                rp_seg_len    <= rm_seg_len;
            end

            if (rp_valid) begin
                s0_valid      <= 1'b1;
                s0_is_syn     <= rp_is_syn;
                s0_beat       <= rp_beat;
                s0_last_beat  <= rp_last_beat;
                s0_eslot      <= rp_eslot;
                s0_first_edge <= rp_first_edge;
                s0_last_edge  <= rp_last_edge;
                s0_L_valid    <= rp_L_valid;
                s0_fine_sh    <= rp_sh[2:0];
                s0_dst_start  <= rp_dst_start;
                s0_seg_len    <= rp_seg_len;
            end

            if (s0_valid && s0_last_beat) begin
                if (s0_is_syn) begin
                    if (s0_last_edge) begin
                        syn_pop1_valid <= 1'b1;
                    end
                end else begin
                    c0_valid <= 1'b1;
                    c0_eslot <= s0_eslot;
                end
            end

            // 2-Stage Pipelined Syndrome Popcount Metadata & Accumulation
            syn_pop2_valid <= syn_pop1_valid;
            if (syn_pop2_valid) begin
                logic [6:0] s_a, s_b;
                s_a = {3'd0, syn_pop8[0]} + {3'd0, syn_pop8[1]} + {3'd0, syn_pop8[2]} + {3'd0, syn_pop8[3]};
                s_b = {3'd0, syn_pop8[4]} + {3'd0, syn_pop8[5]} + {3'd0, syn_pop8[6]} + {3'd0, syn_pop8[7]};
                syn_weight_acc <= syn_weight_acc + {8'd0, s_a} + {8'd0, s_b};
            end

            if (c0_valid) begin
                q_wr_en_r   <= 1'b1;
                q_wr_addr_r <= c0_eslot;
                c1_valid    <= 1'b1;
                c1_eslot    <= c0_eslot;
            end

            if (state == ST_SB_LATCH) begin
                run_parity <= '0;
            end else if (c1_valid) begin
                run_parity <= run_parity ^ c1_sgn;
            end

            // CRC-24B Read Alignment Pipeline (crc_m0 -> crc_m1 -> crc_s1 -> crc_s2 -> u_crc24b)
            crc_m1_valid <= crc_m0_valid;
            if (crc_m0_valid) begin
                crc_m1_nbits <= crc_m0_nbits;
                crc_m1_last  <= crc_m0_last;
            end
            crc_s1_valid <= crc_m1_valid;
            if (crc_m1_valid) begin
                crc_s1_nbits <= crc_m1_nbits;
                crc_s1_last  <= crc_m1_last;
            end
            crc_s2_valid <= crc_s1_valid;
            if (crc_s1_valid) begin
                crc_s2_nbits <= crc_s1_nbits;
                crc_s2_last  <= crc_s1_last;
            end

            // ST_OUT Read Alignment Pipeline (om0 -> om1 -> om2 -> o_fifo push)
            om1_valid <= om0_valid;
            if (om0_valid) begin
                om1_nbits <= om0_nbits;
                om1_last  <= om0_last;
            end
            om2_valid <= om1_valid;
            if (om1_valid) begin
                om2_nbits <= om1_nbits;
                om2_last  <= om1_last;
            end
            if (om2_valid) begin
                o_fifo_wptr <= o_fifo_wptr + 4'd1;
            end

            // ----------------------------------------------------------------
            // Main Control FSM
            // ----------------------------------------------------------------
            case (state)
                ST_IDLE: begin
                    if (start) begin
                        // Pure FF-to-FF capture of start parameters (0 LUTs from worker!)
                        error          <= 1'b0;
                        bg_reg         <= basegraph;
                        z_reg          <= z;
                        n_cb_reg       <= n_cb;
                        n_filler_reg   <= n_filler;
                        iter_limit_reg <= iteration_limit;
                        early_stop_reg <= early_stop;
                        force_full_reg <= force_full_rows;
                        crc_mode_reg   <= crc_mode;
                        state          <= ST_VAL;
                    end
                end

                ST_VAL: begin
                    // Stage 0: decode Z and latch derived sizes unconditionally (<=4 LUTs)
                    z_ok_r         <= z_ok_start;
                    i_ls_reg       <= z_ils_start;
                    kb_reg         <= bg_reg ? DEC_BG1_KB[5:0]         : DEC_BG2_KB[5:0];
                    m_reg          <= bg_reg ? DEC_BG1_M[5:0]          : DEC_BG2_M[5:0];
                    n_full_reg     <= bg_reg ? DEC_BG1_N_FULL[6:0]     : DEC_BG2_N_FULL[6:0];
                    k_bits_reg     <= k_bits_start;
                    n_short_r      <= n_short_start;
                    edge_start_reg <= bg_reg ? DEC_BG1_EDGE_START[8:0] : DEC_BG2_EDGE_START[8:0];
                    edge_end_reg   <= bg_reg ? DEC_BG1_EDGE_END[8:0]   : DEC_BG2_EDGE_END[8:0];
                    state          <= ST_VAL1;
                end

                ST_VAL1: begin
                    // Stage 1: validate ranges from pure registered z_ok_r/k_bits_reg/n_short_r
                    if (!start_params_ok) begin
                        error <= 1'b1;
                        state <= ST_IDLE;
                    end else begin
                        error     <= 1'b0;
                        n_cb_reg  <= n_cb_eff_start;
                        prep_step <= 1'b0;
                        state     <= ST_PREP;
                    end
                end

                ST_PREP: begin
                    if (!prep_step) begin
                        num_sb_reg     <= (z_reg + 9'd63) >> 6;
                        k_prime_reg    <= k_bits_reg - n_filler_reg;
                        in_beats_total <= (n_cb_reg + IN_BYTES[14:0] - 15'd1) >> IN_B_LOG2;
                        prep_step      <= 1'b1;
                    end else begin
                        logic [13:0] k_o;
                        k_o             = (crc_mode_reg == 2'd2) ? (k_prime_reg - 14'd24) : k_prime_reg;
                        k_out_reg       <= k_o;
                        out_beats_total <= (k_o + OUT_DATA_WIDTH[13:0] - 14'd1) >> OUT_DW_LOG2;
                        clr_v_col       <= 7'd0;
                        clr_v_sb        <= 3'd0;
                        clr_v_done      <= 1'b0;
                        mod_edge_idx    <= edge_start_reg;
                        mod_issue_done  <= 1'b0;
                        state           <= ST_CLEAR_PREP;
                    end
                end

                ST_CLEAR_PREP: begin
                    if (!clr_v_done) begin
                        v_wr_en_r      <= 1'b1;
                        v_wr_addr_r    <= calc_v_addr(clr_v_col, clr_v_sb);
                        v_wr_lane_en_r <= {P{1'b1}};
                        if (clr_v_sb + 3'd1 == num_sb_reg) begin
                            clr_v_sb <= 3'd0;
                            if (clr_v_col + 7'd1 == n_full_reg) begin
                                clr_v_done <= 1'b1;
                            end else begin
                                clr_v_col <= clr_v_col + 7'd1;
                            end
                        end else begin
                            clr_v_sb <= clr_v_sb + 3'd1;
                        end
                    end

                    if (!mod_issue_done) begin
                        f0_valid     <= 1'b1;
                        f0_eidx      <= mod_edge_idx;
                        f0_col       <= DEC_EDGE_COL[mod_edge_idx];
                        f0_raw_shift <= DEC_EDGE_SHIFT[{i_ls_reg, mod_edge_idx}];
                        if (mod_edge_idx == edge_end_reg) begin
                            mod_issue_done <= 1'b1;
                        end else begin
                            mod_edge_idx <= mod_edge_idx + 9'd1;
                        end
                    end

                    if (clr_v_done && !v_wr_en_r && mod_issue_done && !mod_pipe_busy) begin
                        in_wptr         <= 2'd0;
                        in_rptr         <= 2'd0;
                        in_slots        <= 3'd0;
                        in_pos          <= 5'd0;
                        in_beats_rcvd   <= 11'd0;
                        in_beats_done_r <= 1'b0;
                        load_col        <= 7'd2;
                        load_elem       <= 9'd0;
                        load_rem_col_r  <= z_reg;
                        load_rem        <= n_cb_reg;
                        load_rem_nz_r   <= 1'b1;
                        max_active_row  <= 6'd4;
                        state           <= ST_LOAD;
                    end
                end

                ST_LOAD: begin
                    in_slots <= in_slots + {2'd0, load_push_in} - {2'd0, load_adv_slot};
                    if (load_push_in) begin
                        in_wptr       <= in_wptr + 2'd1;
                        in_beats_rcvd <= in_beats_rcvd + 11'd1;
                        if (in_beats_rcvd + 11'd1 == in_beats_total) begin
                            in_beats_done_r <= 1'b1;
                        end
                    end
                    if (load_adv_slot) begin
                        in_rptr <= in_rptr + 2'd1;
                    end
                    if (load_extract_en) begin
                        in_pos        <= in_need_bytes[4:0];
                        load_rem      <= load_rem - {9'd0, load_take};
                        load_rem_nz_r <= (load_rem != {9'd0, load_take});
                        if (load_rem_col_r == {3'd0, load_take}) begin
                            load_elem      <= 9'd0;
                            load_rem_col_r <= z_reg;
                            load_col       <= load_col + 7'd1;
                        end else begin
                            load_elem      <= load_elem + {3'd0, load_take};
                            load_rem_col_r <= load_rem_col_r - {3'd0, load_take};
                        end
                    end
                    if (!load_rem_nz_r && in_beats_done_r) begin
                        state <= ST_LOAD_DRAIN;
                    end
                end

                ST_LOAD_DRAIN: begin
                    if (!l0_valid && !l1_valid && !v_wr_en_r) begin
                        if (n_filler_reg != 14'd0) begin
                            fill_col     <= kb_reg - 6'd1;
                            fill_rem_loc <= n_filler_reg;
                            fill_rem_wr  <= n_filler_reg;
                            state        <= ST_FILLER_LOC;
                        end else begin
                            state <= ST_START_DECODE;
                        end
                    end
                end

                ST_FILLER_LOC: begin
                    if (fill_rem_loc > {5'd0, z_reg}) begin
                        fill_rem_loc <= fill_rem_loc - {5'd0, z_reg};
                        fill_col     <= fill_col - 6'd1;
                    end else begin
                        fill_elem <= z_reg - fill_rem_loc[8:0];
                        state     <= ST_FILLER_CALC;
                    end
                end

                // Pipelined filler step calculation (<=4 LUT levels)
                ST_FILLER_CALC: begin
                    logic [8:0] f_rem_col;
                    logic [6:0] f_rem_word;
                    logic [6:0] f_take_c1;
                    f_rem_col   = z_reg - fill_elem;
                    f_rem_word  = 7'd64 - {1'b0, fill_elem[5:0]};
                    f_take_c1   = (f_rem_col < {2'd0, f_rem_word}) ? f_rem_col[6:0] : f_rem_word;
                    fill_take_r <= (fill_rem_wr < {7'd0, f_take_c1}) ? fill_rem_wr[6:0] : f_take_c1;
                    state       <= ST_FILLER_WR;
                end

                ST_FILLER_WR: begin
                    v_wr_en_r   <= 1'b1;
                    v_wr_addr_r <= calc_v_addr({1'b0, fill_col}, fill_elem[8:6]);
                    for (int p = 0; p < P; p++) begin
                        v_wr_lane_en_r[p] <= (p >= int'(fill_elem[5:0])) &&
                                             (p < int'({1'b0, fill_elem[5:0]} + fill_take_r));
                    end

                    if (fill_rem_wr <= {7'd0, fill_take_r}) begin
                        state <= ST_FILLER_DRAIN;
                    end else begin
                        fill_rem_wr <= fill_rem_wr - {7'd0, fill_take_r};
                        if (fill_elem + {2'd0, fill_take_r} == z_reg) begin
                            fill_elem <= 9'd0;
                            fill_col  <= fill_col + 6'd1;
                        end else begin
                            fill_elem <= fill_elem + {2'd0, fill_take_r};
                        end
                        state <= ST_FILLER_CALC;
                    end
                end

                ST_FILLER_DRAIN: begin
                    if (!v_wr_en_r) begin
                        state <= ST_START_DECODE;
                    end
                end

                ST_START_DECODE: begin
                    active_rows_reg <= force_full_reg ? m_reg : max_active_row;
                    if (iter_limit_reg == 6'd0) begin
                        iter_cnt         <= 6'd0;
                        actual_iters_reg <= 6'd0;
                        cur_row          <= 6'd0;
                        cur_sb           <= 3'd0;
                        cur_eslot        <= 5'd0;
                        syn_weight_acc   <= 15'd0;
                        state            <= ST_SYN_RUN;
                    end else begin
                        iter_cnt <= 6'd1;
                        cur_row  <= 6'd0;
                        cur_sb   <= 3'd0;
                        state    <= ST_SB_PREP;
                    end
                end

                // Register c2v_rd_addr_r (0 LUTs into c2v_mem!)
                ST_SB_PREP: begin
                    c2v_rd_addr_r <= {cur_row, cur_sb};
                    state         <= ST_SB_WAIT;
                end

                // 1 cycle for c2v_mem sync read
                ST_SB_WAIT: begin
                    state <= ST_SB_LATCH;
                end

                // Latch (* preserve *) c2v_cur & init running CNU accumulators
                ST_SB_LATCH: begin
                    cur_eslot <= 5'd0;
                    state     <= ST_P1_RUN;
                end

                // Pass 1: Issue edges 0..deg-1 into GA -> GM -> G0..G3 -> v_mem -> CNU
                ST_P1_RUN: begin
                    if (g_advance) begin
                        ga_valid      <= 1'b1;
                        ga_mode       <= GMODE_P1;
                        ga_is_ext     <= (cur_eslot == cur_row_core_cnt);
                        ga_ext_col    <= {1'b0, kb_reg} + {1'b0, cur_row};
                        ga_eslot      <= cur_eslot;
                        ga_sb         <= cur_sb;
                        ga_L_valid    <= iss_L_valid;
                        ga_first_edge <= (cur_eslot == 5'd0);
                        ga_last_edge  <= (cur_eslot + 5'd1 == cur_row_deg);
                        em_rd_addr_r  <= cur_row_start + {4'd0, cur_eslot};

                        if (cur_eslot + 5'd1 == cur_row_deg) begin
                            state <= ST_P1_DRAIN;
                        end else begin
                            cur_eslot <= cur_eslot + 5'd1;
                        end
                    end
                end

                ST_P1_DRAIN: begin
                    if (!p1_pipe_busy) begin
                        state <= ST_SB_FINAL;
                    end
                end

                // Scale min1/min2 by NMS alpha=0.75 & register c2v_wr_word_r
                ST_SB_FINAL: begin
                    c2v_wr_en_r   <= 1'b1;
                    c2v_wr_addr_r <= {cur_row, cur_sb};
                    state         <= ST_SB_C2V_WR;
                end

                // Commit c2v_mem write & start Pass 2
                ST_SB_C2V_WR: begin
                    cur_eslot <= 5'd0;
                    state     <= ST_P2_RUN;
                end

                // Pass 2: Issue edges 0..deg-1 into GA -> GM (q_rd_addr) -> G0..G3 (VNU) -> W0 -> W1 -> v_mem
                ST_P2_RUN: begin
                    if (g_advance) begin
                        ga_valid      <= 1'b1;
                        ga_mode       <= GMODE_P2;
                        ga_is_ext     <= (cur_eslot == cur_row_core_cnt);
                        ga_ext_col    <= {1'b0, kb_reg} + {1'b0, cur_row};
                        ga_eslot      <= cur_eslot;
                        ga_sb         <= cur_sb;
                        ga_L_valid    <= iss_L_valid;
                        ga_first_edge <= (cur_eslot == 5'd0);
                        ga_last_edge  <= (cur_eslot + 5'd1 == cur_row_deg);
                        em_rd_addr_r  <= cur_row_start + {4'd0, cur_eslot};

                        if (cur_eslot + 5'd1 == cur_row_deg) begin
                            state <= ST_P2_DRAIN;
                        end else begin
                            cur_eslot <= cur_eslot + 5'd1;
                        end
                    end
                end

                ST_P2_DRAIN: begin
                    if (!p2_pipe_busy) begin
                        if (cur_sb + 3'd1 < num_sb_reg) begin
                            cur_sb <= cur_sb + 3'd1;
                            state  <= ST_SB_PREP;
                        end else begin
                            cur_sb <= 3'd0;
                            if (cur_row + 6'd1 == active_rows_reg) begin
                                actual_iters_reg <= iter_cnt;
                                cur_row          <= 6'd0;
                                cur_eslot        <= 5'd0;
                                syn_weight_acc   <= 15'd0;
                                state            <= ST_SYN_RUN;
                            end else begin
                                cur_row <= cur_row + 6'd1;
                                state   <= ST_SB_PREP;
                            end
                        end
                    end
                end

                // Read-only syndrome check across all active rows & sub-blocks (zero drain between rows!)
                ST_SYN_RUN: begin
                    if (g_advance) begin
                        ga_valid      <= 1'b1;
                        ga_mode       <= GMODE_SYN;
                        ga_is_ext     <= (cur_eslot == cur_row_core_cnt);
                        ga_ext_col    <= {1'b0, kb_reg} + {1'b0, cur_row};
                        ga_eslot      <= cur_eslot;
                        ga_sb         <= cur_sb;
                        ga_L_valid    <= iss_L_valid;
                        ga_first_edge <= (cur_eslot == 5'd0);
                        ga_last_edge  <= (cur_eslot + 5'd1 == cur_row_deg);
                        em_rd_addr_r  <= cur_row_start + {4'd0, cur_eslot};

                        if (cur_eslot + 5'd1 == cur_row_deg) begin
                            cur_eslot <= 5'd0;
                            if (cur_sb + 3'd1 < num_sb_reg) begin
                                cur_sb <= cur_sb + 3'd1;
                            end else begin
                                cur_sb <= 3'd0;
                                if (cur_row + 6'd1 == active_rows_reg) begin
                                    state <= ST_SYN_DRAIN;
                                end else begin
                                    cur_row <= cur_row + 6'd1;
                                end
                            end
                        end else begin
                            cur_eslot <= cur_eslot + 5'd1;
                        end
                    end
                end

                ST_SYN_DRAIN: begin
                    if (!syn_pipe_busy) begin
                        state <= ST_EVAL_STOP;
                    end
                end

                ST_EVAL_STOP: begin
                    syn_weight_reg <= syn_weight_acc;
                    if ((crc_mode_reg != 2'd0) &&
                        ((syn_weight_acc == 15'd0) || (iter_cnt == iter_limit_reg))) begin
                        crc_col      <= 5'd0;
                        crc_sb       <= 3'd0;
                        crc_rem_bits <= k_prime_reg;
                        state        <= ST_CRC_RUN;
                    end else begin
                        crc_pass_reg <= 1'b0;
                        if ((iter_limit_reg == 6'd0) ||
                            (early_stop_reg && (syn_weight_acc == 15'd0)) ||
                            (iter_cnt == iter_limit_reg)) begin
                            converged_reg <= (syn_weight_acc == 15'd0);
                            state         <= ST_OUT_SETUP;
                        end else begin
                            iter_cnt <= iter_cnt + 6'd1;
                            cur_row  <= 6'd0;
                            cur_sb   <= 3'd0;
                            state    <= ST_SB_PREP;
                        end
                    end
                end

                ST_CRC_RUN: begin
                    logic [8:0] rem_c;
                    logic [6:0] rem_cap;
                    logic [6:0] take_c;
                    rem_c   = z_reg - {crc_sb, 6'd0};
                    rem_cap = (rem_c >= 9'd64) ? 7'd64 : rem_c[6:0];
                    take_c  = (crc_rem_bits < {7'd0, rem_cap}) ? crc_rem_bits[6:0] : rem_cap;

                    v_rd_en_r    <= 1'b1;
                    v_rd_addr_r  <= calc_v_addr({2'b00, crc_col}, crc_sb);
                    crc_m0_valid <= 1'b1;
                    crc_m0_nbits <= take_c;
                    crc_m0_last  <= (crc_rem_bits <= {7'd0, take_c});

                    if (crc_rem_bits <= {7'd0, take_c}) begin
                        state <= ST_CRC_WAIT;
                    end else begin
                        crc_rem_bits <= crc_rem_bits - {7'd0, take_c};
                        if (crc_sb + 3'd1 == num_sb_reg) begin
                            crc_sb  <= 3'd0;
                            crc_col <= crc_col + 5'd1;
                        end else begin
                            crc_sb <= crc_sb + 3'd1;
                        end
                    end
                end

                ST_CRC_WAIT: begin
                    if (crc_out_valid) begin
                        logic crc_ok;
                        crc_ok       = (crc_out_rem == 24'd0);
                        crc_pass_reg <= crc_ok;
                        if ((iter_limit_reg == 6'd0) ||
                            (early_stop_reg && (syn_weight_acc == 15'd0) && crc_ok) ||
                            (iter_cnt == iter_limit_reg)) begin
                            converged_reg <= (syn_weight_acc == 15'd0) && crc_ok;
                            state         <= ST_OUT_SETUP;
                        end else begin
                            iter_cnt <= iter_cnt + 6'd1;
                            cur_row  <= 6'd0;
                            cur_sb   <= 3'd0;
                            state    <= ST_SB_PREP;
                        end
                    end
                end

                ST_OUT_SETUP: begin
                    out_fill       <= 10'd0;
                    out_beats_sent <= 10'd0;
                    out_rd_col     <= 5'd0;
                    out_rd_sb      <= 3'd0;
                    out_rd_rem     <= k_out_reg;
                    out_rd_done    <= (k_out_reg == 14'd0);
                    out_plan_mod   <= '0;
                    o_fifo_wptr    <= 4'd0;
                    o_fifo_rptr    <= 4'd0;
                    o1_valid       <= 1'b0;
                    o2_valid       <= 1'b0;
                    o3_valid       <= 1'b0;
                    out_all_pushed <= (k_out_reg == 14'd0);
                    state          <= ST_OUT;
                end

                ST_OUT: begin
                    // Decoupled M20K reader -> o_fifo (never stalls v_mem!)
                    if (o_issue_rd) begin
                        logic last_c;
                        last_c      = (out_rd_rem <= {7'd0, o_rd_nbits});
                        v_rd_en_r   <= 1'b1;
                        v_rd_addr_r <= calc_v_addr({2'b00, out_rd_col}, out_rd_sb);
                        om0_valid   <= 1'b1;
                        om0_nbits   <= o_rd_nbits;
                        om0_last    <= last_c;
                        if (last_c) begin
                            out_rd_rem  <= 14'd0;
                            out_rd_done <= 1'b1;
                        end else begin
                            out_rd_rem <= out_rd_rem - {7'd0, o_rd_nbits};
                            if (out_rd_sb + 3'd1 == num_sb_reg) begin
                                out_rd_sb  <= 3'd0;
                                out_rd_col <= out_rd_col + 5'd1;
                            end else begin
                                out_rd_sb <= out_rd_sb + 3'd1;
                            end
                        end
                    end

                    // Position-invariant packer popping from o_fifo
                    if (o_pipe_en) begin
                        o1_valid <= o_fifo_pop;
                        if (o_fifo_pop) begin
                            o_fifo_rptr   <= o_fifo_rptr + 4'd1;
                            o1_nbits      <= o_fifo_head[70:64];
                            o1_amt        <= out_plan_mod[5:0];
                            o1_last_chunk <= o_fifo_head[71];
                            out_plan_mod  <= out_plan_mod + {{(OUT_DW_LOG2 - 7){1'b0}}, o_fifo_head[70:64]};
                        end

                        o2_valid <= o1_valid;
                        if (o1_valid) begin
                            o2_nbits      <= o1_nbits;
                            o2_amt        <= o1_amt[2:0];
                            o2_last_chunk <= o1_last_chunk;
                        end

                        o3_valid <= o2_valid;
                        if (o2_valid) begin
                            o3_nbits      <= o2_nbits;
                            o3_last_chunk <= o2_last_chunk;
                        end
                    end

                    if (pop_out_beat) begin
                        out_beats_sent <= out_beats_sent + 10'd1;
                    end
                    if (o3_valid && can_push_out) begin
                        out_fill <= fill_after_pop + {3'd0, o3_nbits};
                        if (o3_last_chunk) begin
                            out_all_pushed <= 1'b1;
                        end
                    end else if (pop_out_beat) begin
                        out_fill <= fill_after_pop;
                    end

                    if ((k_out_reg == 14'd0) || (pop_out_beat && out_last)) begin
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
