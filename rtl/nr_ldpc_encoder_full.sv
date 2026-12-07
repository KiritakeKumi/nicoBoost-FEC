// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// Full 3GPP TS 38.212 5.3.2 NR LDPC Encoder (Arria 10 250+ MHz Pipelined RTL)
// ============================================================================
// Coverage:
//   - Base Graph 1 (basegraph=1): kb=22, m=46, n_short=66 (265 active edges)
//   - Base Graph 2 (basegraph=0): kb=10, m=42, n_short=50 (150 active edges)
//   - ALL 51 lifting sizes Z in {2..384} across all 8 lifting sets i_LS=0..7
//   - Invalid Z deterministically asserts `error` in 1 cycle without hanging
//
// Timing-Closed Pipeline Architecture (Arria 10 250 MHz / 4.0 ns target):
//   - Edge Fetch & Mod-Z Pipeline (5 stages, 1 edge/cycle streaming):
//       Stage F0: Compact 4096x9-bit ROM read (power-of-2 {i_ls, edge_idx})
//       Stage F1: Divider-free mod_z top 3 stages (k=6,5,4)
//       Stage F2: Divider-free mod_z mid 2 stages (k=3,2)
//       Stage F3: Divider-free mod_z bot 2 stages (k=1,0)
//       Stage F4: Complementary lshift = z - eff_shift + registered x_mem read
//   - Variable-Z 384-bit Cyclic Shifter & Writeback (4 stages, max 3-bit mux/stage):
//       Stage A0: Super-coarse shift by multiples of 64 (bits [8:6])
//       Stage A1: Mid shift by multiples of 8 (bits [5:3])
//       Stage B : Fine shift by 0..7 (bits [2:0]) + OR + z_mask -> stB_rot_vec
//       Stage C : Registered 1-LUT-level GF(2) XOR / 0-LUT-level M20K writeback
//   - Input Unpacker (ST_LOAD):
//       Fixed-offset DATA_WIDTH-aligned slot FIFO + 3-stage streaming extractor
//       (I0 [7:6] -> I1 [5:3] -> I2 [2:0]+mask -> registered M20K write)
//   - Output Packer (ST_OUT):
//       Position-invariant (fill_after_pop < DATA_WIDTH) streaming feeder:
//       O0 (registered M20K read) -> O1 ([7:6]) -> O2 ([5:3]) -> O3 ([2:0])
//       -> O4 (2-input OR into out_buf), lockstep stallable on out_ready.
//   - Reset Hygiene:
//       Only control/FSM/valid/counter registers are reset on `rst`; wide
//       384/640/768-bit datapath registers have no synchronous reset to prevent
//       reset-tree congestion.
//
// Bit Ordering:
//   - BIT_ORDER_MSB_IN_BYTE = 0 (default):
//       Stream bit k occupies beat (k / DATA_WIDTH), bit (k % DATA_WIDTH).
//       Trailing unused MSBs in the final partial beat are 0 (output) / ignored
//       (input).
//   - BIT_ORDER_MSB_IN_BYTE = 1:
//       Zero-cost wire swizzle per byte matching software/nr_ldpc.py
//       bytes_to_bits() / bits_to_bytes() on a little-endian DMA bus.
// ============================================================================
module nr_ldpc_encoder_full #(
    parameter int DATA_WIDTH            = 256,
    parameter bit BIT_ORDER_MSB_IN_BYTE = 1'b0
) (
    input  logic                  clk,
    input  logic                  rst,
    // Control & configuration (latched on start && !busy)
    input  logic                  start,
    input  logic                  basegraph,   // 1 = BG1, 0 = BG2
    input  logic [8:0]            z,           // Lifting size Z in {2..384}
    // Systematic input stream (K = kb * Z bits, ceil(K / DATA_WIDTH) beats)
    input  logic                  in_valid,
    output logic                  in_ready,
    input  logic [DATA_WIDTH-1:0] in_data,
    // Shortened codeword output stream (N_short = n_short * Z bits)
    output logic                  out_valid,
    input  logic                  out_ready,
    output logic [DATA_WIDTH-1:0] out_data,
    output logic                  out_last,
    // Status
    output logic                  busy,
    output logic                  done,
    output logic                  error
);
    `include "nr_ldpc_full_tables.svh"

    localparam int Z_MAX     = LDPC_Z_MAX;                                   // 384
    localparam int DW_LOG2   = $clog2(DATA_WIDTH);                           // 8 for DW=256
    localparam int IN_SLOTS  = (Z_MAX + 2 * DATA_WIDTH - 1) / DATA_WIDTH;    // 3 for DW=256
    localparam int IN_BUF_W  = IN_SLOTS * DATA_WIDTH;                        // 768 for DW=256
    localparam int OUT_BUF_W = Z_MAX + DATA_WIDTH;                           // 640 for DW=256
    localparam int I0_W      = Z_MAX + 63;                                   // 447
    localparam int I1_W      = Z_MAX + 7;                                    // 391

    // ------------------------------------------------------------------------
    // Pure helper functions (divider-free, multiplier-free, synthesizable)
    // ------------------------------------------------------------------------
    function automatic logic [DATA_WIDTH-1:0] swizzle_word(input logic [DATA_WIDTH-1:0] w);
        logic [DATA_WIDTH-1:0] res;
        if (BIT_ORDER_MSB_IN_BYTE) begin
            for (int b = 0; b < DATA_WIDTH / 8; b++) begin
                for (int i = 0; i < 8; i++) begin
                    res[b*8 + i] = w[b*8 + (7 - i)];
                end
            end
        end else begin
            res = w;
        end
        return res;
    endfunction

    // Decode all 51 valid 3GPP TS 38.212 Table 5.3.2-1 lifting sizes.
    // Returns {valid, i_ls[2:0]}.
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

    // Single binary restoring-subtract step for 9-bit remainder (always <= 383).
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

    // Split 7-stage mod_z into 4 ultra-low-depth stages (<=2 tiny 9-bit subtractors/stage).
    function automatic logic [8:0] mod_z_k65(input logic [8:0] v, input logic [8:0] z_val);
        logic [8:0] r;
        r = mod_z_step(v, z_val, 6);
        r = mod_z_step(r, z_val, 5);
        return r;
    endfunction

    function automatic logic [8:0] mod_z_k43(input logic [8:0] v, input logic [8:0] z_val);
        logic [8:0] r;
        r = mod_z_step(v, z_val, 4);
        r = mod_z_step(r, z_val, 3);
        return r;
    endfunction

    function automatic logic [8:0] mod_z_k21(input logic [8:0] v, input logic [8:0] z_val);
        logic [8:0] r;
        r = mod_z_step(v, z_val, 2);
        r = mod_z_step(r, z_val, 1);
        return r;
    endfunction

    function automatic logic [8:0] mod_z_k0(input logic [8:0] v, input logic [8:0] z_val);
        return mod_z_step(v, z_val, 0);
    endfunction

    // Active bit mask for lifted block of width z_val (bits [z_val-1:0] = 1).
    function automatic logic [Z_MAX-1:0] make_z_mask(input logic [8:0] z_val);
        logic [Z_MAX-1:0] m;
        for (int i = 0; i < Z_MAX; i++) begin
            m[i] = (i < int'(z_val));
        end
        return m;
    endfunction

    // ------------------------------------------------------------------------
    // FSM & Pipeline Definitions
    // ------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE       = 4'd0,
        ST_PREP       = 4'd1,
        ST_LOAD       = 4'd2,
        ST_LOAD_DRAIN = 4'd3,
        ST_CORE_ACC   = 4'd4,
        ST_CORE_DRAIN = 4'd5,
        ST_SOLVE_P0   = 4'd6,
        ST_SOLVE_Q    = 4'd7,
        ST_CORE_WB    = 4'd8,
        ST_EXT_ACC    = 4'd9,
        ST_EXT_DRAIN  = 4'd10,
        ST_OUT        = 4'd11
    } state_t;

    typedef enum logic [1:0] {
        MODE_CORE_ACC = 2'd0,
        MODE_SOLVE_P0 = 2'd1,
        MODE_SOLVE_Q  = 2'd2,
        MODE_EXT_ACC  = 2'd3
    } pipe_mode_t;

    (* maxfan = 64 *) state_t state;

    // Latched job configuration (control regs; z_mask_reg has no rst)
    logic             bg_reg;
    (* maxfan = 64 *) logic [8:0] z_reg;
    logic [2:0]       i_ls_reg;
    logic [2:0]       prep_step;
    logic [5:0]       kb_reg;
    logic [5:0]       sys_out_blks;
    logic [6:0]       n_short_reg;
    logic [8:0]       core_start_reg;
    logic [8:0]       core_end_reg;
    logic [8:0]       ext_start_reg;
    logic [8:0]       ext_end_reg;
    logic [14:0]      start_in_bits_reg;
    logic [15:0]      start_out_bits_reg;
    logic [11:0]      in_beats_total;
    logic [11:0]      out_beats_total;
    logic [8:0]       s_inv_rem;
    logic [8:0]       s_inv_eff_reg;
    logic [8:0]       s_top_eff_reg;
    logic [Z_MAX-1:0] z_mask_reg;

    // Simple dual-port (1R/1W) block storage (maps cleanly to M20K / BRAM)
    logic [Z_MAX-1:0] x_mem [0:25];
    logic [Z_MAX-1:0] p_mem [0:45];
    logic [Z_MAX-1:0] x_rd_data;
    logic [Z_MAX-1:0] p_rd_data;

    // ------------------------------------------------------------------------
    // ST_LOAD: Fixed-slot input buffer + 3-stage streaming extractor (I0..I2)
    // ------------------------------------------------------------------------
    logic [IN_BUF_W-1:0] in_buf;          // No reset
    (* maxfan = 64 *) logic [3:0]         in_slots;
    (* maxfan = 64 *) logic [DW_LOG2-1:0] in_bit_pos;
    logic [11:0]         in_beats_rcvd;
    logic [5:0]          extract_blk;

    logic                i0_valid;
    logic [5:0]          i0_blk;
    (* maxfan = 64 *) logic [5:0] i0_amt;
    logic [I0_W-1:0]     i0_vec;          // No reset

    logic                i1_valid;
    logic [5:0]          i1_blk;
    (* maxfan = 64 *) logic [2:0] i1_amt;
    logic [I1_W-1:0]     i1_vec;          // No reset

    logic                i2_valid;
    logic [5:0]          i2_blk;
    logic [Z_MAX-1:0]    i2_vec;          // No reset

    // ------------------------------------------------------------------------
    // Edge Fetch & 4-Stage Pipelined mod_z (F0 -> F0B -> F1 -> F2 -> F3 -> F3B -> F4)
    //   F0B is a preserved fabric FF isolating M20K ROM Tco from mod_z logic.
    // ------------------------------------------------------------------------
    logic [8:0] edge_idx;
    logic [8:0] edge_end;

    logic       f0_valid;
    pipe_mode_t f0_mode;
    logic [5:0] f0_row;
    logic [4:0] f0_col;
    logic       f0_last;
    logic [8:0] f0_raw_shift;

    (* preserve *) logic       f0b_valid;
    (* preserve *) pipe_mode_t f0b_mode;
    (* preserve *) logic [5:0] f0b_row;
    (* preserve *) logic [4:0] f0b_col;
    (* preserve *) logic       f0b_last;
    (* preserve *) logic [8:0] f0b_raw_shift;

    logic       f1_valid;
    pipe_mode_t f1_mode;
    logic [5:0] f1_row;
    logic [4:0] f1_col;
    logic       f1_last;
    logic [8:0] f1_rem;

    logic       f2_valid;
    pipe_mode_t f2_mode;
    logic [5:0] f2_row;
    logic [4:0] f2_col;
    logic       f2_last;
    logic [8:0] f2_rem;

    logic       f3_valid;
    pipe_mode_t f3_mode;
    logic [5:0] f3_row;
    logic [4:0] f3_col;
    logic       f3_last;
    logic [8:0] f3_rem;

    logic       f3b_valid;
    pipe_mode_t f3b_mode;
    logic [5:0] f3b_row;
    logic [4:0] f3b_col;
    logic       f3b_last;
    logic [8:0] f3b_eff_shift;

    logic       f4_valid;
    pipe_mode_t f4_mode;
    logic [5:0] f4_row;
    logic       f4_last;
    (* maxfan = 64 *) logic [8:0] f4_rshift;
    (* maxfan = 64 *) logic [8:0] f4_lshift;
    (* maxfan = 64 *) logic       f4_use_vec_reg;
    logic [Z_MAX-1:0] f4_vec_reg;         // No reset

    // ------------------------------------------------------------------------
    // 3-Stage Low-Fanout Barrel Shifter + Registered Writeback (A0 -> A1 -> B -> C)
    // ------------------------------------------------------------------------
    logic       stA0_valid;
    pipe_mode_t stA0_mode;
    logic [5:0] stA0_row;
    logic       stA0_last;
    (* maxfan = 64 *) logic [5:0] stA0_rlo;
    (* maxfan = 64 *) logic [5:0] stA0_llo;
    logic [Z_MAX-1:0] stA0_rvec;          // No reset
    logic [Z_MAX-1:0] stA0_lvec;          // No reset

    logic       stA1_valid;
    pipe_mode_t stA1_mode;
    logic [5:0] stA1_row;
    logic       stA1_last;
    (* maxfan = 64 *) logic [2:0] stA1_rfine;
    (* maxfan = 64 *) logic [2:0] stA1_lfine;
    logic [Z_MAX-1:0] stA1_rvec;          // No reset
    logic [Z_MAX-1:0] stA1_lvec;          // No reset

    logic       stB_valid;
    pipe_mode_t stB_mode;
    logic [5:0] stB_row;
    logic       stB_last;
    logic [Z_MAX-1:0] stB_rot_vec;        // No reset

    // Core & extension parity accumulators (no reset; cleared in ST_PREP / ST_CORE_WB)
    logic [Z_MAX-1:0] lam [0:3];
    logic [Z_MAX-1:0] ext_acc;
    logic [Z_MAX-1:0] p1_reg;
    logic [Z_MAX-1:0] p2_reg;
    logic [Z_MAX-1:0] p3_reg;
    logic [1:0]       wb_idx;

    // ------------------------------------------------------------------------
    // ST_OUT: Position-invariant 4-stage streaming feeder (O0..O3) -> out_buf
    // ------------------------------------------------------------------------
    logic [OUT_BUF_W-1:0] out_buf;        // No reset
    logic [10:0]          out_fill;
    logic [11:0]          out_beats_sent;
    logic [11:0]          out_beats_rem_m1;
    logic                 out_last_beat_r;
    logic [6:0]           rd_blk;
    logic [6:0]           pushed_blks;
    logic [DW_LOG2-1:0]   plan_mod_dw;

    logic                 o0_valid;
    (* maxfan = 64 *) logic       o0_sel; // 0: x_rd_data, 1: p_rd_data
    (* maxfan = 64 *) logic [7:0] o0_amt;

    logic                 o1_valid;
    (* maxfan = 64 *) logic [5:0] o1_amt;
    logic [OUT_BUF_W-1:0] o1_vec;         // No reset

    logic                 o2_valid;
    (* maxfan = 64 *) logic [2:0] o2_amt;
    logic [OUT_BUF_W-1:0] o2_vec;         // No reset

    logic                 o3_valid;
    logic [OUT_BUF_W-1:0] o3_vec;         // No reset

    // ------------------------------------------------------------------------
    // Combinational datapath & control signals
    // ------------------------------------------------------------------------
    logic [3:0]            z_dec;
    logic                  z_ok;
    logic [2:0]            z_i_ls;
    logic [DATA_WIDTH-1:0] in_word_swizzled;

    // ST_LOAD combinational helpers
    logic [11:0]           in_avail_bits;
    logic [11:0]           in_need_bits;
    logic                  extract_en;
    logic                  push_in;
    logic [3:0]            adv_slots;
    logic [3:0]            slots_after_adv;
    logic [7:0]            in_pos8;
    logic [639:0]          in_win640;
    logic [IN_BUF_W-1:0]   in_buf_next;

    // Compute pipeline helpers
    logic                  pipe_busy;
    logic [Z_MAX-1:0]      a0_in_vec;
    logic [8:0]            prep_s_inv_mod;

    // Single-port RAM read/write control
    logic                  x_wr_en;
    logic [4:0]            x_wr_addr;
    logic [Z_MAX-1:0]      x_wr_data;
    logic                  x_rd_en;
    logic [4:0]            x_rd_addr;

    logic                  p_wr_en;
    logic [5:0]            p_wr_addr;
    logic [Z_MAX-1:0]      p_wr_data;
    logic                  p_rd_en;
    logic [5:0]            p_rd_addr;

    // ST_OUT combinational helpers
    logic                  pop_beat;
    logic [10:0]           fill_after_pop;
    logic [OUT_BUF_W-1:0]  buf_after_pop;
    logic                  can_push;
    logic                  o_pipe_en;
    logic                  o_rd_issue;
    logic [Z_MAX-1:0]      o0_src_blk;
    logic [7:0]            plan_mod8;

    always_comb begin
        // Start-time Z decode
        z_dec  = decode_z(z);
        z_ok   = z_dec[3];
        z_i_ls = z_dec[2:0];

        in_word_swizzled = swizzle_word(in_data);

        // Status & input handshake (registered-state only -> zero external loop)
        busy     = (state != ST_IDLE);
        in_ready = (state == ST_LOAD) && (in_beats_rcvd < in_beats_total) && (in_slots < IN_SLOTS[3:0]);

        // ST_LOAD slot FIFO calculations
        in_avail_bits   = {8'd0, in_slots} << DW_LOG2;
        in_need_bits    = { {(12 - DW_LOG2){1'b0}}, in_bit_pos } + {3'd0, z_reg};
        extract_en      = (state == ST_LOAD) && (extract_blk < kb_reg) && (in_avail_bits >= in_need_bits);
        push_in         = in_valid && in_ready;
        adv_slots       = extract_en ? in_need_bits[DW_LOG2 +: 4] : 4'd0;
        slots_after_adv = in_slots - adv_slots;

        in_pos8 = '0;
        in_pos8[DW_LOG2-1:0] = in_bit_pos;

        // Zero-pad or slice in_buf to 640 bits for Stage I0 coarse extraction
        if (IN_BUF_W >= 640) begin
            in_win640 = in_buf[639:0];
        end else begin
            in_win640 = '0;
            in_win640[IN_BUF_W-1:0] = in_buf;
        end

        // Fixed-offset slot right shift (by 0..IN_SLOTS-1 beats) + fixed-offset beat write
        in_buf_next = in_buf;
        for (int s = 0; s < IN_SLOTS; s++) begin
            if (adv_slots == s[3:0]) begin
                in_buf_next = in_buf >> (s * DATA_WIDTH);
            end
        end
        if (push_in) begin
            for (int s = 0; s < IN_SLOTS; s++) begin
                if (slots_after_adv == s[3:0]) begin
                    in_buf_next[s * DATA_WIDTH +: DATA_WIDTH] = in_word_swizzled;
                end
            end
        end

        // Compute pipeline activity & Stage A0 input mux
        pipe_busy      = f0_valid || f0b_valid || f1_valid || f2_valid || f3_valid ||
                         f3b_valid || f4_valid || stA0_valid || stA1_valid || stB_valid;
        a0_in_vec      = f4_use_vec_reg ? f4_vec_reg : x_rd_data;
        prep_s_inv_mod = mod_z_k0(s_inv_rem, z_reg);

        // ST_OUT combinational control (pre-registered out_last_beat_r eliminates 12b add+cmp!)
        out_valid = (state == ST_OUT) &&
                    ((out_fill >= DATA_WIDTH[10:0]) ||
                     ((pushed_blks == n_short_reg) && (out_fill != 11'd0)));
        out_last  = out_valid && out_last_beat_r;
        out_data  = swizzle_word(out_buf[DATA_WIDTH-1:0]);

        pop_beat       = out_valid && out_ready;
        fill_after_pop = pop_beat
                       ? ((out_fill >= DATA_WIDTH[10:0]) ? (out_fill - DATA_WIDTH[10:0]) : 11'd0)
                       : out_fill;
        buf_after_pop  = pop_beat
                       ? {{DATA_WIDTH{1'b0}}, out_buf[OUT_BUF_W-1:DATA_WIDTH]}
                       : out_buf;

        // Position-invariant packer invariant: only push when fill_after_pop < DATA_WIDTH,
        // so fill_after_pop == (pushed_blks * Z) % DATA_WIDTH always!
        can_push   = (state == ST_OUT) && (!out_valid || out_ready) && (fill_after_pop < DATA_WIDTH[10:0]);
        o_pipe_en  = (state == ST_OUT) && (!o3_valid || can_push);
        o_rd_issue = o_pipe_en && (rd_blk < n_short_reg);
        o0_src_blk = o0_sel ? p_rd_data : x_rd_data;

        plan_mod8 = '0;
        plan_mod8[DW_LOG2-1:0] = plan_mod_dw;

        // Unified single write-port / single read-port muxes for x_mem and p_mem
        x_wr_en   = 1'b0;
        x_wr_addr = 5'd0;
        x_wr_data = '0;
        if (i2_valid) begin
            x_wr_en   = 1'b1;
            x_wr_addr = i2_blk[4:0];
            x_wr_data = i2_vec;
        end else if (stB_valid && (stB_mode == MODE_SOLVE_P0)) begin
            x_wr_en   = 1'b1;
            x_wr_addr = kb_reg[4:0];
            x_wr_data = stB_rot_vec;
        end else if (state == ST_CORE_WB) begin
            x_wr_en   = 1'b1;
            x_wr_addr = kb_reg[4:0] + {3'd0, wb_idx};
            case (wb_idx)
                2'd1:    x_wr_data = p1_reg;
                2'd2:    x_wr_data = p2_reg;
                default: x_wr_data = p3_reg;
            endcase
        end

        x_rd_en   = 1'b0;
        x_rd_addr = 5'd0;
        if (f3b_valid) begin
            x_rd_en   = 1'b1;
            x_rd_addr = f3b_col;
        end else if (o_rd_issue && (rd_blk < {1'b0, sys_out_blks})) begin
            x_rd_en   = 1'b1;
            x_rd_addr = rd_blk[4:0] + 5'd2;
        end

        p_wr_en   = 1'b0;
        p_wr_addr = 6'd0;
        p_wr_data = '0;
        if (stB_valid && (stB_mode == MODE_SOLVE_P0)) begin
            p_wr_en   = 1'b1;
            p_wr_addr = 6'd0;
            p_wr_data = stB_rot_vec;
        end else if (state == ST_CORE_WB) begin
            p_wr_en   = 1'b1;
            p_wr_addr = {4'd0, wb_idx};
            case (wb_idx)
                2'd1:    p_wr_data = p1_reg;
                2'd2:    p_wr_data = p2_reg;
                default: p_wr_data = p3_reg;
            endcase
        end else if (stB_valid && (stB_mode == MODE_EXT_ACC) && stB_last) begin
            p_wr_en   = 1'b1;
            p_wr_addr = stB_row;
            p_wr_data = ext_acc ^ stB_rot_vec;
        end

        p_rd_en   = o_rd_issue && (rd_blk >= {1'b0, sys_out_blks});
        p_rd_addr = rd_blk[5:0] - sys_out_blks;
    end

    // ------------------------------------------------------------------------
    // Simple Dual-Port RAM Processes (1W / 1 registered R — M20K / BRAM clean)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (x_wr_en) begin
            x_mem[x_wr_addr] <= x_wr_data;
        end
        if (x_rd_en) begin
            x_rd_data <= x_mem[x_rd_addr];
        end
    end

    always_ff @(posedge clk) begin
        if (p_wr_en) begin
            p_mem[p_wr_addr] <= p_wr_data;
        end
        if (p_rd_en) begin
            p_rd_data <= p_mem[p_rd_addr];
        end
    end

    // ------------------------------------------------------------------------
    // Wide Datapath Registers (NO synchronous reset -> eliminates reset fanout)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        // ST_PREP wide mask & sequential lam clear
        if (state == ST_PREP) begin
            case (prep_step)
                3'd0: begin
                    z_mask_reg <= make_z_mask(z_reg);
                    lam[0]     <= '0;
                end
                3'd1: lam[1] <= '0;
                3'd2: lam[2] <= '0;
                3'd3: lam[3] <= '0;
                3'd4: ext_acc <= '0;
                default: begin end
            endcase
        end

        // ST_LOAD fixed-slot buffer & 3-stage streaming extractor
        if (state == ST_LOAD && (extract_en || push_in)) begin
            in_buf <= in_buf_next;
        end
        if (extract_en) begin
            i0_vec <= in_win640 >> {in_pos8[7:6], 6'd0};
        end
        if (i0_valid) begin
            i1_vec <= i0_vec >> {i0_amt[5:3], 3'd0};
        end
        if (i1_valid) begin
            i2_vec <= (i1_vec[I1_W-1:0] >> i1_amt) & z_mask_reg;
        end

        // Stage A0: Super-coarse shift (multiples of 64: 6:1 / 7:1 mux)
        if (f4_valid) begin
            stA0_rvec <= a0_in_vec >> {f4_rshift[8:6], 6'd0};
            if (f4_lshift[8:6] >= 3'd6) begin
                stA0_lvec <= '0;
            end else begin
                stA0_lvec <= a0_in_vec << {f4_lshift[8:6], 6'd0};
            end
        end

        // Stage A1: Mid shift (multiples of 8: 8:1 mux)
        if (stA0_valid) begin
            stA1_rvec <= stA0_rvec >> {stA0_rlo[5:3], 3'd0};
            stA1_lvec <= stA0_lvec << {stA0_llo[5:3], 3'd0};
        end

        // Stage B: Fine shift (0..7: 8:1 mux) + OR + mask -> registered stB_rot_vec
        if (stA1_valid) begin
            stB_rot_vec <= ((stA1_rvec >> stA1_rfine) | (stA1_lvec << stA1_lfine)) & z_mask_reg;
        end

        // Stage C: Registered 1-LUT-level GF(2) accumulation / core parity capture
        if (stB_valid) begin
            case (stB_mode)
                MODE_CORE_ACC: begin
                    lam[stB_row[1:0]] <= lam[stB_row[1:0]] ^ stB_rot_vec;
                end
                MODE_SOLVE_P0: begin
                    f4_vec_reg <= stB_rot_vec;
                end
                MODE_SOLVE_Q: begin
                    p1_reg <= lam[0] ^ stB_rot_vec;
                    p3_reg <= lam[3] ^ stB_rot_vec;
                    if (bg_reg) begin
                        p2_reg <= lam[2] ^ lam[3] ^ stB_rot_vec;
                    end else begin
                        p2_reg <= lam[1] ^ lam[0] ^ stB_rot_vec;
                    end
                end
                MODE_EXT_ACC: begin
                    if (stB_last) begin
                        ext_acc <= '0;
                    end else begin
                        ext_acc <= ext_acc ^ stB_rot_vec;
                    end
                end
                default: begin end
            endcase
        end else if (state == ST_CORE_DRAIN && !pipe_busy) begin
            f4_vec_reg <= lam[0] ^ lam[1] ^ lam[2] ^ lam[3];
        end else if (state == ST_CORE_WB && wb_idx == 2'd3) begin
            ext_acc <= '0;
        end

        // ST_OUT 3-stage streaming shifter (O1..O3) + O4 out_buf merge
        if (state == ST_EXT_DRAIN && !pipe_busy) begin
            out_buf <= '0;
        end else if (state == ST_OUT) begin
            if (o_pipe_en) begin
                if (o0_valid) begin
                    o1_vec <= {{DATA_WIDTH{1'b0}}, o0_src_blk} << {o0_amt[7:6], 6'd0};
                end
                if (o1_valid) begin
                    o2_vec <= o1_vec << {o1_amt[5:3], 3'd0};
                end
                if (o2_valid) begin
                    o3_vec <= o2_vec << o2_amt[2:0];
                end
            end

            if (pop_beat && out_last) begin
                out_buf <= '0;
            end else if (o3_valid && can_push) begin
                out_buf <= buf_after_pop | o3_vec;
            end else if (pop_beat) begin
                out_buf <= buf_after_pop;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Control FSM & Pipeline Metadata Registers (compact synchronous reset)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state              <= ST_IDLE;
            done               <= 1'b0;
            error              <= 1'b0;
            bg_reg             <= 1'b1;
            z_reg              <= 9'd2;
            i_ls_reg           <= 3'd0;
            prep_step          <= 3'd0;
            kb_reg             <= 6'd22;
            sys_out_blks       <= 6'd20;
            n_short_reg        <= 7'd66;
            core_start_reg     <= 9'd0;
            core_end_reg       <= 9'd0;
            ext_start_reg      <= 9'd0;
            ext_end_reg        <= 9'd0;
            start_in_bits_reg  <= 15'd0;
            start_out_bits_reg <= 16'd0;
            in_beats_total     <= 12'd0;
            out_beats_total    <= 12'd0;
            s_inv_rem          <= 9'd0;
            s_inv_eff_reg      <= 9'd0;
            s_top_eff_reg      <= 9'd0;
            in_slots           <= 4'd0;
            in_bit_pos         <= '0;
            in_beats_rcvd      <= 12'd0;
            extract_blk        <= 6'd0;
            i0_valid           <= 1'b0;
            i0_blk             <= 6'd0;
            i0_amt             <= 6'd0;
            i1_valid           <= 1'b0;
            i1_blk             <= 6'd0;
            i1_amt             <= 3'd0;
            i2_valid           <= 1'b0;
            i2_blk             <= 6'd0;
            edge_idx           <= 9'd0;
            edge_end           <= 9'd0;
            f0_valid           <= 1'b0;
            f0_mode            <= MODE_CORE_ACC;
            f0_row             <= 6'd0;
            f0_col             <= 5'd0;
            f0_last            <= 1'b0;
            f0_raw_shift       <= 9'd0;
            f0b_valid          <= 1'b0;
            f0b_mode           <= MODE_CORE_ACC;
            f0b_row            <= 6'd0;
            f0b_col            <= 5'd0;
            f0b_last           <= 1'b0;
            f0b_raw_shift      <= 9'd0;
            f1_valid           <= 1'b0;
            f1_mode            <= MODE_CORE_ACC;
            f1_row             <= 6'd0;
            f1_col             <= 5'd0;
            f1_last            <= 1'b0;
            f1_rem             <= 9'd0;
            f2_valid           <= 1'b0;
            f2_mode            <= MODE_CORE_ACC;
            f2_row             <= 6'd0;
            f2_col             <= 5'd0;
            f2_last            <= 1'b0;
            f2_rem             <= 9'd0;
            f3_valid           <= 1'b0;
            f3_mode            <= MODE_CORE_ACC;
            f3_row             <= 6'd0;
            f3_col             <= 5'd0;
            f3_last            <= 1'b0;
            f3_rem             <= 9'd0;
            f3b_valid          <= 1'b0;
            f3b_mode           <= MODE_CORE_ACC;
            f3b_row            <= 6'd0;
            f3b_col            <= 5'd0;
            f3b_last           <= 1'b0;
            f3b_eff_shift      <= 9'd0;
            f4_valid           <= 1'b0;
            f4_mode            <= MODE_CORE_ACC;
            f4_row             <= 6'd0;
            f4_last            <= 1'b0;
            f4_rshift          <= 9'd0;
            f4_lshift          <= 9'd0;
            f4_use_vec_reg     <= 1'b0;
            stA0_valid         <= 1'b0;
            stA0_mode          <= MODE_CORE_ACC;
            stA0_row           <= 6'd0;
            stA0_last          <= 1'b0;
            stA0_rlo           <= 6'd0;
            stA0_llo           <= 6'd0;
            stA1_valid         <= 1'b0;
            stA1_mode          <= MODE_CORE_ACC;
            stA1_row           <= 6'd0;
            stA1_last          <= 1'b0;
            stA1_rfine         <= 3'd0;
            stA1_lfine         <= 3'd0;
            stB_valid          <= 1'b0;
            stB_mode           <= MODE_CORE_ACC;
            stB_row            <= 6'd0;
            stB_last           <= 1'b0;
            wb_idx             <= 2'd0;
            out_fill           <= 11'd0;
            out_beats_sent     <= 12'd0;
            out_beats_rem_m1   <= 12'd0;
            out_last_beat_r    <= 1'b0;
            rd_blk             <= 7'd0;
            pushed_blks        <= 7'd0;
            plan_mod_dw        <= '0;
            o0_valid           <= 1'b0;
            o0_sel             <= 1'b0;
            o0_amt             <= 8'd0;
            o1_valid           <= 1'b0;
            o1_amt             <= 6'd0;
            o2_valid           <= 1'b0;
            o2_amt             <= 3'd0;
            o3_valid           <= 1'b0;
        end else begin
            // Default single-cycle pulses / stage valids
            done     <= 1'b0;
            i0_valid <= 1'b0;
            f0_valid <= 1'b0;

            // ----------------------------------------------------------------
            // Input extractor metadata pipeline (I0 -> I1 -> I2)
            // ----------------------------------------------------------------
            if (extract_en) begin
                i0_valid <= 1'b1;
                i0_blk   <= extract_blk;
                i0_amt   <= in_pos8[5:0];
            end
            i1_valid <= i0_valid;
            if (i0_valid) begin
                i1_blk <= i0_blk;
                i1_amt <= i0_amt[2:0];
            end
            i2_valid <= i1_valid;
            if (i1_valid) begin
                i2_blk <= i1_blk;
            end

            // ----------------------------------------------------------------
            // Edge Fetch & Mod-Z metadata pipeline (F0 -> F0B -> F1 -> F2 -> F3 -> F3B -> F4)
            // ----------------------------------------------------------------
            f0b_valid <= f0_valid;
            if (f0_valid) begin
                f0b_mode      <= f0_mode;
                f0b_row       <= f0_row;
                f0b_col       <= f0_col;
                f0b_last      <= f0_last;
                f0b_raw_shift <= f0_raw_shift;
            end

            f1_valid <= f0b_valid;
            if (f0b_valid) begin
                f1_mode <= f0b_mode;
                f1_row  <= f0b_row;
                f1_col  <= f0b_col;
                f1_last <= f0b_last;
                f1_rem  <= mod_z_k65(f0b_raw_shift, z_reg);
            end

            f2_valid <= f1_valid;
            if (f1_valid) begin
                f2_mode <= f1_mode;
                f2_row  <= f1_row;
                f2_col  <= f1_col;
                f2_last <= f1_last;
                f2_rem  <= mod_z_k43(f1_rem, z_reg);
            end

            f3_valid <= f2_valid;
            if (f2_valid) begin
                f3_mode <= f2_mode;
                f3_row  <= f2_row;
                f3_col  <= f2_col;
                f3_last <= f2_last;
                f3_rem  <= mod_z_k21(f2_rem, z_reg);
            end

            f3b_valid <= f3_valid;
            if (f3_valid) begin
                f3b_mode      <= f3_mode;
                f3b_row       <= f3_row;
                f3b_col       <= f3_col;
                f3b_last      <= f3_last;
                f3b_eff_shift <= mod_z_k0(f3_rem, z_reg);
            end

            f4_valid <= f3b_valid;
            if (f3b_valid) begin
                f4_mode        <= f3b_mode;
                f4_row         <= f3b_row;
                f4_last        <= f3b_last;
                f4_rshift      <= f3b_eff_shift;
                f4_lshift      <= z_reg - f3b_eff_shift;
                f4_use_vec_reg <= 1'b0;
            end

            // ----------------------------------------------------------------
            // Barrel Shifter metadata pipeline (F4 -> A0 -> A1 -> B)
            // ----------------------------------------------------------------
            stA0_valid <= f4_valid;
            if (f4_valid) begin
                stA0_mode <= f4_mode;
                stA0_row  <= f4_row;
                stA0_last <= f4_last;
                stA0_rlo  <= f4_rshift[5:0];
                stA0_llo  <= f4_lshift[5:0];
            end

            stA1_valid <= stA0_valid;
            if (stA0_valid) begin
                stA1_mode  <= stA0_mode;
                stA1_row   <= stA0_row;
                stA1_last  <= stA0_last;
                stA1_rfine <= stA0_rlo[2:0];
                stA1_lfine <= stA0_llo[2:0];
            end

            stB_valid <= stA1_valid;
            if (stA1_valid) begin
                stB_mode <= stA1_mode;
                stB_row  <= stA1_row;
                stB_last <= stA1_last;
            end

            // Stage C transitions for core parity solve
            if (stB_valid) begin
                if (stB_mode == MODE_SOLVE_P0) begin
                    f4_valid       <= 1'b1;
                    f4_mode        <= MODE_SOLVE_Q;
                    f4_row         <= 6'd0;
                    f4_last        <= 1'b0;
                    f4_rshift      <= s_top_eff_reg;
                    f4_lshift      <= z_reg - s_top_eff_reg;
                    f4_use_vec_reg <= 1'b1;
                    state          <= ST_SOLVE_Q;
                end else if (stB_mode == MODE_SOLVE_Q) begin
                    wb_idx <= 2'd1;
                    state  <= ST_CORE_WB;
                end
            end

            // ----------------------------------------------------------------
            // Main Control FSM
            // ----------------------------------------------------------------
            case (state)
                ST_IDLE: begin
                    if (start) begin
                        if (!z_ok) begin
                            error <= 1'b1;
                        end else begin
                            error     <= 1'b0;
                            bg_reg    <= basegraph;
                            z_reg     <= z;
                            i_ls_reg  <= z_i_ls;
                            prep_step <= 3'd0;
                            state     <= ST_PREP;
                        end
                    end
                end

                ST_PREP: begin
                    case (prep_step)
                        3'd0: begin
                            kb_reg         <= bg_reg ? 6'd22 : 6'd10;
                            sys_out_blks   <= bg_reg ? 6'd20 : 6'd8;
                            n_short_reg    <= bg_reg ? 7'd66 : 7'd50;
                            core_start_reg <= bg_reg ? BG1_CORE_START[8:0] : BG2_CORE_START[8:0];
                            core_end_reg   <= bg_reg ? BG1_CORE_END[8:0]   : BG2_CORE_END[8:0];
                            ext_start_reg  <= bg_reg ? BG1_EXT_START[8:0]  : BG2_EXT_START[8:0];
                            ext_end_reg    <= bg_reg ? BG1_EXT_END[8:0]    : BG2_EXT_END[8:0];
                            if (bg_reg) begin
                                start_in_bits_reg  <= ({6'd0, z_reg} << 4) + ({6'd0, z_reg} << 2) + ({6'd0, z_reg} << 1);
                                start_out_bits_reg <= ({7'd0, z_reg} << 6) + ({7'd0, z_reg} << 1);
                            end else begin
                                start_in_bits_reg  <= ({6'd0, z_reg} << 3) + ({6'd0, z_reg} << 1);
                                start_out_bits_reg <= ({7'd0, z_reg} << 5) + ({7'd0, z_reg} << 4) + ({7'd0, z_reg} << 1);
                            end
                            s_inv_rem <= bg_reg ? BG1_CORE_S_INV[i_ls_reg] : BG2_CORE_S_INV[i_ls_reg];
                            prep_step <= 3'd1;
                        end
                        3'd1: begin
                            in_beats_total  <= (start_in_bits_reg  + DATA_WIDTH - 1) >> DW_LOG2;
                            out_beats_total <= (start_out_bits_reg + DATA_WIDTH - 1) >> DW_LOG2;
                            s_inv_rem       <= mod_z_k65(s_inv_rem, z_reg);
                            prep_step       <= 3'd2;
                        end
                        3'd2: begin
                            s_inv_rem <= mod_z_k43(s_inv_rem, z_reg);
                            prep_step <= 3'd3;
                        end
                        3'd3: begin
                            s_inv_rem <= mod_z_k21(s_inv_rem, z_reg);
                            prep_step <= 3'd4;
                        end
                        default: begin
                            s_inv_eff_reg <= (prep_s_inv_mod == 9'd0) ? 9'd0 : (z_reg - prep_s_inv_mod);
                            s_top_eff_reg <= bg_reg ? BG1_CORE_S_TOP[i_ls_reg] : BG2_CORE_S_TOP[i_ls_reg];
                            in_slots      <= 4'd0;
                            in_bit_pos    <= '0;
                            in_beats_rcvd <= 12'd0;
                            extract_blk   <= 6'd0;
                            state         <= ST_LOAD;
                        end
                    endcase
                end

                ST_LOAD: begin
                    in_slots <= slots_after_adv + {3'd0, push_in};
                    if (push_in) begin
                        in_beats_rcvd <= in_beats_rcvd + 12'd1;
                    end
                    if (extract_en) begin
                        in_bit_pos <= in_need_bits[DW_LOG2-1:0];
                        if ((extract_blk + 6'd1) == kb_reg) begin
                            extract_blk <= kb_reg;
                            state       <= ST_LOAD_DRAIN;
                        end else begin
                            extract_blk <= extract_blk + 6'd1;
                        end
                    end
                end

                ST_LOAD_DRAIN: begin
                    if (!i0_valid && !i1_valid && !i2_valid) begin
                        edge_idx <= core_start_reg;
                        edge_end <= core_end_reg;
                        state    <= ST_CORE_ACC;
                    end
                end

                ST_CORE_ACC: begin
                    f0_valid     <= 1'b1;
                    f0_mode      <= MODE_CORE_ACC;
                    f0_row       <= LDPC_EDGE_ROW[edge_idx];
                    f0_col       <= LDPC_EDGE_COL[edge_idx];
                    f0_last      <= LDPC_EDGE_LAST[edge_idx];
                    f0_raw_shift <= LDPC_EDGE_SHIFT[{i_ls_reg, edge_idx}];
                    if (edge_idx == edge_end) begin
                        state <= ST_CORE_DRAIN;
                    end else begin
                        edge_idx <= edge_idx + 9'd1;
                    end
                end

                ST_CORE_DRAIN: begin
                    if (!pipe_busy) begin
                        f4_valid       <= 1'b1;
                        f4_mode        <= MODE_SOLVE_P0;
                        f4_row         <= 6'd0;
                        f4_last        <= 1'b0;
                        f4_rshift      <= s_inv_eff_reg;
                        f4_lshift      <= z_reg - s_inv_eff_reg;
                        f4_use_vec_reg <= 1'b1;
                        state          <= ST_SOLVE_P0;
                    end
                end

                ST_SOLVE_P0: begin
                    // Transition driven by Stage C completion of MODE_SOLVE_P0
                end

                ST_SOLVE_Q: begin
                    // Transition driven by Stage C completion of MODE_SOLVE_Q
                end

                ST_CORE_WB: begin
                    if (wb_idx == 2'd3) begin
                        edge_idx <= ext_start_reg;
                        edge_end <= ext_end_reg;
                        state    <= ST_EXT_ACC;
                    end else begin
                        wb_idx <= wb_idx + 2'd1;
                    end
                end

                ST_EXT_ACC: begin
                    f0_valid     <= 1'b1;
                    f0_mode      <= MODE_EXT_ACC;
                    f0_row       <= LDPC_EDGE_ROW[edge_idx];
                    f0_col       <= LDPC_EDGE_COL[edge_idx];
                    f0_last      <= LDPC_EDGE_LAST[edge_idx];
                    f0_raw_shift <= LDPC_EDGE_SHIFT[{i_ls_reg, edge_idx}];
                    if (edge_idx == edge_end) begin
                        state <= ST_EXT_DRAIN;
                    end else begin
                        edge_idx <= edge_idx + 9'd1;
                    end
                end

                ST_EXT_DRAIN: begin
                    if (!pipe_busy) begin
                        out_fill         <= 11'd0;
                        out_beats_sent   <= 12'd0;
                        out_beats_rem_m1 <= out_beats_total - 12'd1;
                        out_last_beat_r  <= (out_beats_total == 12'd1);
                        rd_blk           <= 7'd0;
                        pushed_blks      <= 7'd0;
                        plan_mod_dw      <= '0;
                        o0_valid         <= 1'b0;
                        o1_valid         <= 1'b0;
                        o2_valid         <= 1'b0;
                        o3_valid         <= 1'b0;
                        state            <= ST_OUT;
                    end
                end

                ST_OUT: begin
                    if (pop_beat && out_last_beat_r) begin
                        out_fill       <= 11'd0;
                        out_beats_sent <= out_beats_sent + 12'd1;
                        o0_valid       <= 1'b0;
                        o1_valid       <= 1'b0;
                        o2_valid       <= 1'b0;
                        o3_valid       <= 1'b0;
                        done           <= 1'b1;
                        state          <= ST_IDLE;
                    end else begin
                        if (pop_beat) begin
                            out_beats_sent   <= out_beats_sent + 12'd1;
                            out_beats_rem_m1 <= out_beats_rem_m1 - 12'd1;
                            out_last_beat_r  <= (out_beats_rem_m1 == 12'd1);
                        end

                        if (o3_valid && can_push) begin
                            out_fill    <= fill_after_pop + {2'd0, z_reg};
                            pushed_blks <= pushed_blks + 7'd1;
                        end else if (pop_beat) begin
                            out_fill <= fill_after_pop;
                        end

                        // Lockstep stallable O0 -> O1 -> O2 -> O3 metadata pipeline
                        if (o_pipe_en) begin
                            if (rd_blk < n_short_reg) begin
                                o0_valid    <= 1'b1;
                                o0_sel      <= (rd_blk >= {1'b0, sys_out_blks});
                                o0_amt      <= plan_mod8;
                                rd_blk      <= rd_blk + 7'd1;
                                plan_mod_dw <= plan_mod_dw + z_reg[DW_LOG2-1:0];
                            end else begin
                                o0_valid <= 1'b0;
                            end

                            o1_valid <= o0_valid;
                            if (o0_valid) begin
                                o1_amt <= o0_amt[5:0];
                            end

                            o2_valid <= o1_valid;
                            if (o1_valid) begin
                                o2_amt <= o1_amt[2:0];
                            end

                            o3_valid <= o2_valid;
                        end
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end
endmodule
