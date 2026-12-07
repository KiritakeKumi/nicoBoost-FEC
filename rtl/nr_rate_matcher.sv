// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// Full 3GPP TS 38.212 Section 5.4.2 NR LDPC Rate Matcher & Bit Interleaver
//   (Arria 10 250+ MHz Pipelined Tile-Transpose Architecture)
// ============================================================================
// Coverage:
//   - Base Graph 1 (basegraph=1, kb=22, n_short=66) and BG2 (basegraph=0, kb=10, n_short=50)
//   - ALL 51 lifting sizes Z in {2..384}
//   - ALL 4 Redundancy Versions RV in {0, 1, 2, 3} with exact divider-free k0
//   - Full or limited circular buffer N_cb (1..n_short*Z; 0 clamps to full)
//   - Exact circular-buffer wrap for arbitrary E (including E > N_cb)
//   - Exact <NULL> filler skipping for n_filler in [0 .. (kb-2)*Z]
//   - Full 38.212 bit interleaving for q_m in {1, 2, 4, 6, 8}
//   - Native 256-bit AXI-Stream / Avalon-ST I/O (BIT_ORDER_MSB_IN_BYTE option)
//
// Architecture & Timing (250+ MHz Arria 10, 0 DSPs, 0 dividers):
//   - Circular buffer stored in even/odd 64x256-bit M20K banks (14 M20Ks total)
//     allowing 1-beat/cycle load AND arbitrary-offset 64-bit contiguous reads.
//   - 6-stage lockstep-stallable fetch/transpose pipeline (R0..R5) operating at
//     up to 64 bits/cycle (16 Gbps @ 250 MHz) across ALL q_m in {1,2,4,6,8}.
//   - Every non-final tile has length 64*q_m in {64, 128, 256, 384, 512} bits
//     (exact multiples of 64 bits), so output packing into out_buf[767:0] uses
//     only a 4-to-1 64-bit-aligned mux (1 LUT level, zero wide barrel shifters!).
//   - Zero synchronous reset on wide datapath/tile/buffer FFs.
// ============================================================================
module nr_rate_matcher #(
    parameter int DATA_WIDTH            = 256,   // Fixed 256-bit native wide bus
    parameter bit BIT_ORDER_MSB_IN_BYTE = 1'b0
) (
    input  logic                  clk,
    input  logic                  rst,
    // Control & configuration (latched on start && !busy)
    input  logic                  start,
    input  logic                  basegraph,     // 1 = BG1, 0 = BG2
    input  logic [8:0]            z,             // Lifting size Z in {2..384}
    input  logic [1:0]            rv,            // Redundancy version 0..3
    input  logic [3:0]            q_m,           // Modulation order in {1, 2, 4, 6, 8}
    input  logic [19:0]           e,             // Rate-matched output bits E (>0, E % q_m == 0)
    input  logic [14:0]           ncb,           // Circular buffer size (0 or >n_short*Z -> full)
    input  logic [13:0]           n_filler,      // Number of systematic filler (<NULL>) bits
    // Input shortened codeword stream (n_short * Z bits, 256-bit beats)
    input  logic                  in_valid,
    output logic                  in_ready,
    input  logic [DATA_WIDTH-1:0] in_data,
    // Output rate-matched & interleaved stream (E bits, 256-bit beats)
    output logic                  out_valid,
    input  logic                  out_ready,
    output logic [DATA_WIDTH-1:0] out_data,
    output logic                  out_last,
    // Status
    output logic                  busy,
    output logic                  done,
    output logic                  error
);
    localparam int DW      = 256;
    localparam int DW_LOG2 = 8;

    // ------------------------------------------------------------------------
    // Pure helper functions
    // ------------------------------------------------------------------------
    function automatic logic [DW-1:0] swizzle_word(input logic [DW-1:0] w);
        logic [DW-1:0] res;
        if (BIT_ORDER_MSB_IN_BYTE) begin
            for (int b = 0; b < DW / 8; b++) begin
                for (int i = 0; i < 8; i++) begin
                    res[b*8 + i] = w[b*8 + (7 - i)];
                end
            end
        end else begin
            res = w;
        end
        return res;
    endfunction

    function automatic logic [63:0] make_mask64(input logic [6:0] nbits);
        logic [63:0] m;
        for (int i = 0; i < 64; i++) begin
            m[i] = (i < int'(nbits));
        end
        return m;
    endfunction

    // Compute num * ncb_val using pure shift-add (zero multipliers/DSPs).
    // BG1 RV numerators: 0, 17, 33, 56; BG2 RV numerators: 0, 13, 25, 43.
    function automatic logic [20:0] calc_rv_num_prod(
        input logic        bg,
        input logic [1:0]  rv_val,
        input logic [14:0] ncb_val
    );
        logic [20:0] n;
        n = {6'd0, ncb_val};
        if (bg) begin
            case (rv_val)
                2'd0:    return 21'd0;
                2'd1:    return (n << 4) + n;                         // 17 * Ncb
                2'd2:    return (n << 5) + n;                         // 33 * Ncb
                default: return (n << 6) - (n << 3);                  // 56 * Ncb
            endcase
        end else begin
            case (rv_val)
                2'd0:    return 21'd0;
                2'd1:    return (n << 3) + (n << 2) + n;              // 13 * Ncb
                2'd2:    return (n << 4) + (n << 3) + n;              // 25 * Ncb
                default: return (n << 5) + (n << 3) + (n << 1) + n;   // 43 * Ncb
            endcase
        end
    endfunction

    // ------------------------------------------------------------------------
    // FSM & Storage
    // ------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE    = 4'd0,
        ST_VAL0    = 4'd1,
        ST_VAL1    = 4'd2,
        ST_VAL2    = 4'd3,
        ST_VAL3    = 4'd10,
        ST_LOAD    = 4'd4,
        ST_PREP_K0 = 4'd5,
        ST_PREP_Q  = 4'd6,
        ST_PREP_M  = 4'd7,
        ST_PREP_P  = 4'd8,
        ST_RUN     = 4'd9
    } state_t;

    (* maxfan = 64 *) state_t state;

    // Latched job configuration
    logic        bg_reg;
    logic [8:0]  z_reg;
    logic [1:0]  rv_reg;
    (* maxfan = 64 *) logic [3:0] qm_reg;
    logic [19:0] e_reg;
    logic [14:0] ncb_in_reg;
    logic [13:0] n_filler_reg;

    // Derived job geometry (computed across registered ST_VAL0..ST_VAL2)
    logic        val_basic_ok;
    logic [14:0] sys_short_reg;    // (kb - 2) * Z
    logic [14:0] f0_raw_reg;
    logic [20:0] rv_num_prod_reg;
    logic [14:0] n_full_short;     // n_short * Z (<= 25344)
    logic [14:0] ncb_eff;          // min(ncb, n_full_short)
    logic [14:0] f0_reg;           // Filler start in [0..ncb_eff]
    logic [14:0] f1_reg;           // Filler end   in [0..ncb_eff]
    logic [14:0] hole_reg;         // f1_reg - f0_reg
    logic [14:0] n_eff_reg;        // ncb_eff - hole_reg
    logic [14:0] hi_len_reg;       // ncb_eff - f1_reg
    logic        has_lo_reg;       // (f0_reg != 0)
    logic        has_hi_reg;       // (ncb_eff > f1_reg)
    logic [14:0] k0_reg;
    logic [14:0] u0_reg;
    logic [19:0] rows_total;       // E / q_m
    logic [14:0] rows_mod;         // rows_total % n_eff_reg
    logic [7:0]  in_beats_total;   // ceil(n_full_short / 256) (<= 99)
    logic [7:0]  in_beats_rcvd;
    logic [15:0] out_beats_total;  // ceil(E / 256)
    logic [15:0] out_beats_sent;

    // Prep iterative divider/modulo registers (divider-free, 0 DSPs)
    logic [20:0] div_rem;
    logic [19:0] div_quot;
    logic [4:0]  div_step;
    logic [3:0]  ptr_init_idx;
    logic [14:0] init_rank;

    // Per-row physical circular-buffer pointers (zero cross-row paths, <=3 LUT levels!)
    //   ptr_cb[r]    : physical CB bit address in [0..ncb_eff-1]
    //   ptr_dist[r]  : remaining valid bits to current segment boundary (>=1)
    //   ptr_in_lo[r] : 1 = lower segment [0, f0), 0 = upper segment [f1, ncb_eff)
    logic [14:0] ptr_cb    [0:7];
    logic [14:0] ptr_dist  [0:7];
    logic        ptr_in_lo [0:7];

    // Even/odd 64x256-bit M20K circular buffer (14 M20Ks total)
    logic [DW-1:0] cb_even [0:63];
    logic [DW-1:0] cb_odd  [0:63];
    logic [DW-1:0] cb_even_d;
    logic [DW-1:0] cb_odd_d;

    // Issuer state in ST_RUN (cur_tile_cols_r & cur_rem_row_r registered -> <=5 LUT levels!)
    logic [19:0] rows_rem;
    logic [6:0]  cur_tile_cols_r;
    logic [6:0]  cur_rem_row_r;
    logic [3:0]  cur_row;
    logic [6:0]  seg_got;
    logic        issue_done;

    // 6-stage lockstep-stallable fetch/transpose pipeline (R0..R5)
    logic        r0_valid;
    logic        r0_odd;
    (* maxfan = 64 *) logic [7:0] r0_off;
    logic [6:0]  r0_len;
    logic [2:0]  r0_row;
    logic [5:0]  r0_dst_off;
    logic        r0_first;
    logic        r0_tile_last;
    logic [6:0]  r0_tile_cols;
    logic        r0_cb_last;

    logic        r1_valid;
    logic [126:0] r1_vec;          // No reset
    (* maxfan = 64 *) logic [5:0] r1_off;
    logic [6:0]  r1_len;
    logic [2:0]  r1_row;
    logic [5:0]  r1_dst_off;
    logic        r1_first;
    logic        r1_tile_last;
    logic [6:0]  r1_tile_cols;
    logic        r1_cb_last;

    logic        r2_valid;
    logic [70:0] r2_vec;           // No reset
    (* maxfan = 64 *) logic [2:0] r2_off;
    logic [6:0]  r2_len;
    logic [2:0]  r2_row;
    logic [5:0]  r2_dst_off;
    logic        r2_first;
    logic        r2_tile_last;
    logic [6:0]  r2_tile_cols;
    logic        r2_cb_last;

    logic        r3_valid;
    logic [63:0] r3_vec;           // No reset
    logic [2:0]  r3_row;
    (* maxfan = 64 *) logic [5:0] r3_dst_off;
    logic        r3_first;
    logic        r3_tile_last;
    logic [6:0]  r3_tile_cols;
    logic        r3_cb_last;

    logic [63:0] tile_row [0:7];   // No reset
    logic        r4_tile_done;
    logic [6:0]  r4_tile_cols;
    logic        r4_cb_last;

    // Stage R5 emit holding register -> 4:1 64-bit-aligned output packer
    logic        emit_valid;
    logic [511:0] emit_tile;       // No reset
    logic [9:0]  emit_bits;
    logic        emit_last;

    logic [767:0] out_buf;         // No reset
    logic [10:0]  out_fill;
    logic         all_emitted;

    // ------------------------------------------------------------------------
    // Combinational logic
    // ------------------------------------------------------------------------
    logic        cfg_qm_ok;
    logic        cfg_e_mod_ok;
    logic [14:0] val2_f0;
    logic [14:0] val2_f1;
    logic [14:0] val2_hole;
    logic [14:0] val2_n_eff;

    logic [DW-1:0] in_word_swizzled;
    logic          load_wr_even;
    logic          load_wr_odd;
    logic [5:0]    load_wr_addr;

    // Issuer combinational address math (independent per-row update -> 0 cross-row paths)
    logic [6:0]  cur_tile_cols;
    logic [6:0]  cur_rem_row;
    logic        row_hit_bnd   [0:7];
    logic        row_finishes  [0:7];
    logic [6:0]  row_seg_len   [0:7];
    logic        row_next_lo   [0:7];
    logic [14:0] row_next_cb   [0:7];
    logic [14:0] row_next_dist [0:7];
    logic [14:0] cur_cb_idx;
    logic        cur_row_finishes;
    logic [6:0]  cur_seg_len;
    logic [6:0]  cb_word_idx;
    logic [5:0]  cb_even_raddr;
    logic [5:0]  cb_odd_raddr;
    logic        issue_fire;

    // Pipeline & transpose combinational helpers
    logic [511:0] r0_win512;
    logic [63:0]  r4_shifted;
    logic [511:0] transposed_tile;
    logic [9:0]   r4_tile_bits;

    // Output packer combinational helpers
    logic         pop_beat;
    logic [10:0]  fill_after_pop;
    logic [767:0] buf_after_pop;
    logic         emit_push;
    logic         r_pipe_en;
    logic         ram_rd_en;

    always_comb begin
        // Registered-input validation helpers (used in ST_VAL0 / ST_VAL2)
        cfg_qm_ok = (qm_reg == 4'd1) || (qm_reg == 4'd2) || (qm_reg == 4'd4) || (qm_reg == 4'd6) || (qm_reg == 4'd8);
        case (qm_reg)
            4'd2:    cfg_e_mod_ok = (e_reg[0] == 1'b0);
            4'd4:    cfg_e_mod_ok = (e_reg[1:0] == 2'd0);
            4'd6:    cfg_e_mod_ok = (e_reg[0] == 1'b0); // divisibility by 3 checked in ST_PREP_Q
            4'd8:    cfg_e_mod_ok = (e_reg[2:0] == 3'd0);
            default: cfg_e_mod_ok = 1'b1;
        endcase

        val2_f0    = (f0_raw_reg > ncb_eff) ? ncb_eff : f0_raw_reg;
        val2_f1    = (sys_short_reg > ncb_eff) ? ncb_eff : sys_short_reg;
        val2_hole  = val2_f1 - val2_f0;
        val2_n_eff = ncb_eff - val2_hole;

        in_word_swizzled = swizzle_word(in_data);

        busy     = (state != ST_IDLE);
        in_ready = (state == ST_LOAD) && (in_beats_rcvd < in_beats_total);

        load_wr_even = in_valid && in_ready && (in_beats_rcvd[0] == 1'b0);
        load_wr_odd  = in_valid && in_ready && (in_beats_rcvd[0] == 1'b1);
        load_wr_addr = in_beats_rcvd[6:1];

        // Output stream & packer control
        out_valid = (state == ST_RUN) &&
                    ((out_fill >= 11'd256) || (all_emitted && (out_fill != 11'd0)));
        out_last  = out_valid && ((out_beats_sent + 16'd1) == out_beats_total);
        out_data  = swizzle_word(out_buf[DW-1:0]);

        pop_beat       = out_valid && out_ready;
        fill_after_pop = pop_beat
                       ? ((out_fill >= 11'd256) ? (out_fill - 11'd256) : 11'd0)
                       : out_fill;
        buf_after_pop  = pop_beat
                       ? {256'd0, out_buf[767:256]}
                       : out_buf;

        emit_push = emit_valid && (!out_valid || out_ready) && (fill_after_pop < 11'd256);
        r_pipe_en = (state == ST_RUN) && (!emit_valid || emit_push);

        // Issuer combinational address computation (registered cur_rem_row_r -> <=5 LUT levels!)
        cur_tile_cols = cur_tile_cols_r;
        cur_rem_row   = cur_rem_row_r;

        for (int r = 0; r < 8; r++) begin
            row_hit_bnd[r]   = (ptr_dist[r][14:7] == 8'd0) && (ptr_dist[r][6:0] <= cur_rem_row);
            row_finishes[r]  = (ptr_dist[r][14:7] != 8'd0) || (ptr_dist[r][6:0] >= cur_rem_row);
            row_seg_len[r]   = row_hit_bnd[r] ? ptr_dist[r][6:0] : cur_rem_row;
            row_next_lo[r]   = ptr_in_lo[r] ? (!has_hi_reg) : has_lo_reg;
            row_next_cb[r]   = row_hit_bnd[r] ? (row_next_lo[r] ? 15'd0  : f1_reg)     : (ptr_cb[r]   + {8'd0, cur_rem_row});
            row_next_dist[r] = row_hit_bnd[r] ? (row_next_lo[r] ? f0_reg : hi_len_reg) : (ptr_dist[r] - {8'd0, cur_rem_row});
        end

        cur_cb_idx       = ptr_cb[cur_row[2:0]];
        cur_row_finishes = row_finishes[cur_row[2:0]];
        cur_seg_len      = row_seg_len[cur_row[2:0]];

        cb_word_idx   = cur_cb_idx[14:8];
        cb_even_raddr = cb_word_idx[0] ? (cb_word_idx[6:1] + 6'd1) : cb_word_idx[6:1];
        cb_odd_raddr  = cb_word_idx[6:1];
        issue_fire    = r_pipe_en && !issue_done;
        ram_rd_en     = issue_fire;

        // Pipeline Stage R1 window assembly (even/odd swap)
        r0_win512 = r0_odd ? {cb_even_d, cb_odd_d} : {cb_odd_d, cb_even_d};

        // Pipeline Stage R4 shifted segment
        r4_shifted = r3_vec << r3_dst_off;

        // Stage R5 zero-LUT wire transpose (5-to-1 mux on qm_reg)
        transposed_tile = 512'd0;
        case (qm_reg)
            4'd1: begin
                r4_tile_bits = {3'd0, r4_tile_cols};
                for (int c = 0; c < 64; c++) begin
                    transposed_tile[c] = tile_row[0][c];
                end
            end
            4'd2: begin
                r4_tile_bits = {2'd0, r4_tile_cols, 1'b0};
                for (int c = 0; c < 64; c++) begin
                    transposed_tile[c*2 + 0] = tile_row[0][c];
                    transposed_tile[c*2 + 1] = tile_row[1][c];
                end
            end
            4'd4: begin
                r4_tile_bits = {1'b0, r4_tile_cols, 2'b00};
                for (int c = 0; c < 64; c++) begin
                    for (int r = 0; r < 4; r++) begin
                        transposed_tile[c*4 + r] = tile_row[r][c];
                    end
                end
            end
            4'd6: begin
                r4_tile_bits = {1'b0, r4_tile_cols, 2'b00} + {2'd0, r4_tile_cols, 1'b0};
                for (int c = 0; c < 64; c++) begin
                    for (int r = 0; r < 6; r++) begin
                        transposed_tile[c*6 + r] = tile_row[r][c];
                    end
                end
            end
            default: begin // q_m == 8
                r4_tile_bits = {r4_tile_cols, 3'b000};
                for (int c = 0; c < 64; c++) begin
                    for (int r = 0; r < 8; r++) begin
                        transposed_tile[c*8 + r] = tile_row[r][c];
                    end
                end
            end
        endcase
    end

    // ------------------------------------------------------------------------
    // Even / Odd Simple Dual-Port M20K RAMs (14 M20Ks total)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (load_wr_even) begin
            cb_even[load_wr_addr] <= in_word_swizzled;
        end
        if (ram_rd_en) begin
            cb_even_d <= cb_even[cb_even_raddr];
        end
    end

    always_ff @(posedge clk) begin
        if (load_wr_odd) begin
            cb_odd[load_wr_addr] <= in_word_swizzled;
        end
        if (ram_rd_en) begin
            cb_odd_d <= cb_odd[cb_odd_raddr];
        end
    end

    // ------------------------------------------------------------------------
    // Wide Datapath Registers (NO synchronous reset -> clean Arria 10 timing)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (state == ST_RUN) begin
            if (r_pipe_en) begin
                if (r0_valid) begin
                    r1_vec <= r0_win512[318:0] >> {r0_off[7:6], 6'd0};
                end
                if (r1_valid) begin
                    r2_vec <= r1_vec >> {r1_off[5:3], 3'd0};
                end
                if (r2_valid) begin
                    r3_vec <= (r2_vec[70:0] >> r2_off) & make_mask64(r2_len);
                end
                if (r3_valid) begin
                    if (r3_first) begin
                        tile_row[r3_row] <= r4_shifted;
                    end else begin
                        tile_row[r3_row] <= tile_row[r3_row] | r4_shifted;
                    end
                end
                if (r4_tile_done) begin
                    emit_tile <= transposed_tile;
                end
            end

            if (pop_beat && out_last) begin
                out_buf <= 768'd0;
            end else if (emit_push) begin
                // Position-invariant 64-bit-aligned 4-to-1 merge (1 LUT level!)
                case (fill_after_pop[7:6])
                    2'd0: out_buf <= buf_after_pop | {256'd0, emit_tile};
                    2'd1: out_buf <= buf_after_pop | {192'd0, emit_tile, 64'd0};
                    2'd2: out_buf <= buf_after_pop | {128'd0, emit_tile, 128'd0};
                    2'd3: out_buf <= buf_after_pop | {64'd0,  emit_tile, 192'd0};
                endcase
            end else if (pop_beat) begin
                out_buf <= buf_after_pop;
            end
        end else if (state == ST_PREP_P) begin
            out_buf <= 768'd0;
        end
    end

    // ------------------------------------------------------------------------
    // Control FSM & Compact Metadata Registers
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state           <= ST_IDLE;
            done            <= 1'b0;
            error           <= 1'b0;
            bg_reg          <= 1'b1;
            z_reg           <= 9'd2;
            rv_reg          <= 2'd0;
            qm_reg          <= 4'd1;
            e_reg           <= 20'd0;
            ncb_in_reg      <= 15'd0;
            n_filler_reg    <= 14'd0;
            val_basic_ok    <= 1'b0;
            sys_short_reg   <= 15'd0;
            f0_raw_reg      <= 15'd0;
            rv_num_prod_reg <= 21'd0;
            n_full_short    <= 15'd0;
            ncb_eff         <= 15'd0;
            f0_reg          <= 15'd0;
            f1_reg          <= 15'd0;
            hole_reg        <= 15'd0;
            n_eff_reg       <= 15'd0;
            hi_len_reg      <= 15'd0;
            has_lo_reg      <= 1'b0;
            has_hi_reg      <= 1'b0;
            k0_reg          <= 15'd0;
            u0_reg          <= 15'd0;
            rows_total      <= 20'd0;
            rows_mod        <= 15'd0;
            in_beats_total  <= 8'd0;
            in_beats_rcvd   <= 8'd0;
            out_beats_total <= 16'd0;
            out_beats_sent  <= 16'd0;
            div_rem         <= 21'd0;
            div_quot        <= 20'd0;
            div_step        <= 5'd0;
            ptr_init_idx    <= 4'd0;
            init_rank       <= 15'd0;
            for (int r = 0; r < 8; r++) begin
                ptr_cb[r]    <= 15'd0;
                ptr_dist[r]  <= 15'd1;
                ptr_in_lo[r] <= 1'b0;
            end
            rows_rem        <= 20'd0;
            cur_tile_cols_r <= 7'd0;
            cur_rem_row_r   <= 7'd0;
            cur_row         <= 4'd0;
            seg_got         <= 7'd0;
            issue_done      <= 1'b0;
            r0_valid        <= 1'b0;
            r0_odd          <= 1'b0;
            r0_off          <= 8'd0;
            r0_len          <= 7'd0;
            r0_row          <= 3'd0;
            r0_dst_off      <= 6'd0;
            r0_first        <= 1'b0;
            r0_tile_last    <= 1'b0;
            r0_tile_cols    <= 7'd0;
            r0_cb_last      <= 1'b0;
            r1_valid        <= 1'b0;
            r1_off          <= 6'd0;
            r1_len          <= 7'd0;
            r1_row          <= 3'd0;
            r1_dst_off      <= 6'd0;
            r1_first        <= 1'b0;
            r1_tile_last    <= 1'b0;
            r1_tile_cols    <= 7'd0;
            r1_cb_last      <= 1'b0;
            r2_valid        <= 1'b0;
            r2_off          <= 3'd0;
            r2_len          <= 7'd0;
            r2_row          <= 3'd0;
            r2_dst_off      <= 6'd0;
            r2_first        <= 1'b0;
            r2_tile_last    <= 1'b0;
            r2_tile_cols    <= 7'd0;
            r2_cb_last      <= 1'b0;
            r3_valid        <= 1'b0;
            r3_row          <= 3'd0;
            r3_dst_off      <= 6'd0;
            r3_first        <= 1'b0;
            r3_tile_last    <= 1'b0;
            r3_tile_cols    <= 7'd0;
            r3_cb_last      <= 1'b0;
            r4_tile_done    <= 1'b0;
            r4_tile_cols    <= 7'd0;
            r4_cb_last      <= 1'b0;
            emit_valid      <= 1'b0;
            emit_bits       <= 10'd0;
            emit_last       <= 1'b0;
            out_fill        <= 11'd0;
            all_emitted     <= 1'b0;
        end else begin
            done <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (start) begin
                        // Unconditionally latch raw input ports (0 combo logic on latch enables!)
                        error        <= 1'b0;
                        bg_reg       <= basegraph;
                        z_reg        <= z;
                        rv_reg       <= rv;
                        qm_reg       <= q_m;
                        e_reg        <= e;
                        ncb_in_reg   <= ncb;
                        n_filler_reg <= n_filler;
                        state        <= ST_VAL0;
                    end
                end

                ST_VAL0: begin
                    if (bg_reg) begin
                        n_full_short  <= ({6'd0, z_reg} << 6) + ({6'd0, z_reg} << 1);                  // 66 * Z
                        sys_short_reg <= ({6'd0, z_reg} << 4) + ({6'd0, z_reg} << 2);                  // 20 * Z
                    end else begin
                        n_full_short  <= ({6'd0, z_reg} << 5) + ({6'd0, z_reg} << 4) + ({6'd0, z_reg} << 1); // 50 * Z
                        sys_short_reg <= ({6'd0, z_reg} << 3);                                         //  8 * Z
                    end
                    val_basic_ok    <= cfg_qm_ok && cfg_e_mod_ok && (e_reg != 20'd0) && (z_reg != 9'd0);
                    out_beats_total <= (e_reg + 20'd255) >> DW_LOG2;
                    out_beats_sent  <= 16'd0;
                    state           <= ST_VAL1;
                end

                ST_VAL1: begin
                    ncb_eff        <= ((ncb_in_reg == 15'd0) || (ncb_in_reg > n_full_short)) ? n_full_short : ncb_in_reg;
                    f0_raw_reg     <= ({1'b0, n_filler_reg} >= sys_short_reg) ? 15'd0 : (sys_short_reg - {1'b0, n_filler_reg});
                    in_beats_total <= (n_full_short + 15'd255) >> DW_LOG2;
                    in_beats_rcvd  <= 8'd0;
                    state          <= ST_VAL2;
                end

                ST_VAL2: begin
                    rv_num_prod_reg <= calc_rv_num_prod(bg_reg, rv_reg, ncb_eff);
                    f0_reg          <= val2_f0;
                    f1_reg          <= val2_f1;
                    hi_len_reg      <= ncb_eff - val2_f1;
                    has_lo_reg      <= (val2_f0 != 15'd0);
                    has_hi_reg      <= (ncb_eff > val2_f1);
                    state           <= ST_VAL3;
                end

                ST_VAL3: begin
                    begin
                        logic [14:0] hole_v;
                        logic [14:0] neff_v;
                        hole_v = f1_reg - f0_reg;
                        neff_v = ncb_eff - hole_v;
                        if (!val_basic_ok || (neff_v == 15'd0)) begin
                            error <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            hole_reg  <= hole_v;
                            n_eff_reg <= neff_v;
                            state     <= ST_LOAD;
                        end
                    end
                end

                ST_LOAD: begin
                    if (in_valid && in_ready) begin
                        if ((in_beats_rcvd + 8'd1) == in_beats_total) begin
                            in_beats_rcvd <= in_beats_total;
                            // Kick off 6-cycle restoring division for k0 = floor(num*Ncb / n_full_short) * Z
                            div_rem  <= rv_num_prod_reg;
                            k0_reg   <= 15'd0;
                            div_step <= 5'd5;
                            state    <= ST_PREP_K0;
                        end else begin
                            in_beats_rcvd <= in_beats_rcvd + 8'd1;
                        end
                    end
                end

                ST_PREP_K0: begin
                    // 6 cycles (div_step = 5..0): compute k0_reg = floor(div_rem / n_full_short) * Z
                    begin
                        logic [20:0] sub_k0;
                        sub_k0 = {6'd0, n_full_short} << div_step[2:0];
                        if (div_rem >= sub_k0) begin
                            div_rem <= div_rem - sub_k0;
                            k0_reg  <= k0_reg + ({6'd0, z_reg} << div_step[2:0]);
                        end
                    end
                    if (div_step == 5'd0) begin
                        // Prepare rows_total = E / q_m
                        case (qm_reg)
                            4'd1: begin
                                rows_total <= e_reg;
                                div_rem    <= {1'b0, e_reg};
                                div_step   <= 5'd19;
                                state      <= ST_PREP_M;
                            end
                            4'd2: begin
                                rows_total <= {1'b0, e_reg[19:1]};
                                div_rem    <= {2'd0, e_reg[19:1]};
                                div_step   <= 5'd18;
                                state      <= ST_PREP_M;
                            end
                            4'd4: begin
                                rows_total <= {2'd0, e_reg[19:2]};
                                div_rem    <= {3'd0, e_reg[19:2]};
                                div_step   <= 5'd17;
                                state      <= ST_PREP_M;
                            end
                            4'd8: begin
                                rows_total <= {3'd0, e_reg[19:3]};
                                div_rem    <= {4'd0, e_reg[19:3]};
                                div_step   <= 5'd16;
                                state      <= ST_PREP_M;
                            end
                            default: begin // q_m == 6: divide (E >> 1) by 3 iteratively
                                div_rem  <= {2'd0, e_reg[19:1]};
                                div_quot <= 20'd0;
                                div_step <= 5'd18;
                                state    <= ST_PREP_Q;
                            end
                        endcase
                    end else begin
                        div_step <= div_step - 5'd1;
                    end
                end

                ST_PREP_Q: begin
                    // Restoring division of (E >> 1) by 3 for q_m == 6
                    begin
                        logic [20:0] sub_3;
                        sub_3 = 21'd3 << div_step;
                        if (div_rem >= sub_3) begin
                            div_rem            <= div_rem - sub_3;
                            div_quot[div_step] <= 1'b1;
                        end
                    end
                    if (div_step == 5'd0) begin
                        begin
                            logic [20:0] final_rem;
                            logic [19:0] final_q;
                            final_rem = (div_rem >= 21'd3) ? (div_rem - 21'd3) : div_rem;
                            final_q   = div_quot | ((div_rem >= 21'd3) ? 20'd1 : 20'd0);
                            if (final_rem != 21'd0) begin
                                error <= 1'b1;
                                state <= ST_IDLE;
                            end else begin
                                rows_total <= final_q;
                                div_rem    <= {1'b0, final_q};
                                div_step   <= 5'd17;
                                state      <= ST_PREP_M;
                            end
                        end
                    end else begin
                        div_step <= div_step - 5'd1;
                    end
                end

                ST_PREP_M: begin
                    // Compute rows_mod = rows_total % n_eff_reg AND u0 = rank(k0) % n_eff_reg
                    begin
                        logic [34:0] sub_m;
                        sub_m = {20'd0, n_eff_reg} << div_step;
                        if ((sub_m[34:21] == 14'd0) && (div_rem >= sub_m[20:0])) begin
                            div_rem <= div_rem - sub_m[20:0];
                        end
                    end
                    if (div_step == 5'd0) begin
                        begin
                            logic [20:0] final_mod;
                            logic [14:0] u0_tmp;
                            final_mod = (div_rem >= {6'd0, n_eff_reg}) ? (div_rem - {6'd0, n_eff_reg}) : div_rem;
                            rows_mod  <= final_mod[14:0];

                            if (k0_reg <= f0_reg)      u0_tmp = k0_reg;
                            else if (k0_reg <= f1_reg) u0_tmp = f0_reg;
                            else                       u0_tmp = k0_reg - hole_reg;
                            u0_reg       <= (u0_tmp == n_eff_reg) ? 15'd0 : u0_tmp;
                            init_rank    <= (u0_tmp == n_eff_reg) ? 15'd0 : u0_tmp;
                            ptr_init_idx <= 4'd0;
                            state        <= ST_PREP_P;
                        end
                    end else begin
                        div_step <= div_step - 5'd1;
                    end
                end

                ST_PREP_P: begin
                    // Convert logical ranks u_r = (u0 + r * rows_mod) % n_eff_reg into
                    // per-row physical (ptr_cb[r], ptr_dist[r], ptr_in_lo[r]) for r = 0..q_m-1.
                    if (ptr_init_idx < qm_reg) begin
                        begin
                            logic [15:0] p_sum;
                            if (init_rank < f0_reg) begin
                                ptr_cb[ptr_init_idx[2:0]]    <= init_rank;
                                ptr_dist[ptr_init_idx[2:0]]  <= f0_reg - init_rank;
                                ptr_in_lo[ptr_init_idx[2:0]] <= 1'b1;
                            end else begin
                                ptr_cb[ptr_init_idx[2:0]]    <= init_rank + hole_reg;
                                ptr_dist[ptr_init_idx[2:0]]  <= n_eff_reg - init_rank;
                                ptr_in_lo[ptr_init_idx[2:0]] <= 1'b0;
                            end
                            p_sum     = {1'b0, init_rank} + {1'b0, rows_mod};
                            init_rank <= (p_sum >= {1'b0, n_eff_reg})
                                       ? (p_sum - {1'b0, n_eff_reg})
                                       : p_sum[14:0];
                        end
                        ptr_init_idx <= ptr_init_idx + 4'd1;
                    end else begin
                        begin
                            logic [6:0] init_cols;
                            init_cols       = (rows_total >= 20'd64) ? 7'd64 : rows_total[6:0];
                            rows_rem        <= rows_total;
                            cur_tile_cols_r <= init_cols;
                            cur_rem_row_r   <= init_cols;
                        end
                        cur_row      <= 4'd0;
                        seg_got      <= 7'd0;
                        issue_done   <= 1'b0;
                        r0_valid     <= 1'b0;
                        r1_valid     <= 1'b0;
                        r2_valid     <= 1'b0;
                        r3_valid     <= 1'b0;
                        r4_tile_done <= 1'b0;
                        emit_valid   <= 1'b0;
                        emit_last    <= 1'b0;
                        out_fill     <= 11'd0;
                        all_emitted  <= 1'b0;
                        state        <= ST_RUN;
                    end
                end

                ST_RUN: begin
                    if (pop_beat && out_last) begin
                        out_fill       <= 11'd0;
                        out_beats_sent <= out_beats_sent + 16'd1;
                        emit_valid     <= 1'b0;
                        done           <= 1'b1;
                        state          <= ST_IDLE;
                    end else begin
                        if (pop_beat) begin
                            out_beats_sent <= out_beats_sent + 16'd1;
                        end

                        if (emit_push) begin
                            out_fill <= fill_after_pop + {1'b0, emit_bits};
                            if (emit_last) begin
                                all_emitted <= 1'b1;
                            end
                        end else if (pop_beat) begin
                            out_fill <= fill_after_pop;
                        end

                        // Lockstep-stallable 6-stage pipeline (R0..R5)
                        if (r_pipe_en) begin
                            // Stage R0: issue M20K circular-buffer read
                            if (!issue_done) begin
                                logic       row_done_now;
                                logic       tile_done_now;
                                logic       cb_done_now;
                                logic [6:0] next_tile_cols;

                                row_done_now   = cur_row_finishes;
                                tile_done_now  = row_done_now && ((cur_row + 4'd1) == qm_reg);
                                cb_done_now    = tile_done_now && (rows_rem[19:7] == 13'd0) &&
                                                 (!rows_rem[6] || (rows_rem[5:0] == 6'd0));
                                next_tile_cols = (rows_rem[19:7] != 13'd0) ? 7'd64 :
                                                 (rows_rem[6] ? {1'b0, rows_rem[5:0]} : 7'd0);

                                r0_valid     <= 1'b1;
                                r0_odd       <= cb_word_idx[0];
                                r0_off       <= cur_cb_idx[7:0];
                                r0_len       <= cur_seg_len;
                                r0_row       <= cur_row[2:0];
                                r0_dst_off   <= seg_got[5:0];
                                r0_first     <= (seg_got == 7'd0);
                                r0_tile_last <= tile_done_now;
                                r0_tile_cols <= cur_tile_cols_r;
                                r0_cb_last   <= cb_done_now;

                                // Per-row independent pointer update (0 cross-row paths, <=3 LUT levels)
                                for (int r = 0; r < 8; r++) begin
                                    if (cur_row[2:0] == r[2:0]) begin
                                        ptr_cb[r]    <= row_next_cb[r];
                                        ptr_dist[r]  <= row_next_dist[r];
                                        ptr_in_lo[r] <= row_hit_bnd[r] ? row_next_lo[r] : ptr_in_lo[r];
                                    end
                                end
                                if (row_done_now) begin
                                    seg_got <= 7'd0;
                                    if (tile_done_now) begin
                                        cur_row         <= 4'd0;
                                        rows_rem        <= rows_rem - {13'd0, cur_tile_cols_r};
                                        cur_tile_cols_r <= next_tile_cols;
                                        cur_rem_row_r   <= next_tile_cols;
                                        if (cb_done_now) begin
                                            issue_done <= 1'b1;
                                        end
                                    end else begin
                                        cur_row       <= cur_row + 4'd1;
                                        cur_rem_row_r <= cur_tile_cols_r;
                                    end
                                end else begin
                                    seg_got       <= seg_got + cur_seg_len;
                                    cur_rem_row_r <= cur_rem_row_r - cur_seg_len;
                                end
                            end else begin
                                r0_valid <= 1'b0;
                            end

                            // Stage R1 metadata
                            r1_valid <= r0_valid;
                            if (r0_valid) begin
                                r1_off       <= r0_off[5:0];
                                r1_len       <= r0_len;
                                r1_row       <= r0_row;
                                r1_dst_off   <= r0_dst_off;
                                r1_first     <= r0_first;
                                r1_tile_last <= r0_tile_last;
                                r1_tile_cols <= r0_tile_cols;
                                r1_cb_last   <= r0_cb_last;
                            end

                            // Stage R2 metadata
                            r2_valid <= r1_valid;
                            if (r1_valid) begin
                                r2_off       <= r1_off[2:0];
                                r2_len       <= r1_len;
                                r2_row       <= r1_row;
                                r2_dst_off   <= r1_dst_off;
                                r2_first     <= r1_first;
                                r2_tile_last <= r1_tile_last;
                                r2_tile_cols <= r1_tile_cols;
                                r2_cb_last   <= r1_cb_last;
                            end

                            // Stage R3 metadata
                            r3_valid <= r2_valid;
                            if (r2_valid) begin
                                r3_row       <= r2_row;
                                r3_dst_off   <= r2_dst_off;
                                r3_first     <= r2_first;
                                r3_tile_last <= r2_tile_last;
                                r3_tile_cols <= r2_tile_cols;
                                r3_cb_last   <= r2_cb_last;
                            end

                            // Stage R4 metadata
                            r4_tile_done <= r3_valid && r3_tile_last;
                            if (r3_valid && r3_tile_last) begin
                                r4_tile_cols <= r3_tile_cols;
                                r4_cb_last   <= r3_cb_last;
                            end

                            // Stage R5 emit register handoff
                            if (r4_tile_done) begin
                                emit_valid <= 1'b1;
                                emit_bits  <= r4_tile_bits;
                                emit_last  <= r4_cb_last;
                            end else if (emit_push) begin
                                emit_valid <= 1'b0;
                            end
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
