// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// 3GPP TS 38.212 Section 5.4.2 NR LDPC Rate Dematcher + Bit Deinterleaver +
// HARQ Incremental Redundancy (IR) Soft Combiner (Arria 10 250+ MHz, 0 DSPs)
// ============================================================================
// Timing-Closed Pipeline Architecture (Arria 10 250 MHz / 4.0 ns target):
//   - Zero M20K-to-M20K combinational paths:
//       * in_mem write port driven from pure registered FFs (in_wr_*_r)
//       * in_mem & cb_mem read outputs registered into (* preserve *) fabric
//         FFs (d2_rx_byte, d2_cb_byte, out_s2_cb_data) before arithmetic
//       * 3-deep write-forwarding chain (d3 -> d4 -> d5) + saturating add
//         registers pure FFs (cb_wr_en_r, cb_wr_addr_r, cb_wr_byte_r) driving
//         all 32 gen_cb_bank M20K write ports with 0 LUT levels
//   - Coverage: BG1 & BG2 across ALL 51 lifting sizes Z in {2..384},
//     q_m in {1,2,4,6,8}, RV in {0..3}, exact circular wrap & HARQ combine
//   - Matches software/nr_ldpc_decoder.py (rate_dematch & HarqCombiner) and
//     software/bler_sim.py (rate_dematch_batch) bit-for-bit
// ============================================================================
module nr_rate_dematcher #(
    parameter int DATA_WIDTH = 256,   // 32 signed int8 LLRs/beat (power of 2, >= 8)
    parameter int MAX_E      = 65536, // Max received soft bits E (power of 2)
    parameter int MAX_NCB    = 32768  // Max circular buffer size N_cb (power of 2, >= 25344)
) (
    input  logic                  clk,
    input  logic                  rst,
    // Control & configuration (latched on start && !busy)
    input  logic                  start,
    input  logic                  basegraph,       // 1 = BG1, 0 = BG2
    input  logic [8:0]            z,               // Lifting size Z in {2..384}
    input  logic [1:0]            rv,              // Redundancy version in {0, 1, 2, 3}
    input  logic [3:0]            q_m,             // Modulation order in {1, 2, 4, 6, 8}
    input  logic [16:0]           e_len,           // Received soft-bit length E (>0, E%q_m==0)
    input  logic [14:0]           n_cb,            // Circular buffer length (0 -> full n_short*Z)
    input  logic [13:0]           n_filler,        // Trailing systematic filler count
    input  logic                  harq_combine_in, // 1 = combine with harq_in stream
    input  logic                  harq_combine_out,// 1 = mirror combined output to harq_out
    // Received channel LLR stream (E signed int8 LLRs, byte k at in_data[k*8 +: 8])
    input  logic                  in_valid,
    output logic                  in_ready,
    input  logic [DATA_WIDTH-1:0] in_data,
    // Optional HARQ combine-in LLR stream (N_cb signed int8 LLRs when harq_combine_in=1)
    input  logic                  harq_in_valid,
    output logic                  harq_in_ready,
    input  logic [DATA_WIDTH-1:0] harq_in_data,
    // Circular-buffer LLR output stream (N_cb signed int8 LLRs -> decoder)
    output logic                  out_valid,
    input  logic                  out_ready,
    output logic [DATA_WIDTH-1:0] out_data,
    output logic                  out_last,
    // Optional HARQ combine-out LLR stream (active when harq_combine_out=1)
    output logic                  harq_out_valid,
    input  logic                  harq_out_ready,
    output logic [DATA_WIDTH-1:0] harq_out_data,
    output logic                  harq_out_last,
    // Status
    output logic                  busy,
    output logic                  done,
    output logic                  error
);
    localparam int BYTES_PER_BEAT = DATA_WIDTH / 8;                  // 32 for DW=256
    localparam int BPB_LOG2       = $clog2(BYTES_PER_BEAT);          // 5
    localparam int IN_DEPTH       = MAX_E / BYTES_PER_BEAT;          // 2048
    localparam int IN_AW          = $clog2(IN_DEPTH);                // 11
    localparam int CB_DEPTH       = MAX_NCB / BYTES_PER_BEAT;        // 1024
    localparam int CB_AW          = $clog2(CB_DEPTH);                // 10

    // ------------------------------------------------------------------------
    // Pure helper functions (0 DSPs, synthesizable)
    // ------------------------------------------------------------------------
    function automatic logic decode_z_ok(input logic [8:0] z_val);
        case (z_val)
            9'd2,  9'd4,  9'd8,  9'd16, 9'd32, 9'd64, 9'd128, 9'd256,
            9'd3,  9'd6,  9'd12, 9'd24, 9'd48, 9'd96, 9'd192, 9'd384,
            9'd5,  9'd10, 9'd20, 9'd40, 9'd80, 9'd160, 9'd320,
            9'd7,  9'd14, 9'd28, 9'd56, 9'd112, 9'd224,
            9'd9,  9'd18, 9'd36, 9'd72, 9'd144, 9'd288,
            9'd11, 9'd22, 9'd44, 9'd88, 9'd176, 9'd352,
            9'd13, 9'd26, 9'd52, 9'd104, 9'd208,
            9'd15, 9'd30, 9'd60, 9'd120, 9'd240: decode_z_ok = 1'b1;
            default:                             decode_z_ok = 1'b0;
        endcase
    endfunction

    function automatic logic [5:0] rv_numerator(input logic bg, input logic [1:0] rv_v);
        if (bg) begin
            case (rv_v)
                2'd0: rv_numerator = 6'd0;
                2'd1: rv_numerator = 6'd17;
                2'd2: rv_numerator = 6'd33;
                2'd3: rv_numerator = 6'd56;
            endcase
        end else begin
            case (rv_v)
                2'd0: rv_numerator = 6'd0;
                2'd1: rv_numerator = 6'd13;
                2'd2: rv_numerator = 6'd25;
                2'd3: rv_numerator = 6'd43;
            endcase
        end
    endfunction

    function automatic logic signed [7:0] clamp_s8(input logic signed [7:0] x);
        if (x == -8'sd128) begin
            return -8'sd127;
        end else begin
            return x;
        end
    endfunction

    function automatic logic signed [7:0] sat_add_s8(
        input logic signed [7:0] a,
        input logic signed [7:0] b
    );
        logic signed [8:0] s;
        s = {a[7], a} + {b[7], b};
        if (s > 9'sd127) begin
            return 8'sd127;
        end else if (s < -9'sd127) begin
            return -8'sd127;
        end else begin
            return s[7:0];
        end
    endfunction

    // ------------------------------------------------------------------------
    // FSM & Configuration Registers
    // ------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE        = 4'd0,
        ST_PREP_MUL    = 4'd1,
        ST_PREP_DIV    = 4'd2,
        ST_PREP_K0     = 4'd3,
        ST_PREP_DIV3   = 4'd4,
        ST_CLEAR_CB    = 4'd5,
        ST_CLEAR_DRAIN = 4'd6,
        ST_RECV        = 4'd7,
        ST_RECV_DRAIN  = 4'd8,
        ST_DEMATCH     = 4'd9,
        ST_DEMATCH_END = 4'd10,
        ST_FILLER      = 4'd11,
        ST_FILLER_END  = 4'd12,
        ST_OUT         = 4'd13
    } state_t;

    state_t state;

    logic        bg_reg;
    logic [8:0]  z_reg;
    logic [1:0]  rv_reg;
    logic [3:0]  qm_reg;
    logic [16:0] e_len_reg;
    logic [16:0] e_len_m1_reg;
    logic [14:0] n_cb_reg;
    logic [14:0] n_short_z_reg;
    logic [13:0] n_filler_reg;
    logic [14:0] filler_start_reg;
    logic [14:0] filler_end_reg;
    logic        harq_in_en_reg;
    logic        harq_out_en_reg;
    logic [16:0] rows_reg;
    logic [16:0] rows_m1_reg;
    logic [14:0] k0_reg;
    logic [12:0] in_beats_total;
    logic [10:0] cb_beats_total;
    logic [10:0] cb_beats_m1_reg;

    // Iterative multiplier / divider state (0 DSPs)
    logic [2:0]  prep_cnt;
    logic [5:0]  rv_num_reg;
    logic [20:0] k0_num_acc;
    logic [20:0] k0_div_rem;
    logic [5:0]  k0_quot;
    logic [14:0] k0_acc;
    logic [4:0]  div3_cnt;
    logic [15:0] div3_rem_num;
    logic [15:0] div3_quot;
    logic [1:0]  div3_rem;

    // Clear / Recv / Filler counters
    logic [CB_AW:0] clr_word;
    logic [12:0]    recv_beat;
    logic [12:0]    recv_rem_m1;
    logic           recv_last_r;
    logic [CB_AW:0] fill_word;

    // Dematch pipeline registers (D0 -> D1 M20K out -> D2 fabric FF -> D3 pure FF into M20K write)
    logic [3:0]          dm_row;
    logic [16:0]         dm_col;
    logic [16:0]         dm_in_idx;
    logic [14:0]         dm_cb_pos;
    logic [16:0]         dm_used;

    logic                d1_valid;
    logic [BPB_LOG2-1:0] d1_in_bsel;
    logic [14:0]         d1_cb_pos;

    // Stage D1B: (* preserve *) fabric FF capturing raw M20K outputs (0 LUTs after M20K!)
    logic                                  d1b_valid;
    logic [BPB_LOG2-1:0]                   d1b_in_bsel;
    logic [14:0]                           d1b_cb_pos;
    (* preserve *) logic [DATA_WIDTH-1:0]  d1b_in_word; // No sync reset
    (* preserve *) logic [7:0]             d1b_cb_bank [0:BYTES_PER_BEAT-1]; // No sync reset

    // (* preserve *) fabric registers breaking M20K-to-M20K path
    logic                              d2_valid;
    logic [14:0]                       d2_cb_pos;
    logic                              d2_hit_d3;
    logic                              d2_hit_d4;
    logic                              d2_hit_d5;
    logic                              d2_hit_d6;
    (* preserve *) logic signed [7:0]  d2_rx_byte;
    (* preserve *) logic signed [7:0]  d2_cb_byte;

    // 4-deep write forwarding history (d3 = being written to M20K now, d4..d6 = 1..3 cyc ago)
    logic              d3_valid;
    logic [14:0]       d3_pos;
    logic signed [7:0] d3_val;

    logic              d4_valid;
    logic [14:0]       d4_pos;
    logic signed [7:0] d4_val;

    logic              d5_valid;
    logic [14:0]       d5_pos;
    logic signed [7:0] d5_val;

    logic              d6_valid;
    logic [14:0]       d6_pos;
    logic signed [7:0] d6_val;

    // Output pipeline registers:
    //   out_issue_rd -> M20K read (out_s1) -> (* preserve *) fabric FF (out_s2) -> sat_add8 -> 4-entry out_q
    //   (4-entry out_q decouples harq_out_en_reg/out_ready/harq_out_ready from 32-bank cb_rd_en!)
    logic [CB_AW:0]        out_rd_word;
    logic                  out_s1_valid;
    logic [CB_AW-1:0]      out_s1_word;
    logic                  out_s1_last;
    logic                  out_s2_valid;
    logic [CB_AW-1:0]      out_s2_word;
    logic                  out_s2_last;
    (* preserve *) logic [DATA_WIDTH-1:0] out_s2_cb_data; // No sync reset
    logic [DATA_WIDTH-1:0] out_q_data [0:3];              // No sync reset
    logic [3:0]            out_q_last;
    logic [2:0]            out_q_wptr;
    logic [2:0]            out_q_rptr;
    logic [2:0]            out_q_cnt;
    logic                  out_q_empty;
    logic                  out_q_not_full;

    // ------------------------------------------------------------------------
    // Simple Dual-Port (1R/1W) Synchronous Memories (M20K-friendly, 0 LUT inputs)
    // ------------------------------------------------------------------------
    // Input LLR buffer: IN_DEPTH x DATA_WIDTH (2048 x 256 = 64 KiB)
    logic                  in_wr_en_r;
    logic [IN_AW-1:0]      in_wr_addr_r;
    logic [DATA_WIDTH-1:0] in_wr_data_r; // No sync reset
    logic [IN_AW-1:0]      in_mem_rd_addr;
    logic [DATA_WIDTH-1:0] in_mem_rd_data;

    (* ramstyle = "M20K, no_rw_check" *) logic [DATA_WIDTH-1:0] in_mem [0:IN_DEPTH-1];
    always_ff @(posedge clk) begin
        if (in_wr_en_r) begin
            in_mem[in_wr_addr_r] <= in_wr_data_r;
        end
        in_mem_rd_data <= in_mem[in_mem_rd_addr];
    end

    // Circular buffer: 32 independent byte banks of CB_DEPTH x 8 (1024 x 8 = 32 KiB total)
    // Driven EXCLUSIVELY by pure registered FFs cb_wr_*_r -> 0 LUT levels into M20K write ports!
    logic [BYTES_PER_BEAT-1:0]       cb_wr_en_r;
    (* maxfan = 16 *) logic [CB_AW-1:0] cb_wr_addr_r;
    logic [7:0]                      cb_wr_byte_r [0:BYTES_PER_BEAT-1]; // No sync reset
    logic                            cb_rd_en;
    logic [CB_AW-1:0]                cb_rd_addr;
    logic [7:0]                      cb_rd_byte [0:BYTES_PER_BEAT-1];

    generate
        for (genvar gb = 0; gb < BYTES_PER_BEAT; gb++) begin : gen_cb_bank
            (* ramstyle = "M20K, no_rw_check" *) logic [7:0] mem [0:CB_DEPTH-1];
            always_ff @(posedge clk) begin
                if (cb_wr_en_r[gb]) begin
                    mem[cb_wr_addr_r] <= cb_wr_byte_r[gb];
                end
                if (cb_rd_en) begin
                    cb_rd_byte[gb] <= mem[cb_rd_addr];
                end
            end
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Combinational Datapath & Control Logic
    // ------------------------------------------------------------------------
    logic                  z_ok_start;
    logic                  qm_ok_start;
    logic [14:0]           n_short_z_start;
    logic [14:0]           kb_m2_z_start;
    logic [14:0]           n_cb_eff_start;
    logic [14:0]           fstart_start;
    logic                  start_params_ok;

    logic [DATA_WIDTH-1:0] in_data_clamped;
    logic signed [7:0]     d1_rx_byte_mux;
    logic signed [7:0]     d1_cb_byte_mux;
    logic signed [7:0]     d2_cb_old;
    logic signed [7:0]     d2_cb_new;

    logic [14:0]           next_cb_pos_raw;
    logic [14:0]           next_cb_pos_skip;
    logic [14:0]           init_cb_pos_skip;

    logic                  out_fire;
    logic                  out_can_accept;
    logic                  out_s2_can_advance;
    logic                  out_s1_can_advance;
    logic                  out_issue_rd;
    logic [DATA_WIDTH-1:0] out_comb_word;

    always_comb begin
        // Start-time parameter validation (0 DSPs)
        z_ok_start  = decode_z_ok(z);
        qm_ok_start = (q_m == 4'd1) || (q_m == 4'd2) || (q_m == 4'd4) ||
                      (q_m == 4'd6) || (q_m == 4'd8);
        if (basegraph) begin
            n_short_z_start = ({6'd0, z} << 6) + ({6'd0, z} << 1); // 66 * z
            kb_m2_z_start   = ({6'd0, z} << 4) + ({6'd0, z} << 2); // 20 * z
        end else begin
            n_short_z_start = ({6'd0, z} << 5) + ({6'd0, z} << 4) + ({6'd0, z} << 1); // 50 * z
            kb_m2_z_start   = ({6'd0, z} << 3); // 8 * z
        end
        n_cb_eff_start = (n_cb == 15'd0) ? n_short_z_start : n_cb;
        fstart_start   = kb_m2_z_start - {1'b0, n_filler};

        start_params_ok = z_ok_start && qm_ok_start &&
                          (e_len != 17'd0) && (e_len <= MAX_E[16:0]) &&
                          (n_cb_eff_start != 15'd0) && (n_cb_eff_start <= n_short_z_start) &&
                          ({1'b0, n_filler} <= kb_m2_z_start) &&
                          !((n_filler != 14'd0) && (fstart_start == 15'd0) && ({1'b0, n_filler} >= n_cb_eff_start));

        if ((q_m == 4'd2 || q_m == 4'd6) && e_len[0]) begin
            start_params_ok = 1'b0;
        end
        if ((q_m == 4'd4) && (e_len[1:0] != 2'd0)) begin
            start_params_ok = 1'b0;
        end
        if ((q_m == 4'd8) && (e_len[2:0] != 3'd0)) begin
            start_params_ok = 1'b0;
        end

        // Ingress clamp -128 -> -127 on all 32 bytes (registered into in_wr_data_r)
        for (int b = 0; b < BYTES_PER_BEAT; b++) begin
            in_data_clamped[b*8 +: 8] = clamp_s8(in_data[b*8 +: 8]);
        end

        // Status & stream handshakes (in_ready is pure 1-LUT decode of ST_RECV!)
        busy           = (state != ST_IDLE);
        in_ready       = (state == ST_RECV);
        in_mem_rd_addr = dm_in_idx[BPB_LOG2 +: IN_AW];

        // Dematch next circular buffer position with instant filler skip
        next_cb_pos_raw = ((dm_cb_pos + 15'd1) == n_cb_reg) ? 15'd0 : (dm_cb_pos + 15'd1);
        if ((n_filler_reg != 14'd0) &&
            (next_cb_pos_raw >= filler_start_reg) && (next_cb_pos_raw < filler_end_reg)) begin
            next_cb_pos_skip = (filler_end_reg >= n_cb_reg) ? 15'd0 : filler_end_reg;
        end else begin
            next_cb_pos_skip = next_cb_pos_raw;
        end

        if ((n_filler_reg != 14'd0) &&
            (k0_reg >= filler_start_reg) && (k0_reg < filler_end_reg)) begin
            init_cb_pos_skip = (filler_end_reg >= n_cb_reg) ? 15'd0 : filler_end_reg;
        end else begin
            init_cb_pos_skip = k0_reg;
        end

        // Stage D1B: Pure fabric 32:1 byte extraction from (* preserve *) d1b_* -> registered into d2_*
        d1_rx_byte_mux = d1b_in_word[d1b_in_bsel * 8 +: 8];
        d1_cb_byte_mux = d1b_cb_bank[d1b_cb_pos[BPB_LOG2-1:0]];

        // Stage D2: 4-deep hazard forwarding (pre-compared 1-bit flags!) + 8-bit sat_add -> cb_wr_*_r
        if (d2_hit_d3) begin
            d2_cb_old = d3_val;
        end else if (d2_hit_d4) begin
            d2_cb_old = d4_val;
        end else if (d2_hit_d5) begin
            d2_cb_old = d5_val;
        end else if (d2_hit_d6) begin
            d2_cb_old = d6_val;
        end else begin
            d2_cb_old = d2_cb_byte;
        end
        d2_cb_new = sat_add_s8(d2_cb_old, d2_rx_byte);

        // Output stage handshaking & HARQ combining (4-entry out_q breaks harq_out -> cb_rd_en path!)
        out_q_cnt      = out_q_wptr - out_q_rptr;
        out_q_empty    = (out_q_cnt == 3'd0);
        out_q_not_full = (out_q_cnt < 3'd4);

        out_valid      = !out_q_empty;
        out_data       = out_q_data[out_q_rptr[1:0]];
        out_last       = out_q_last[out_q_rptr[1:0]];
        harq_out_valid = (!out_q_empty) && harq_out_en_reg;
        harq_out_data  = out_q_data[out_q_rptr[1:0]];
        harq_out_last  = out_q_last[out_q_rptr[1:0]];

        out_fire           = (!out_q_empty) && out_ready && (!harq_out_en_reg || harq_out_ready);
        out_can_accept     = out_q_not_full;
        harq_in_ready      = (state == ST_OUT) && harq_in_en_reg && out_s2_valid && out_can_accept;
        out_s2_can_advance = out_s2_valid && out_can_accept && (!harq_in_en_reg || harq_in_valid);
        out_s1_can_advance = out_s1_valid && (!out_s2_valid || out_s2_can_advance);
        out_issue_rd       = (state == ST_OUT) && (out_rd_word < cb_beats_total) &&
                             (!out_s1_valid || out_s1_can_advance);

        // Combine 32 bytes from (* preserve *) fabric FF out_s2_cb_data (0 M20K Tco on path!)
        out_comb_word = '0;
        for (int b = 0; b < BYTES_PER_BEAT; b++) begin
            logic [14:0]       byte_idx;
            logic signed [7:0] cb_v;
            logic signed [7:0] h_v;
            logic signed [7:0] res_v;
            byte_idx = {out_s2_word, b[BPB_LOG2-1:0]};
            cb_v     = out_s2_cb_data[b*8 +: 8];
            h_v      = clamp_s8(harq_in_data[b*8 +: 8]);
            if (byte_idx >= n_cb_reg) begin
                res_v = 8'sd0;
            end else if ((n_filler_reg != 14'd0) &&
                         (byte_idx >= filler_start_reg) && (byte_idx < filler_end_reg)) begin
                res_v = 8'sd127;
            end else if (harq_in_en_reg) begin
                res_v = sat_add_s8(cb_v, h_v);
            end else begin
                res_v = cb_v;
            end
            out_comb_word[b*8 +: 8] = res_v;
        end

        // CB RAM read port control
        cb_rd_en   = 1'b0;
        cb_rd_addr = '0;
        if (state == ST_DEMATCH) begin
            cb_rd_en   = 1'b1;
            cb_rd_addr = dm_cb_pos[BPB_LOG2 +: CB_AW];
        end else if (out_issue_rd) begin
            cb_rd_en   = 1'b1;
            cb_rd_addr = out_rd_word[CB_AW-1:0];
        end
    end

    // ------------------------------------------------------------------------
    // Wide Datapath & (* preserve *) M20K-Boundary Registers (no sync reset)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (in_valid && in_ready) begin
            in_wr_data_r <= in_data_clamped;
        end
        if (d1_valid) begin
            d1b_in_word <= in_mem_rd_data;
            for (int b = 0; b < BYTES_PER_BEAT; b++) begin
                d1b_cb_bank[b] <= cb_rd_byte[b];
            end
        end
        if (d1b_valid) begin
            d2_rx_byte <= d1_rx_byte_mux;
            d2_cb_byte <= d1_cb_byte_mux;
        end
        if (state == ST_CLEAR_CB) begin
            for (int b = 0; b < BYTES_PER_BEAT; b++) begin
                cb_wr_byte_r[b] <= 8'd0;
            end
        end else if (d2_valid) begin
            // Broadcast to all 32 banks; cb_wr_en_r[d2_cb_pos[4:0]] gates the active bank!
            for (int b = 0; b < BYTES_PER_BEAT; b++) begin
                cb_wr_byte_r[b] <= d2_cb_new;
            end
        end else if (state == ST_FILLER) begin
            for (int b = 0; b < BYTES_PER_BEAT; b++) begin
                cb_wr_byte_r[b] <= 8'sd127;
            end
        end
        if (out_s1_can_advance) begin
            for (int b = 0; b < BYTES_PER_BEAT; b++) begin
                out_s2_cb_data[b*8 +: 8] <= cb_rd_byte[b];
            end
        end
        if (out_s2_can_advance) begin
            out_q_data[out_q_wptr[1:0]] <= out_comb_word;
        end
    end

    // ------------------------------------------------------------------------
    // Control FSM & Compact Pipeline Registers
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state            <= ST_IDLE;
            done             <= 1'b0;
            error            <= 1'b0;
            bg_reg           <= 1'b1;
            z_reg            <= 9'd2;
            rv_reg           <= 2'd0;
            qm_reg           <= 4'd1;
            e_len_reg        <= 17'd0;
            e_len_m1_reg     <= 17'd0;
            n_cb_reg         <= 15'd0;
            n_short_z_reg    <= 15'd0;
            n_filler_reg     <= 14'd0;
            filler_start_reg <= 15'd0;
            filler_end_reg   <= 15'd0;
            harq_in_en_reg   <= 1'b0;
            harq_out_en_reg  <= 1'b0;
            rows_reg         <= 17'd0;
            rows_m1_reg      <= 17'd0;
            k0_reg           <= 15'd0;
            in_beats_total   <= 13'd0;
            cb_beats_total   <= 11'd0;
            cb_beats_m1_reg  <= 11'd0;
            prep_cnt         <= 3'd0;
            rv_num_reg       <= 6'd0;
            k0_num_acc       <= 21'd0;
            k0_div_rem       <= 21'd0;
            k0_quot          <= 6'd0;
            k0_acc           <= 15'd0;
            div3_cnt         <= 5'd0;
            div3_rem_num     <= 16'd0;
            div3_quot        <= 16'd0;
            div3_rem         <= 2'd0;
            clr_word         <= '0;
            recv_beat        <= 13'd0;
            recv_rem_m1      <= 13'd0;
            recv_last_r      <= 1'b0;
            fill_word        <= '0;
            in_wr_en_r       <= 1'b0;
            in_wr_addr_r     <= '0;
            cb_wr_en_r       <= '0;
            cb_wr_addr_r     <= '0;
            dm_row           <= 4'd0;
            dm_col           <= 17'd0;
            dm_in_idx        <= 17'd0;
            dm_cb_pos        <= 15'd0;
            dm_used          <= 17'd0;
            d1_valid         <= 1'b0;
            d1_in_bsel       <= '0;
            d1_cb_pos        <= 15'd0;
            d1b_valid        <= 1'b0;
            d1b_in_bsel      <= '0;
            d1b_cb_pos       <= 15'd0;
            d2_valid         <= 1'b0;
            d2_cb_pos        <= 15'd0;
            d2_hit_d3        <= 1'b0;
            d2_hit_d4        <= 1'b0;
            d2_hit_d5        <= 1'b0;
            d2_hit_d6        <= 1'b0;
            d3_valid         <= 1'b0;
            d3_pos           <= 15'd0;
            d3_val           <= 8'sd0;
            d4_valid         <= 1'b0;
            d4_pos           <= 15'd0;
            d4_val           <= 8'sd0;
            d5_valid         <= 1'b0;
            d5_pos           <= 15'd0;
            d5_val           <= 8'sd0;
            d6_valid         <= 1'b0;
            d6_pos           <= 15'd0;
            d6_val           <= 8'sd0;
            out_rd_word      <= '0;
            out_s1_valid     <= 1'b0;
            out_s1_word      <= '0;
            out_s1_last      <= 1'b0;
            out_s2_valid     <= 1'b0;
            out_s2_word      <= '0;
            out_s2_last      <= 1'b0;
            out_q_last       <= 4'd0;
            out_q_wptr       <= 3'd0;
            out_q_rptr       <= 3'd0;
        end else begin
            done       <= 1'b0;
            in_wr_en_r <= 1'b0;
            cb_wr_en_r <= '0;
            d1_valid   <= 1'b0;

            // Registered in_mem write control (0 LUTs into M20K)
            if (in_valid && in_ready) begin
                in_wr_en_r   <= 1'b1;
                in_wr_addr_r <= recv_beat[IN_AW-1:0];
            end

            // Dematch pipeline metadata (D1 -> D1B -> D2 -> D3 -> D4 -> D5 -> D6)
            d1b_valid <= d1_valid;
            if (d1_valid) begin
                d1b_in_bsel <= d1_in_bsel;
                d1b_cb_pos  <= d1_cb_pos;
            end

            // Pre-compute 15-bit forwarding hit flags at D1B->D2 boundary (0 comparators in D2!)
            d2_valid  <= d1b_valid;
            d2_hit_d3 <= d1b_valid && d2_valid && (d1b_cb_pos == d2_cb_pos);
            d2_hit_d4 <= d1b_valid && d3_valid && (d1b_cb_pos == d3_pos);
            d2_hit_d5 <= d1b_valid && d4_valid && (d1b_cb_pos == d4_pos);
            d2_hit_d6 <= d1b_valid && d5_valid && (d1b_cb_pos == d5_pos);
            if (d1b_valid) begin
                d2_cb_pos <= d1b_cb_pos;
            end

            d3_valid <= d2_valid;
            if (d2_valid) begin
                d3_pos                                <= d2_cb_pos;
                d3_val                                <= d2_cb_new;
                cb_wr_en_r[d2_cb_pos[BPB_LOG2-1:0]]   <= 1'b1;
                cb_wr_addr_r                          <= d2_cb_pos[BPB_LOG2 +: CB_AW];
            end

            d4_valid <= d3_valid;
            if (d3_valid) begin
                d4_pos <= d3_pos;
                d4_val <= d3_val;
            end

            d5_valid <= d4_valid;
            if (d4_valid) begin
                d5_pos <= d4_pos;
                d5_val <= d4_val;
            end

            d6_valid <= d5_valid;
            if (d5_valid) begin
                d6_pos <= d5_pos;
                d6_val <= d5_val;
            end

            case (state)
                ST_IDLE: begin
                    out_q_wptr   <= 3'd0;
                    out_q_rptr   <= 3'd0;
                    out_s1_valid <= 1'b0;
                    out_s2_valid <= 1'b0;
                    d3_valid      <= 1'b0;
                    d4_valid      <= 1'b0;
                    d5_valid      <= 1'b0;
                    d6_valid      <= 1'b0;
                    if (start) begin
                        if (!start_params_ok) begin
                            error <= 1'b1;
                        end else begin
                            error            <= 1'b0;
                            bg_reg           <= basegraph;
                            z_reg            <= z;
                            rv_reg           <= rv;
                            qm_reg           <= q_m;
                            e_len_reg        <= e_len;
                            e_len_m1_reg     <= e_len - 17'd1;
                            n_cb_reg         <= n_cb_eff_start;
                            n_short_z_reg    <= n_short_z_start;
                            n_filler_reg     <= n_filler;
                            filler_start_reg <= fstart_start;
                            filler_end_reg   <= fstart_start + {1'b0, n_filler};
                            harq_in_en_reg   <= harq_combine_in;
                            harq_out_en_reg  <= harq_combine_out;
                            in_beats_total   <= (e_len + BYTES_PER_BEAT[16:0] - 17'd1) >> BPB_LOG2;
                            cb_beats_total   <= (n_cb_eff_start + BYTES_PER_BEAT[14:0] - 15'd1) >> BPB_LOG2;
                            cb_beats_m1_reg  <= ((n_cb_eff_start + BYTES_PER_BEAT[14:0] - 15'd1) >> BPB_LOG2) - 11'd1;
                            rv_num_reg       <= rv_numerator(basegraph, rv);
                            k0_num_acc       <= 21'd0;
                            prep_cnt         <= 3'd0;
                            state            <= ST_PREP_MUL;
                        end
                    end
                end

                ST_PREP_MUL: begin
                    if (rv_num_reg[prep_cnt]) begin
                        k0_num_acc <= k0_num_acc + ({6'd0, n_cb_reg} << prep_cnt);
                    end
                    if (prep_cnt == 3'd5) begin
                        k0_div_rem <= k0_num_acc + (rv_num_reg[5] ? ({6'd0, n_cb_reg} << 5) : 21'd0);
                        k0_quot    <= 6'd0;
                        prep_cnt   <= 3'd5;
                        state      <= ST_PREP_DIV;
                    end else begin
                        prep_cnt <= prep_cnt + 3'd1;
                    end
                end

                ST_PREP_DIV: begin
                    logic [20:0] shifted_den;
                    shifted_den = {6'd0, n_short_z_reg} << prep_cnt;
                    if (k0_div_rem >= shifted_den) begin
                        k0_div_rem        <= k0_div_rem - shifted_den;
                        k0_quot[prep_cnt] <= 1'b1;
                    end
                    if (prep_cnt == 3'd0) begin
                        k0_acc   <= 15'd0;
                        prep_cnt <= 3'd0;
                        state    <= ST_PREP_K0;
                    end else begin
                        prep_cnt <= prep_cnt - 3'd1;
                    end
                end

                ST_PREP_K0: begin
                    logic [14:0] next_k0;
                    next_k0 = k0_acc + (k0_quot[prep_cnt] ? ({6'd0, z_reg} << prep_cnt) : 15'd0);
                    k0_acc  <= next_k0;
                    if (prep_cnt == 3'd5) begin
                        k0_reg <= (next_k0 >= n_cb_reg) ? (next_k0 - n_cb_reg) : next_k0;
                        if (qm_reg == 4'd6) begin
                            div3_rem_num <= e_len_reg[16:1];
                            div3_quot    <= 16'd0;
                            div3_rem     <= 2'd0;
                            div3_cnt     <= 5'd15;
                            state        <= ST_PREP_DIV3;
                        end else begin
                            case (qm_reg)
                                4'd1:    rows_reg <= e_len_reg;
                                4'd2:    rows_reg <= {1'b0, e_len_reg[16:1]};
                                4'd4:    rows_reg <= {2'd0, e_len_reg[16:2]};
                                default: rows_reg <= {3'd0, e_len_reg[16:3]};
                            endcase
                            clr_word <= '0;
                            state    <= ST_CLEAR_CB;
                        end
                    end else begin
                        prep_cnt <= prep_cnt + 3'd1;
                    end
                end

                ST_PREP_DIV3: begin
                    logic [2:0] trial;
                    trial = {div3_rem, div3_rem_num[div3_cnt]};
                    if (trial >= 3'd3) begin
                        div3_rem            <= trial - 3'd3;
                        div3_quot[div3_cnt] <= 1'b1;
                    end else begin
                        div3_rem            <= trial[1:0];
                        div3_quot[div3_cnt] <= 1'b0;
                    end
                    if (div3_cnt == 5'd0) begin
                        if ((trial >= 3'd3 ? (trial - 3'd3) : trial[1:0]) != 2'd0) begin
                            error <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            rows_reg <= {1'b0, div3_quot[15:1], (trial >= 3'd3 ? 1'b1 : 1'b0)};
                            clr_word <= '0;
                            state    <= ST_CLEAR_CB;
                        end
                    end else begin
                        div3_cnt <= div3_cnt - 5'd1;
                    end
                end

                ST_CLEAR_CB: begin
                    cb_wr_en_r   <= {BYTES_PER_BEAT{1'b1}};
                    cb_wr_addr_r <= clr_word[CB_AW-1:0];
                    if (clr_word == cb_beats_m1_reg) begin
                        state <= ST_CLEAR_DRAIN;
                    end else begin
                        clr_word <= clr_word + 1'b1;
                    end
                end

                ST_CLEAR_DRAIN: begin
                    recv_beat   <= 13'd0;
                    recv_rem_m1 <= in_beats_total - 13'd1;
                    recv_last_r <= (in_beats_total == 13'd1);
                    rows_m1_reg <= rows_reg - 17'd1;
                    state       <= ST_RECV;
                end

                ST_RECV: begin
                    if (in_valid) begin
                        if (recv_last_r) begin
                            state <= ST_RECV_DRAIN;
                        end else begin
                            recv_beat   <= recv_beat + 13'd1;
                            recv_rem_m1 <= recv_rem_m1 - 13'd1;
                            recv_last_r <= (recv_rem_m1 == 13'd1);
                        end
                    end
                end

                // 1 cycle for registered in_wr_en_r to commit final beat into in_mem
                ST_RECV_DRAIN: begin
                    dm_row    <= 4'd0;
                    dm_col    <= 17'd0;
                    dm_in_idx <= 17'd0;
                    dm_cb_pos <= init_cb_pos_skip;
                    dm_used   <= 17'd0;
                    d3_valid  <= 1'b0;
                    d4_valid  <= 1'b0;
                    d5_valid  <= 1'b0;
                    d6_valid  <= 1'b0;
                    state     <= ST_DEMATCH;
                end

                ST_DEMATCH: begin
                    d1_valid   <= 1'b1;
                    d1_in_bsel <= dm_in_idx[BPB_LOG2-1:0];
                    d1_cb_pos  <= dm_cb_pos;

                    if (dm_used == e_len_m1_reg) begin
                        state <= ST_DEMATCH_END;
                    end else begin
                        dm_used   <= dm_used + 17'd1;
                        dm_cb_pos <= next_cb_pos_skip;
                        if (dm_col == rows_m1_reg) begin
                            dm_col    <= 17'd0;
                            dm_row    <= dm_row + 4'd1;
                            dm_in_idx <= {13'd0, dm_row + 4'd1};
                        end else begin
                            dm_col    <= dm_col + 17'd1;
                            dm_in_idx <= dm_in_idx + {13'd0, qm_reg};
                        end
                    end
                end

                // Drain D1 -> D1B -> D2 -> D3 (wait for final cb_wr_en_r to commit into cb_mem)
                ST_DEMATCH_END: begin
                    if (!d1_valid && !d1b_valid && !d2_valid && !d3_valid) begin
                        if (n_filler_reg != 14'd0) begin
                            fill_word <= {1'b0, filler_start_reg[BPB_LOG2 +: CB_AW]};
                            state     <= ST_FILLER;
                        end else begin
                            out_rd_word   <= '0;
                            out_s1_valid  <= 1'b0;
                            out_s2_valid  <= 1'b0;
                            out_q_wptr    <= 3'd0;
                            out_q_rptr    <= 3'd0;
                            state         <= ST_OUT;
                        end
                    end
                end

                ST_FILLER: begin
                    logic [14:0] next_word_start;
                    cb_wr_addr_r <= fill_word[CB_AW-1:0];
                    for (int b = 0; b < BYTES_PER_BEAT; b++) begin
                        logic [14:0] bidx;
                        bidx = {fill_word[CB_AW-1:0], b[BPB_LOG2-1:0]};
                        if ((bidx >= filler_start_reg) && (bidx < filler_end_reg) && (bidx < n_cb_reg)) begin
                            cb_wr_en_r[b] <= 1'b1;
                        end
                    end
                    next_word_start = {fill_word[CB_AW-1:0] + 1'b1, {BPB_LOG2{1'b0}}};
                    if ((next_word_start >= filler_end_reg) || (fill_word + 1 == cb_beats_total)) begin
                        state <= ST_FILLER_END;
                    end else begin
                        fill_word <= fill_word + 1'b1;
                    end
                end

                ST_FILLER_END: begin
                    out_rd_word   <= '0;
                    out_s1_valid  <= 1'b0;
                    out_s2_valid  <= 1'b0;
                    out_q_wptr    <= 3'd0;
                    out_q_rptr    <= 3'd0;
                    state         <= ST_OUT;
                end

                ST_OUT: begin
                    // Stage 0 -> Stage 1 (CB M20K read)
                    if (out_issue_rd) begin
                        out_s1_valid <= 1'b1;
                        out_s1_word  <= out_rd_word[CB_AW-1:0];
                        out_s1_last  <= (out_rd_word == cb_beats_m1_reg);
                        out_rd_word  <= out_rd_word + 1'b1;
                    end else if (out_s1_can_advance) begin
                        out_s1_valid <= 1'b0;
                    end

                    // Stage 1 -> Stage 2 ((* preserve *) fabric FF register)
                    if (out_s1_can_advance) begin
                        out_s2_valid <= 1'b1;
                        out_s2_word  <= out_s1_word;
                        out_s2_last  <= out_s1_last;
                    end else if (out_s2_can_advance) begin
                        out_s2_valid <= 1'b0;
                    end

                    // Stage 2 -> 4-entry output FIFO (sat_add8 HARQ combine)
                    if (out_s2_can_advance) begin
                        out_q_last[out_q_wptr[1:0]] <= out_s2_last;
                        out_q_wptr                  <= out_q_wptr + 3'd1;
                    end
                    if (out_fire) begin
                        out_q_rptr <= out_q_rptr + 3'd1;
                    end

                    if (out_fire && out_last) begin
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
