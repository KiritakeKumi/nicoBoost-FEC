// SPDX-License-Identifier: GPL-3.0-only
// nicoBoost-FEC Phase 5A — Streaming Max-Log-MAP QPSK/16/64/256QAM Soft Demapper
// + TS 38.211 Gold Descrambler + Built-in 256-bit LLR Beat Packer
// Clean-room portable SystemVerilog (Vivado XSim + Quartus Prime Pro 26.3, 250 MHz).
// Throughput: 1 RE/cycle @ 250 MHz (2.0 Gbps LLR output on 256QAM), 100% bit-exact vs
// software/nr_phy_phase5.py::ul_demap_descramble_fp24 (LLR_MAX=120, scale=6.0).
// Resources: 23 Arria 10 18x18 DSP blocks (~1.5% of 10AXF40AA/10AT115).
`timescale 1ns/1ps

module nr_qam_demapper (
    input  logic         clk,
    input  logic         rst,
    input  logic         start,
    // Configuration (latched on start && !busy)
    input  logic [19:0]  nof_re,        // Total REs (>0)
    input  logic [3:0]   q_m,           // Modulation order: 2, 4, 6, 8
    input  logic         scram_en,      // 1 = apply 3GPP TS 38.211 Gold descrambling
    input  logic [30:0]  c_init,        // Gold PRG seed
    input  logic [20:0]  scram_offset,  // Gold PRG bit offset
    // Input RE stream (1 RE/cycle; fed by nr_mimo_equalizer or standalone unpacker)
    input  logic         in_valid,
    output logic         in_ready,
    input  logic [23:0]  in_re_fp24,
    input  logic [23:0]  in_im_fp24,
    input  logic [23:0]  in_nvar_fp24,
    input  logic         in_last,
    // Per-RE parallel LLR tap (fires on every RE entering the 256-bit packer)
    output logic         out_re_valid,
    output logic [63:0]  out_re_llrs,   // Up to 8 signed int8 LLRs [b0..b_{qm-1}]
    output logic         out_re_last,
    // Built-in 256-bit AXI-Stream LLR beat output (32 signed int8 LLRs/beat, zero-padded tail)
    output logic         out_valid,
    input  logic         out_ready,
    output logic [255:0] out_data,
    output logic         out_last,
    // Status
    output logic         busy,
    output logic         done,
    output logic         error
);
    import nr_fp24_pkg::*;

    // ------------------------------------------------------------------------
    // Exact FP24 Constants (matching software/nr_phy_phase5.py)
    // ------------------------------------------------------------------------
    localparam logic [23:0] FP24_SCALE6       = 24'h40c000; // 6.0 = 120.0 / 20.0
    localparam logic [23:0] FP24_QPSK_4_S2    = 24'h403505; // 4 / sqrt(2)
    localparam logic [23:0] FP24_Q16_INV_W    = 24'h3fca63; // 1 / (2 / sqrt(10))
    localparam logic [23:0] FP24_Q16_4_S10    = 24'h3fa1e9; // 4 / sqrt(10)
    localparam logic [23:0] FP24_Q16_NEG4_S10 = 24'hbfa1e9; // -4 / sqrt(10)
    localparam logic [23:0] FP24_Q16_0P8      = 24'h3f4ccd; // 0.8
    localparam logic [23:0] FP24_Q64_INV_WN   = 24'h404f62; // 1 / (2 / sqrt(42))
    localparam logic [23:0] FP24_Q64_INV_WW   = 24'h3fcf62; // 1 / (4 / sqrt(42))
    localparam logic [23:0] FP24_Q256_INV_WN  = 24'h40d09d; // 1 / (2 / sqrt(170))
    localparam logic [23:0] FP24_Q256_INV_WW  = 24'h40509d; // 1 / (4 / sqrt(170))

    // ------------------------------------------------------------------------
    // Helper Functions: Interval Index & Piecewise-Linear LUTs (<= 3 LUT levels)
    // ------------------------------------------------------------------------
    function automatic logic [3:0] floor_idx_fp24(
        input logic [23:0] sc,
        input logic [4:0]  n_int
    );
        logic              s;
        logic [7:0]        e;
        logic [14:0]       m;
        logic [3:0]        ipart;
        logic              has_frac;
        logic signed [5:0] fl;
        logic signed [5:0] half;
        logic signed [5:0] shifted;
        logic [4:0]        max_idx;

        s = sc[23];
        e = sc[22:15];
        m = sc[14:0];
        ipart    = 4'd0;
        has_frac = 1'b0;

        if (e < 8'd127) begin
            fl = (s && (e != 8'd0)) ? -6'sd1 : 6'sd0;
        end else if (e >= 8'd131) begin
            fl = s ? -6'sd16 : 6'sd15;
        end else begin
            case (e[1:0])
                2'd3: begin // e == 127
                    ipart    = 4'd1;
                    has_frac = (m != 15'd0);
                end
                2'd0: begin // e == 128
                    ipart    = {2'b01, m[14]};
                    has_frac = (m[13:0] != 14'd0);
                end
                2'd1: begin // e == 129
                    ipart    = {1'b0, 1'b1, m[14:13]};
                    has_frac = (m[12:0] != 13'd0);
                end
                default: begin // e == 130
                    ipart    = {1'b1, m[14:12]};
                    has_frac = (m[11:0] != 12'd0);
                end
            endcase
            if (s) begin
                fl = -$signed({2'b00, ipart}) - (has_frac ? 6'sd1 : 6'sd0);
            end else begin
                fl = $signed({2'b00, ipart});
            end
        end

        half    = $signed({2'b00, n_int[4:1]});
        max_idx = n_int - 5'd1;
        shifted = fl + half;
        if (shifted < 6'sd0) begin
            return 4'd0;
        end else if (shifted > $signed({1'b0, max_idx})) begin
            return max_idx[3:0];
        end else begin
            return shifted[3:0];
        end
    endfunction

    // 16QAM bit-pair 0 slope & intercept (n_int = 4)
    function automatic logic [23:0] lut_q16_p0_sl(input logic [1:0] idx);
        case (idx)
            2'd0: return 24'h4021e9;
            2'd1: return 24'h3fa1e9;
            2'd2: return 24'h3fa1e9;
            2'd3: return 24'h4021e9;
        endcase
    endfunction

    function automatic logic [23:0] lut_q16_p0_ic(input logic [1:0] idx);
        case (idx)
            2'd0: return 24'h3f4ccd;
            2'd1: return 24'h000000;
            2'd2: return 24'h000000;
            2'd3: return 24'hbf4ccd;
        endcase
    endfunction

    // 64QAM bit-pairs 0, 1 (n_int = 8) & bit-pair 2 (n_int = 4)
    function automatic logic [23:0] lut_q64_p0_sl(input logic [2:0] idx);
        case (idx)
            3'd0: return 24'h401e02;
            3'd1: return 24'h3fed03;
            3'd2: return 24'h3f9e02;
            3'd3: return 24'h3f1e02;
            3'd4: return 24'h3f1e02;
            3'd5: return 24'h3f9e02;
            3'd6: return 24'h3fed03;
            3'd7: return 24'h401e02;
        endcase
    endfunction

    function automatic logic [23:0] lut_q64_p0_ic(input logic [2:0] idx);
        case (idx)
            3'd0: return 24'h3f9249;
            3'd1: return 24'h3f1249;
            3'd2: return 24'h3e430c;
            3'd3: return 24'h000000;
            3'd4: return 24'h000000;
            3'd5: return 24'hbe430c;
            3'd6: return 24'hbf1249;
            3'd7: return 24'hbf9249;
        endcase
    endfunction

    function automatic logic [23:0] lut_q64_p1_sl(input logic [2:0] idx);
        case (idx)
            3'd0: return 24'h3f9e02;
            3'd1: return 24'h3f1e02;
            3'd2: return 24'h3f1e02;
            3'd3: return 24'h3f9e02;
            3'd4: return 24'hbf9e02;
            3'd5: return 24'hbf1e02;
            3'd6: return 24'hbf1e02;
            3'd7: return 24'hbf9e02;
        endcase
    endfunction

    function automatic logic [23:0] lut_q64_p1_ic(input logic [2:0] idx);
        case (idx)
            3'd0: return 24'h3f73cf;
            3'd1: return 24'h3ec30c;
            3'd2: return 24'h3ec30c;
            3'd3: return 24'h3f1249;
            3'd4: return 24'h3f1249;
            3'd5: return 24'h3ec30c;
            3'd6: return 24'h3ec30c;
            3'd7: return 24'h3f73cf;
        endcase
    endfunction

    function automatic logic [23:0] lut_q64_p2_sl(input logic [1:0] idx);
        case (idx)
            2'd0: return 24'h3f1e02;
            2'd1: return 24'hbf1e02;
            2'd2: return 24'h3f1e02;
            2'd3: return 24'hbf1e02;
        endcase
    endfunction

    function automatic logic [23:0] lut_q64_p2_ic(input logic [1:0] idx);
        case (idx)
            2'd0: return 24'h3f1249;
            2'd1: return 24'hbe430c;
            2'd2: return 24'hbe430c;
            2'd3: return 24'h3f1249;
        endcase
    endfunction

    // 256QAM bit-pairs 0, 1, 2 (n_int = 16) & bit-pair 3 (n_int = 8)
    function automatic logic [23:0] lut_q256_p0_sl(input logic [3:0] idx);
        case (idx)
            4'd0:  return 24'h401d13;
            4'd1:  return 24'h400971;
            4'd2:  return 24'h3feb9d;
            4'd3:  return 24'h3fc458;
            4'd4:  return 24'h3f9d13;
            4'd5:  return 24'h3f6b9d;
            4'd6:  return 24'h3f1d13;
            4'd7:  return 24'h3e9d13;
            4'd8:  return 24'h3e9d13;
            4'd9:  return 24'h3f1d13;
            4'd10: return 24'h3f6b9d;
            4'd11: return 24'h3f9d13;
            4'd12: return 24'h3fc458;
            4'd13: return 24'h3feb9d;
            4'd14: return 24'h400971;
            4'd15: return 24'h401d13;
        endcase
    endfunction

    function automatic logic [23:0] lut_q256_p0_ic(input logic [3:0] idx);
        case (idx)
            4'd0:  return 24'h3fa8a9;
            4'd1:  return 24'h3f7cfd;
            4'd2:  return 24'h3f34b5;
            4'd3:  return 24'h3ef0f1;
            4'd4:  return 24'h3e9091;
            4'd5:  return 24'h3e1091;
            4'd6:  return 24'h3d40c1;
            4'd7:  return 24'h000000;
            4'd8:  return 24'h000000;
            4'd9:  return 24'hbd40c1;
            4'd10: return 24'hbe1091;
            4'd11: return 24'hbe9091;
            4'd12: return 24'hbef0f1;
            4'd13: return 24'hbf34b5;
            4'd14: return 24'hbf7cfd;
            4'd15: return 24'hbfa8a9;
        endcase
    endfunction

    function automatic logic [23:0] lut_q256_p1_sl(input logic [3:0] idx);
        case (idx)
            4'd0:  return 24'h3f9d13;
            4'd1:  return 24'h3f6b9d;
            4'd2:  return 24'h3f1d13;
            4'd3:  return 24'h3e9d13;
            4'd4:  return 24'h3e9d13;
            4'd5:  return 24'h3f1d13;
            4'd6:  return 24'h3f6b9d;
            4'd7:  return 24'h3f9d13;
            4'd8:  return 24'hbf9d13;
            4'd9:  return 24'hbf6b9d;
            4'd10: return 24'hbf1d13;
            4'd11: return 24'hbe9d13;
            4'd12: return 24'hbe9d13;
            4'd13: return 24'hbf1d13;
            4'd14: return 24'hbf6b9d;
            4'd15: return 24'hbf9d13;
        endcase
    endfunction

    function automatic logic [23:0] lut_q256_p1_ic(input logic [3:0] idx);
        case (idx)
            4'd0:  return 24'h3f8485;
            4'd1:  return 24'h3f34b5;
            4'd2:  return 24'h3ed8d9;
            4'd3:  return 24'h3e40c1;
            4'd4:  return 24'h3e40c1;
            4'd5:  return 24'h3ea8a9;
            4'd6:  return 24'h3ed8d9;
            4'd7:  return 24'h3ef0f1;
            4'd8:  return 24'h3ef0f1;
            4'd9:  return 24'h3ed8d9;
            4'd10: return 24'h3ea8a9;
            4'd11: return 24'h3e40c1;
            4'd12: return 24'h3e40c1;
            4'd13: return 24'h3ed8d9;
            4'd14: return 24'h3f34b5;
            4'd15: return 24'h3f8485;
        endcase
    endfunction

    function automatic logic [23:0] lut_q256_p2_sl(input logic [3:0] idx);
        case (idx)
            4'd0:  return 24'h3f1d13;
            4'd1:  return 24'h3e9d13;
            4'd2:  return 24'h3e9d13;
            4'd3:  return 24'h3f1d13;
            4'd4:  return 24'hbf1d13;
            4'd5:  return 24'hbe9d13;
            4'd6:  return 24'hbe9d13;
            4'd7:  return 24'hbf1d13;
            4'd8:  return 24'h3f1d13;
            4'd9:  return 24'h3e9d13;
            4'd10: return 24'h3e9d13;
            4'd11: return 24'h3f1d13;
            4'd12: return 24'hbf1d13;
            4'd13: return 24'hbe9d13;
            4'd14: return 24'hbe9d13;
            4'd15: return 24'hbf1d13;
        endcase
    endfunction

    function automatic logic [23:0] lut_q256_p2_ic(input logic [3:0] idx);
        case (idx)
            4'd0:  return 24'h3f1c9d;
            4'd1:  return 24'h3e9091;
            4'd2:  return 24'h3e9091;
            4'd3:  return 24'h3f0485;
            4'd4:  return 24'hbe70f1;
            4'd5:  return 24'hbdc0c1;
            4'd6:  return 24'hbdc0c1;
            4'd7:  return 24'hbe1091;
            4'd8:  return 24'hbe1091;
            4'd9:  return 24'hbdc0c1;
            4'd10: return 24'hbdc0c1;
            4'd11: return 24'hbe70f1;
            4'd12: return 24'h3f0485;
            4'd13: return 24'h3e9091;
            4'd14: return 24'h3e9091;
            4'd15: return 24'h3f1c9d;
        endcase
    endfunction

    function automatic logic [23:0] lut_q256_p3_sl(input logic [2:0] idx);
        case (idx)
            3'd0: return 24'h3e9d13;
            3'd1: return 24'hbe9d13;
            3'd2: return 24'h3e9d13;
            3'd3: return 24'hbe9d13;
            3'd4: return 24'h3e9d13;
            3'd5: return 24'hbe9d13;
            3'd6: return 24'h3e9d13;
            3'd7: return 24'hbe9d13;
        endcase
    endfunction

    function automatic logic [23:0] lut_q256_p3_ic(input logic [2:0] idx);
        case (idx)
            3'd0: return 24'h3ea8a9;
            3'd1: return 24'hbe70f1;
            3'd2: return 24'h3e1091;
            3'd3: return 24'hbd40c1;
            3'd4: return 24'hbd40c1;
            3'd5: return 24'h3e1091;
            3'd6: return 24'hbe70f1;
            3'd7: return 24'h3ea8a9;
        endcase
    endfunction

    // ------------------------------------------------------------------------
    // Control FSM & Latched Configuration
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] {
        ST_IDLE = 2'd0,
        ST_INIT = 2'd1,
        ST_RUN  = 2'd2
    } state_t;

    state_t      state;
    logic [19:0] nof_re_reg;
    logic [3:0]  qm_reg;
    logic        scram_en_reg;
    logic [30:0] c_init_reg;
    logic [20:0] scram_off_reg;

    // Pre-decoded modulation parameters (registered in ST_INIT)
    logic [3:0]  qm_pairs;         // 1, 2, 3, 4 (q_m / 2)
    logic [23:0] inv_w_narrow_reg;
    logic [23:0] inv_w_wide_reg;
    logic [4:0]  n_int_narrow_reg; // 4, 8, 16
    logic [4:0]  n_int_wide_reg;   // 4, 8

    logic [19:0] in_re_rem;

    // Suppress unused-input lint on in_last (exact framing uses nof_re)
    logic        unused_in_last;
    assign unused_in_last = in_last;

    // ------------------------------------------------------------------------
    // TS 38.211 Gold PRG (OUT_BITS = 8 -> 1 LUT level) + 16-bit Reservoir
    // ------------------------------------------------------------------------
    logic       gold_init_valid;
    logic       gold_ready;
    logic       gold_ready_q;
    logic       gold_step_en;
    logic [7:0] gold_seq_bits;

    nr_gold_prg #(
        .OUT_BITS(8)
    ) u_gold (
        .clk        (clk),
        .rst        (rst),
        .init_valid (gold_init_valid),
        .c_init     (c_init_reg),
        .bit_offset (scram_off_reg),
        .ready      (gold_ready),
        .step_en    (gold_step_en),
        .seq_bits   (gold_seq_bits)
    );

    logic [15:0] gold_res;        // Up to 8 pairs (16 bits) of Gold sequence
    logic [3:0]  gold_res_pairs;  // 0..8 valid 2-bit pairs in gold_res

    // ------------------------------------------------------------------------
    // Lockstep Stallable 17-Stage Demapper Pipeline (T=1 .. T=18)
    //   nr_fp24_mul = 2 cyc, nr_fp24_add = 5 cyc, nr_fp24_rcp = 11 cyc
    // ------------------------------------------------------------------------
    logic        pipe_en;
    logic        gold_ok;
    logic        in_accept;

    // Stage T=1..16 sideband shift registers (index 1 = Stage 1, index 16 = Stage 16)
    logic        valid_d  [1:16];
    logic        last_d   [1:16];
    logic        inv_nv_d [1:16];

    // Stage T=1 registered inputs
    logic [23:0] s1_axis [0:1]; // 0 = Re, 1 = Im
    logic [23:0] s1_nvar;

    // Noise variance reciprocal branch: T=1 -> T=12 (rcp, 11 cyc) -> T=14 (mul 6.0, 2 cyc)
    logic [23:0] rcp_n;
    logic [23:0] rcp6;

    nr_fp24_rcp u_rcp (
        .clk (clk),
        .en  (pipe_en),
        .a   (s1_nvar),
        .y   (rcp_n)
    );

    nr_fp24_mul u_rcp6 (
        .clk (clk),
        .en  (pipe_en),
        .a   (rcp_n),
        .b   (FP24_SCALE6),
        .y   (rcp6)
    );

    // Dual-axis (Re & Im) parallel Max-Log-MAP datapath (1 RE/cycle)
    logic [23:0] s16_lv [0:1][0:3]; // T=16 outputs: (slope*v + ic) * (6.0 / nvar)

    genvar ax, p;
    generate
        for (ax = 0; ax < 2; ax++) begin : gen_axis
            logic [23:0] sc_n; // T=3
            logic [23:0] sc_w; // T=3
            logic [23:0] v_d2, v_d3;
            logic [3:0]  s4_idx_n;
            logic [2:0]  s4_idx_w;
            logic [23:0] s4_v;
            logic [23:0] s5_v;
            logic [23:0] s5_slope [0:3];
            logic [23:0] s5_ic    [0:3];

            nr_fp24_mul u_sc_narrow (
                .clk (clk),
                .en  (pipe_en),
                .a   (s1_axis[ax]),
                .b   (inv_w_narrow_reg),
                .y   (sc_n)
            );

            nr_fp24_mul u_sc_wide (
                .clk (clk),
                .en  (pipe_en),
                .a   (s1_axis[ax]),
                .b   (inv_w_wide_reg),
                .y   (sc_w)
            );

            // Delay axis value (T=1 -> T=3), compute floor_idx (T=3 -> T=4), ROM lookup (T=4 -> T=5)
            always_ff @(posedge clk) begin
                if (pipe_en) begin
                    logic [3:0] idx_w_tmp;
                    idx_w_tmp = floor_idx_fp24(sc_w, n_int_wide_reg);
                    v_d2     <= s1_axis[ax];
                    v_d3     <= v_d2;
                    s4_v     <= v_d3;
                    s4_idx_n <= floor_idx_fp24(sc_n, n_int_narrow_reg);
                    s4_idx_w <= idx_w_tmp[2:0];
                    s5_v     <= s4_v;

                    // Pure ROM mux from registered s4_idx_n / s4_idx_w / qm_reg (<= 2 LUT levels)
                    case (qm_reg)
                        4'd2: begin
                            s5_slope[0] <= FP24_QPSK_4_S2;
                            s5_ic[0]    <= FP24_ZERO;
                            s5_slope[1] <= FP24_ZERO; s5_ic[1] <= FP24_ZERO;
                            s5_slope[2] <= FP24_ZERO; s5_ic[2] <= FP24_ZERO;
                            s5_slope[3] <= FP24_ZERO; s5_ic[3] <= FP24_ZERO;
                        end
                        4'd4: begin
                            s5_slope[0] <= lut_q16_p0_sl(s4_idx_n[1:0]);
                            s5_ic[0]    <= lut_q16_p0_ic(s4_idx_n[1:0]);
                            // Bit-pair 1: 0.8 - 4/sqrt(10)*|v| == (v<0 ? +4/sqrt(10) : -4/sqrt(10))*v + 0.8
                            s5_slope[1] <= s4_v[23] ? FP24_Q16_4_S10 : FP24_Q16_NEG4_S10;
                            s5_ic[1]    <= FP24_Q16_0P8;
                            s5_slope[2] <= FP24_ZERO; s5_ic[2] <= FP24_ZERO;
                            s5_slope[3] <= FP24_ZERO; s5_ic[3] <= FP24_ZERO;
                        end
                        4'd6: begin
                            s5_slope[0] <= lut_q64_p0_sl(s4_idx_n[2:0]);
                            s5_ic[0]    <= lut_q64_p0_ic(s4_idx_n[2:0]);
                            s5_slope[1] <= lut_q64_p1_sl(s4_idx_n[2:0]);
                            s5_ic[1]    <= lut_q64_p1_ic(s4_idx_n[2:0]);
                            s5_slope[2] <= lut_q64_p2_sl(s4_idx_w[1:0]);
                            s5_ic[2]    <= lut_q64_p2_ic(s4_idx_w[1:0]);
                            s5_slope[3] <= FP24_ZERO; s5_ic[3] <= FP24_ZERO;
                        end
                        default: begin
                            // q_m == 8 (256QAM)
                            s5_slope[0] <= lut_q256_p0_sl(s4_idx_n);
                            s5_ic[0]    <= lut_q256_p0_ic(s4_idx_n);
                            s5_slope[1] <= lut_q256_p1_sl(s4_idx_n);
                            s5_ic[1]    <= lut_q256_p1_ic(s4_idx_n);
                            s5_slope[2] <= lut_q256_p2_sl(s4_idx_n);
                            s5_ic[2]    <= lut_q256_p2_ic(s4_idx_n);
                            s5_slope[3] <= lut_q256_p3_sl(s4_idx_w);
                            s5_ic[3]    <= lut_q256_p3_ic(s4_idx_w);
                        end
                    endcase
                end
            end

            for (p = 0; p < 4; p++) begin : gen_pair
                logic [23:0] prod_p;   // T=7
                logic [23:0] ic_d6;    // T=6
                logic [23:0] ic_d7;    // T=7
                logic [23:0] lin_p;    // T=12 (5-cycle nr_fp24_add)
                logic [23:0] lin_d13;  // T=13
                logic [23:0] lin_d14;  // T=14 (aligned with rcp6)

                nr_fp24_mul u_mul_slope (
                    .clk (clk),
                    .en  (pipe_en),
                    .a   (s5_slope[p]),
                    .b   (s5_v),
                    .y   (prod_p)
                );

                always_ff @(posedge clk) begin
                    if (pipe_en) begin
                        ic_d6   <= s5_ic[p];
                        ic_d7   <= ic_d6;
                        lin_d13 <= lin_p;
                        lin_d14 <= lin_d13;
                    end
                end

                nr_fp24_add u_add_ic (
                    .clk (clk),
                    .en  (pipe_en),
                    .a   (prod_p),
                    .b   (ic_d7),
                    .y   (lin_p)
                );

                nr_fp24_mul u_mul_rcp6 (
                    .clk (clk),
                    .en  (pipe_en),
                    .a   (lin_d14),
                    .b   (rcp6),
                    .y   (s16_lv[ax][p])
                );
            end
        end
    endgenerate

    // Stage T=17: Quantized int8 LLRs [re0, im0, re1, im1, re2, im2, re3, im3]
    logic signed [7:0] s17_llrs [0:7];
    logic              s17_valid;
    logic              s17_last;

    // Stage T=18: Descrambled per-RE output register feeding 256-bit packer
    logic              re_valid;
    logic              re_ready;
    logic [63:0]       re_llrs;
    logic              re_last;

    // ------------------------------------------------------------------------
    // Built-in 256-bit LLR Beat Packer (16 x 16-bit chunks = 32 signed int8 LLRs)
    // Handles q_m in {2, 4, 6, 8} including 6-byte straddling & zero-padded tails
    // ------------------------------------------------------------------------
    logic [15:0] pack_buf [0:15];
    logic [4:0]  pack_cnt;            // 0..15 valid 16-bit chunks in pack_buf
    logic        tail_flush_pending;  // 1 when 64QAM last RE spilled 1..2 chunks

    // Combinational helpers
    logic        cfg_ok;
    logic        consume_gold;
    logic [3:0]  gold_pairs_after;
    logic [15:0] gold_res_shifted;
    logic [15:0] gold_res_next;
    logic [3:0]  gold_pairs_next;

    logic        re_fire;
    logic [4:0]  pack_new_cnt;
    logic [255:0] pack_merged_beat;
    logic [255:0] pack_tail_beat;

    // Separate continuous assigns for clean sensitivity (no shared always_comb with u_gold)
    assign cfg_ok = ((qm_reg == 4'd2) || (qm_reg == 4'd4) ||
                     (qm_reg == 4'd6) || (qm_reg == 4'd8)) &&
                    (nof_re_reg != 20'd0);

    assign gold_init_valid  = (state == ST_INIT) && cfg_ok && scram_en_reg;
    assign re_ready         = (!tail_flush_pending) && ((!out_valid) || out_ready);
    assign gold_ok          = (!scram_en_reg) || (!s17_valid) || (gold_res_pairs >= qm_pairs);
    assign pipe_en          = (state == ST_RUN) && ((!re_valid) || re_ready) && gold_ok;

    assign in_ready         = (state == ST_RUN) && (in_re_rem != 20'd0) && pipe_en;
    assign in_accept        = in_valid && in_ready;

    assign consume_gold     = pipe_en && s17_valid && scram_en_reg;
    assign gold_pairs_after = gold_res_pairs - (consume_gold ? qm_pairs : 4'd0);
    assign gold_step_en     = (state == ST_RUN) && scram_en_reg && gold_ready_q && (gold_pairs_after <= 4'd4);

    assign re_fire          = re_valid && re_ready;
    assign out_re_valid     = re_fire;
    assign out_re_llrs      = re_llrs;
    assign out_re_last      = re_last;
    assign pack_new_cnt     = pack_cnt + {1'b0, qm_pairs};
    assign busy             = (state != ST_IDLE);

    // Gold reservoir shift + refill
    always_comb begin
        if (consume_gold) begin
            case (qm_pairs)
                4'd1:    gold_res_shifted = {2'd0, gold_res[15:2]};
                4'd2:    gold_res_shifted = {4'd0, gold_res[15:4]};
                4'd3:    gold_res_shifted = {6'd0, gold_res[15:6]};
                default: gold_res_shifted = {8'd0, gold_res[15:8]};
            endcase
        end else begin
            gold_res_shifted = gold_res;
        end

        gold_res_next = gold_res_shifted;
        if (gold_step_en) begin
            case (gold_pairs_after)
                4'd0:    gold_res_next[7:0]   = gold_seq_bits;
                4'd1:    gold_res_next[9:2]   = gold_seq_bits;
                4'd2:    gold_res_next[11:4]  = gold_seq_bits;
                4'd3:    gold_res_next[13:6]  = gold_seq_bits;
                default: gold_res_next[15:8]  = gold_seq_bits;
            endcase
            gold_pairs_next = gold_pairs_after + 4'd4;
        end else begin
            gold_pairs_next = gold_pairs_after;
        end
    end

    // 256-bit beat packer combinational merge (<= 2 LUT levels per 16-bit chunk)
    always_comb begin
        for (int c = 0; c < 16; c++) begin
            logic [15:0] ch_val;
            if (c < int'(pack_cnt)) begin
                ch_val = pack_buf[c];
            end else if (c < int'(pack_new_cnt)) begin
                logic [1:0] rel;
                rel = 2'(c - int'(pack_cnt));
                ch_val = re_llrs[rel*16 +: 16];
            end else begin
                ch_val = 16'd0;
            end
            pack_merged_beat[c*16 +: 16] = ch_val;

            if (c < int'(pack_cnt)) begin
                pack_tail_beat[c*16 +: 16] = pack_buf[c];
            end else begin
                pack_tail_beat[c*16 +: 16] = 16'd0;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Sequential Control, Pipeline Sideband, Quantizer, Descrambler & Packer
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state              <= ST_IDLE;
            nof_re_reg         <= 20'd0;
            qm_reg             <= 4'd2;
            scram_en_reg       <= 1'b0;
            c_init_reg         <= 31'd0;
            scram_off_reg      <= 21'd0;
            qm_pairs           <= 4'd1;
            inv_w_narrow_reg   <= FP24_Q16_INV_W;
            inv_w_wide_reg     <= FP24_Q64_INV_WW;
            n_int_narrow_reg   <= 5'd4;
            n_int_wide_reg     <= 5'd4;
            in_re_rem          <= 20'd0;
            gold_ready_q       <= 1'b0;
            gold_res           <= 16'd0;
            gold_res_pairs     <= 4'd0;
            for (int k = 1; k <= 16; k++) begin
                valid_d[k]  <= 1'b0;
                last_d[k]   <= 1'b0;
                inv_nv_d[k] <= 1'b0;
            end
            s17_valid          <= 1'b0;
            s17_last           <= 1'b0;
            re_valid           <= 1'b0;
            re_last            <= 1'b0;
            pack_cnt           <= 5'd0;
            tail_flush_pending <= 1'b0;
            out_valid          <= 1'b0;
            out_last           <= 1'b0;
            done               <= 1'b0;
            error              <= 1'b0;
        end else begin
            done  <= 1'b0;
            error <= 1'b0;

            case (state)
                ST_IDLE: begin
                    out_valid <= 1'b0;
                    out_last  <= 1'b0;
                    if (start) begin
                        nof_re_reg    <= nof_re;
                        qm_reg        <= q_m;
                        scram_en_reg  <= scram_en;
                        c_init_reg    <= c_init;
                        scram_off_reg <= scram_offset;
                        state         <= ST_INIT;
                    end
                end

                ST_INIT: begin
                    if (!cfg_ok) begin
                        error <= 1'b1;
                        state <= ST_IDLE;
                    end else begin
                        qm_pairs <= {1'b0, qm_reg[3:1]};
                        case (qm_reg)
                            4'd4: begin
                                inv_w_narrow_reg <= FP24_Q16_INV_W;
                                inv_w_wide_reg   <= FP24_Q64_INV_WW;
                                n_int_narrow_reg <= 5'd4;
                                n_int_wide_reg   <= 5'd4;
                            end
                            4'd6: begin
                                inv_w_narrow_reg <= FP24_Q64_INV_WN;
                                inv_w_wide_reg   <= FP24_Q64_INV_WW;
                                n_int_narrow_reg <= 5'd8;
                                n_int_wide_reg   <= 5'd4;
                            end
                            4'd8: begin
                                inv_w_narrow_reg <= FP24_Q256_INV_WN;
                                inv_w_wide_reg   <= FP24_Q256_INV_WW;
                                n_int_narrow_reg <= 5'd16;
                                n_int_wide_reg   <= 5'd8;
                            end
                            default: begin
                                // q_m == 2 (QPSK)
                                inv_w_narrow_reg <= FP24_Q16_INV_W;
                                inv_w_wide_reg   <= FP24_Q64_INV_WW;
                                n_int_narrow_reg <= 5'd4;
                                n_int_wide_reg   <= 5'd4;
                            end
                        endcase

                        in_re_rem          <= nof_re_reg;
                        gold_ready_q       <= 1'b0;
                        gold_res           <= 16'd0;
                        gold_res_pairs     <= 4'd0;
                        for (int k = 1; k <= 16; k++) begin
                            valid_d[k]  <= 1'b0;
                            last_d[k]   <= 1'b0;
                            inv_nv_d[k] <= 1'b0;
                        end
                        s17_valid          <= 1'b0;
                        s17_last           <= 1'b0;
                        re_valid           <= 1'b0;
                        re_last            <= 1'b0;
                        pack_cnt           <= 5'd0;
                        tail_flush_pending <= 1'b0;
                        out_valid          <= 1'b0;
                        out_last           <= 1'b0;
                        state              <= ST_RUN;
                    end
                end

                ST_RUN: begin
                    gold_ready_q   <= gold_ready;
                    // Gold reservoir update
                    gold_res       <= gold_res_next;
                    gold_res_pairs <= gold_pairs_next;

                    // Input RE counter
                    if (in_accept) begin
                        in_re_rem <= in_re_rem - 20'd1;
                    end

                    // Lockstep pipeline stages T=1..18
                    if (pipe_en) begin
                        valid_d[1]  <= in_accept;
                        last_d[1]   <= in_accept && (in_re_rem == 20'd1);
                        inv_nv_d[1] <= fp24_is_zero(in_nvar_fp24) ||
                                       fp24_is_inf(in_nvar_fp24)  ||
                                       in_nvar_fp24[23];
                        for (int k = 2; k <= 16; k++) begin
                            valid_d[k]  <= valid_d[k-1];
                            last_d[k]   <= last_d[k-1];
                            inv_nv_d[k] <= inv_nv_d[k-1];
                        end

                        s17_valid <= valid_d[16];
                        s17_last  <= last_d[16];

                        re_valid  <= s17_valid;
                        re_last   <= s17_last;
                    end else if (re_fire) begin
                        // Downstream consumed re_valid while pipeline was stalled on gold_ok
                        re_valid <= 1'b0;
                        re_last  <= 1'b0;
                    end

                    // 256-bit Beat Packer control
                    if (out_valid && out_ready && out_last) begin
                        out_valid <= 1'b0;
                        out_last  <= 1'b0;
                        done      <= 1'b1;
                        state     <= ST_IDLE;
                    end else if (tail_flush_pending) begin
                        if ((!out_valid) || out_ready) begin
                            out_valid          <= 1'b1;
                            out_last           <= 1'b1;
                            pack_cnt           <= 5'd0;
                            tail_flush_pending <= 1'b0;
                        end
                    end else if (re_fire) begin
                        if (pack_new_cnt < 5'd16) begin
                            if (re_last) begin
                                out_valid <= 1'b1;
                                out_last  <= 1'b1;
                                pack_cnt  <= 5'd0;
                            end else begin
                                if (out_valid && out_ready) begin
                                    out_valid <= 1'b0;
                                    out_last  <= 1'b0;
                                end
                                pack_cnt <= pack_new_cnt;
                            end
                        end else if (pack_new_cnt == 5'd16) begin
                            out_valid <= 1'b1;
                            out_last  <= re_last;
                            pack_cnt  <= 5'd0;
                        end else begin
                            // pack_new_cnt in {17, 18} (64QAM straddling beat boundary)
                            out_valid          <= 1'b1;
                            out_last           <= 1'b0;
                            pack_cnt           <= pack_new_cnt - 5'd16;
                            tail_flush_pending <= re_last;
                        end
                    end else if (out_valid && out_ready) begin
                        out_valid <= 1'b0;
                        out_last  <= 1'b0;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // Datapath registers (no synchronous reset for clean Arria 10 routing)
    always_ff @(posedge clk) begin
        if (pipe_en) begin
            s1_axis[0] <= in_re_fp24;
            s1_axis[1] <= in_im_fp24;
            s1_nvar    <= in_nvar_fp24;

            // T=16 -> T=17: Quantize to signed int8 in [-120, +120] and interleave [re0, im0, ...]
            for (int pp = 0; pp < 4; pp++) begin
                if (inv_nv_d[16] || (pp >= int'(qm_pairs))) begin
                    s17_llrs[2*pp]     <= 8'sd0;
                    s17_llrs[2*pp + 1] <= 8'sd0;
                end else begin
                    s17_llrs[2*pp]     <= fp24_to_llr_s8(s16_lv[0][pp]);
                    s17_llrs[2*pp + 1] <= fp24_to_llr_s8(s16_lv[1][pp]);
                end
            end

            // T=17 -> T=18: Gold descramble (negate LLR where c[k] == 1)
            for (int k = 0; k < 8; k++) begin
                logic signed [7:0] d_llr;
                d_llr = (scram_en_reg && gold_res[k]) ? -s17_llrs[k] : s17_llrs[k];
                re_llrs[k*8 +: 8] <= d_llr;
            end
        end

        // 256-bit Beat Packer datapath
        if (state == ST_RUN) begin
            if (tail_flush_pending) begin
                if ((!out_valid) || out_ready) begin
                    out_data <= pack_tail_beat;
                end
            end else if (re_fire) begin
                if (pack_new_cnt < 5'd16) begin
                    if (re_last) begin
                        out_data <= pack_merged_beat;
                    end else begin
                        for (int c = 0; c < 16; c++) begin
                            if ((c >= int'(pack_cnt)) && (c < int'(pack_new_cnt))) begin
                                logic [1:0] rel;
                                rel = 2'(c - int'(pack_cnt));
                                pack_buf[c] <= re_llrs[rel*16 +: 16];
                            end
                        end
                    end
                end else if (pack_new_cnt == 5'd16) begin
                    out_data <= pack_merged_beat;
                end else begin
                    // pack_new_cnt in {17, 18}: emit full beat, spill 1..2 chunks into pack_buf[0..1]
                    out_data <= pack_merged_beat;
                    if (pack_cnt == 5'd14) begin
                        pack_buf[0] <= re_llrs[47:32];
                    end else begin
                        // pack_cnt == 15
                        pack_buf[0] <= re_llrs[31:16];
                        pack_buf[1] <= re_llrs[47:32];
                    end
                end
            end
        end
    end

endmodule
