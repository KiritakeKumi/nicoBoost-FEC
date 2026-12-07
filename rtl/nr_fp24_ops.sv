// SPDX-License-Identifier: GPL-3.0-only
// nicoBoost-FEC Phase 5 — Unified Pipelined FP24 (1s + 8e + 15m) Arithmetic Library
// Clean-room portable SystemVerilog (Vivado XSim + Quartus Prime Pro 26.3, 0 vendor IP).
// Automatically infers Arria 10 hardened 18x18 DSP blocks for 16u x 16u mantissa multiplies.
`timescale 1ns/1ps

package nr_fp24_pkg;
    localparam logic [23:0] FP24_ZERO    = 24'h000000;
    localparam logic [23:0] FP24_ONE     = 24'h3f8000;
    localparam logic [23:0] FP24_TWO     = 24'h400000;
    localparam logic [23:0] FP24_HALF    = 24'h3f0000;
    localparam logic [23:0] FP24_POS_INF = 24'h7f8000;
    localparam logic [23:0] FP24_NEG_INF = 24'hff8000;

    function automatic logic [23:0] bf16_to_fp24(input logic [15:0] b);
        if (b[14:7] == 8'd0) return FP24_ZERO;
        return {b, 8'd0};
    endfunction

    function automatic logic [23:0] fp32_to_fp24(input logic [31:0] f);
        logic [23:0] top24;
        logic        lsb, rnd, sticky;
        if (f[30:23] == 8'd0)  return FP24_ZERO;
        if (f[30:23] == 8'hff) return {f[31], 8'hff, 15'd0};
        top24  = f[31:8];
        lsb    = top24[0];
        rnd    = f[7];
        sticky = (f[6:0] != 7'd0);
        if (rnd && (lsb || sticky)) begin
            if (top24[22:0] == 23'h7f7fff) return {f[31], 8'hff, 15'd0};
            return top24 + 24'd1;
        end
        return top24;
    endfunction

    function automatic logic [31:0] fp24_to_fp32(input logic [23:0] h);
        if (h[22:15] == 8'd0) return 32'd0;
        return {h, 8'd0};
    endfunction

    function automatic logic [15:0] fp24_to_bf16(input logic [23:0] h);
        logic [15:0] top16;
        logic        lsb, rnd, sticky;
        if (h[22:15] == 8'd0)  return 16'd0;
        if (h[22:15] == 8'hff) return {h[23], 8'hff, 7'd0};
        top16  = h[23:8];
        lsb    = top16[0];
        rnd    = h[7];
        sticky = (h[6:0] != 7'd0);
        if (rnd && (lsb || sticky)) begin
            if (top16[14:0] == 15'h7f7f) return {h[23], 8'hff, 7'd0};
            return top16 + 16'd1;
        end
        return top16;
    endfunction

    function automatic logic [23:0] fp24_neg(input logic [23:0] h);
        if (h[22:15] == 8'd0) return FP24_ZERO;
        return {~h[23], h[22:0]};
    endfunction

    function automatic logic [23:0] fp24_abs(input logic [23:0] h);
        if (h[22:15] == 8'd0) return FP24_ZERO;
        return {1'b0, h[22:0]};
    endfunction

    function automatic logic fp24_is_zero(input logic [23:0] h);
        return (h[22:15] == 8'd0);
    endfunction

    function automatic logic fp24_is_inf(input logic [23:0] h);
        return (h[22:15] == 8'hff);
    endfunction

    // Exact signed int8 (-15..+15 for QPSK..256QAM ci8_t, or any int8) -> FP24
    function automatic logic [23:0] s8_to_fp24(input logic signed [7:0] v);
        logic       s;
        logic [7:0] mag;
        logic [2:0] msb;
        logic [14:0] m;
        if (v == 8'sd0) return FP24_ZERO;
        s   = v[7];
        mag = s ? (8'd0 - v) : v;
        if      (mag[7]) msb = 3'd7;
        else if (mag[6]) msb = 3'd6;
        else if (mag[5]) msb = 3'd5;
        else if (mag[4]) msb = 3'd4;
        else if (mag[3]) msb = 3'd3;
        else if (mag[2]) msb = 3'd2;
        else if (mag[1]) msb = 3'd1;
        else             msb = 3'd0;
        m = ({7'd0, mag} << (4'd15 - {1'b0, msb})) & 15'h7fff;
        return {s, (8'd127 + {5'd0, msb}), m};
    endfunction

    // Hardware FP24 (already scaled by 6.0 = 120/20) -> signed int8 LLR in [-120, +120]
    function automatic logic signed [7:0] fp24_to_llr_s8(input logic [23:0] h);
        logic        s;
        logic [7:0]  e;
        logic [15:0] sig;
        logic [16:0] rounded;
        logic [7:0]  mag;
        s = h[23];
        e = h[22:15];
        if (e < 8'd126) return 8'sd0;
        if (e >= 8'd134) return s ? -8'sd120 : 8'sd120;
        sig = {1'b1, h[14:0]};
        case (e)
            8'd126: begin rounded = {1'b0, sig} + 17'h08000; mag = {7'd0, rounded[16]}; end
            8'd127: begin rounded = {1'b0, sig} + 17'h04000; mag = {6'd0, rounded[16:15]}; end
            8'd128: begin rounded = {1'b0, sig} + 17'h02000; mag = {5'd0, rounded[16:14]}; end
            8'd129: begin rounded = {1'b0, sig} + 17'h01000; mag = {4'd0, rounded[16:13]}; end
            8'd130: begin rounded = {1'b0, sig} + 17'h00800; mag = {3'd0, rounded[16:12]}; end
            8'd131: begin rounded = {1'b0, sig} + 17'h00400; mag = {2'd0, rounded[16:11]}; end
            8'd132: begin rounded = {1'b0, sig} + 17'h00200; mag = {1'd0, rounded[16:10]}; end
            default:begin rounded = {1'b0, sig} + 17'h00100; mag = rounded[16:9]; end
        endcase
        if (mag > 8'd120) mag = 8'd120;
        return s ? -signed'(mag) : signed'(mag);
    endfunction
endpackage

// -----------------------------------------------------------------------------
// nr_fp24_mul: 2-cycle pipelined FP24 multiplier (infers 1 Arria 10 18x18 DSP)
// -----------------------------------------------------------------------------
module nr_fp24_mul (
    input  logic        clk,
    input  logic        en,
    input  logic [23:0] a,
    input  logic [23:0] b,
    output logic [23:0] y
);
    import nr_fp24_pkg::*;

    // Stage 1: registered 16u x 16u DSP product + exponent sum + special flags
    logic [31:0] s1_prod;
    logic signed [9:0] s1_exp;
    logic        s1_sign;
    logic        s1_zero;
    logic        s1_inf;

    always_ff @(posedge clk) begin
        if (en) begin
            s1_prod <= {1'b1, a[14:0]} * {1'b1, b[14:0]};
            s1_exp  <= $signed({2'b00, a[22:15]}) + $signed({2'b00, b[22:15]}) - 10'sd127;
            s1_sign <= a[23] ^ b[23];
            s1_zero <= (a[22:15] == 8'd0) || (b[22:15] == 8'd0);
            s1_inf  <= (a[22:15] == 8'hff) || (b[22:15] == 8'hff);
        end
    end

    // Stage 2: normalize + round-to-nearest-up + pack
    always_ff @(posedge clk) begin
        if (en) begin
            if (s1_zero) begin
                y <= FP24_ZERO;
            end else if (s1_inf) begin
                y <= {s1_sign, 8'hff, 15'd0};
            end else begin
                logic [15:0]       m_rnd;
                logic signed [9:0] e_r;
                if (s1_prod[31]) begin
                    m_rnd = {1'b0, s1_prod[30:16]} + {15'd0, s1_prod[15]};
                    e_r   = s1_exp + 10'sd1;
                end else begin
                    m_rnd = {1'b0, s1_prod[29:15]} + {15'd0, s1_prod[14]};
                    e_r   = s1_exp;
                end
                if (m_rnd[15]) begin
                    e_r = e_r + 10'sd1;
                end
                if (e_r <= 10'sd0) begin
                    y <= FP24_ZERO;
                end else if (e_r >= 10'sd255) begin
                    y <= {s1_sign, 8'hff, 15'd0};
                end else begin
                    y <= {s1_sign, e_r[7:0], m_rnd[15] ? 15'd0 : m_rnd[14:0]};
                end
            end
        end
    end
endmodule

// -----------------------------------------------------------------------------
// nr_fp24_add: 5-cycle pipelined FP24 adder/subtractor (0 DSPs, 250 MHz clean)
//   Stage 1A: special detect + exponent/mantissa compare + swap + exp diff
//   Stage 1B: 18-bit barrel right-shift alignment of smaller significand
//   Stage 2 : 18-bit add/sub + zero detect + priority LZC
//   Stage 3A: 18-bit barrel left-shift normalization + base exponent adjust
//   Stage 3B: round + carry exponent adjust + underflow/overflow clamp & pack
// -----------------------------------------------------------------------------
module nr_fp24_add (
    input  logic        clk,
    input  logic        en,
    input  logic [23:0] a,
    input  logic [23:0] b,
    output logic [23:0] y
);
    import nr_fp24_pkg::*;

    // Stage 1A: special cases + compare + swap + exponent diff
    logic        s1a_special;
    logic [23:0] s1a_special_val;
    logic        s1a_sign;
    logic        s1a_same_sign;
    logic [7:0]  s1a_exp;
    logic [17:0] s1a_mbig;
    logic [17:0] s1a_msml_raw;
    logic [7:0]  s1a_diff;

    always_ff @(posedge clk) begin
        if (en) begin
            logic        sa, sb;
            logic [7:0]  ea, eb;
            logic [15:0] ma, mb;
            sa = a[23]; ea = a[22:15]; ma = {1'b1, a[14:0]};
            sb = b[23]; eb = b[22:15]; mb = {1'b1, b[14:0]};

            if (ea == 8'hff) begin
                s1a_special     <= 1'b1;
                s1a_special_val <= {sa, 8'hff, 15'd0};
            end else if (eb == 8'hff) begin
                s1a_special     <= 1'b1;
                s1a_special_val <= {sb, 8'hff, 15'd0};
            end else if (ea == 8'd0) begin
                s1a_special     <= 1'b1;
                s1a_special_val <= (eb == 8'd0) ? FP24_ZERO : b;
            end else if (eb == 8'd0) begin
                s1a_special     <= 1'b1;
                s1a_special_val <= a;
            end else begin
                s1a_special     <= 1'b0;
                s1a_special_val <= FP24_ZERO;
                s1a_same_sign   <= (sa == sb);
                if ((ea > eb) || ((ea == eb) && (ma >= mb))) begin
                    s1a_sign     <= sa;
                    s1a_exp      <= ea;
                    s1a_mbig     <= {ma, 2'b00};
                    s1a_diff     <= ea - eb;
                    s1a_msml_raw <= {mb, 2'b00};
                end else begin
                    s1a_sign     <= sb;
                    s1a_exp      <= eb;
                    s1a_mbig     <= {mb, 2'b00};
                    s1a_diff     <= eb - ea;
                    s1a_msml_raw <= {ma, 2'b00};
                end
            end
        end
    end

    // Stage 1B: barrel right-shift alignment of smaller significand
    logic        s1_special;
    logic [23:0] s1_special_val;
    logic        s1_sign;
    logic        s1_same_sign;
    logic [7:0]  s1_exp;
    logic [17:0] s1_mbig;
    logic [17:0] s1_msml;

    always_ff @(posedge clk) begin
        if (en) begin
            s1_special     <= s1a_special;
            s1_special_val <= s1a_special_val;
            s1_sign        <= s1a_sign;
            s1_same_sign   <= s1a_same_sign;
            s1_exp         <= s1a_exp;
            s1_mbig        <= s1a_mbig;
            s1_msml        <= (s1a_diff >= 8'd18) ? 18'd0 : (s1a_msml_raw >> s1a_diff[4:0]);
        end
    end

    // Stage 2: 18-bit add/sub + priority LZC
    logic        s2_special;
    logic [23:0] s2_special_val;
    logic        s2_sign;
    logic        s2_same_sign;
    logic [7:0]  s2_exp;
    logic [18:0] s2_mag;
    logic [4:0]  s2_lzc;
    logic        s2_is_zero;

    always_ff @(posedge clk) begin
        if (en) begin
            s2_special     <= s1_special;
            s2_special_val <= s1_special_val;
            s2_sign        <= s1_sign;
            s2_same_sign   <= s1_same_sign;
            s2_exp         <= s1_exp;
            if (s1_same_sign) begin
                s2_mag     <= {1'b0, s1_mbig} + {1'b0, s1_msml};
                s2_lzc     <= 5'd0;
                s2_is_zero <= 1'b0;
            end else begin
                logic [17:0] d;
                logic [4:0]  lz;
                d = s1_mbig - s1_msml;
                s2_mag     <= {1'b0, d};
                s2_is_zero <= (d == 18'd0);
                if      (d[17]) lz = 5'd0;
                else if (d[16]) lz = 5'd1;
                else if (d[15]) lz = 5'd2;
                else if (d[14]) lz = 5'd3;
                else if (d[13]) lz = 5'd4;
                else if (d[12]) lz = 5'd5;
                else if (d[11]) lz = 5'd6;
                else if (d[10]) lz = 5'd7;
                else if (d[9])  lz = 5'd8;
                else if (d[8])  lz = 5'd9;
                else if (d[7])  lz = 5'd10;
                else if (d[6])  lz = 5'd11;
                else if (d[5])  lz = 5'd12;
                else if (d[4])  lz = 5'd13;
                else if (d[3])  lz = 5'd14;
                else if (d[2])  lz = 5'd15;
                else if (d[1])  lz = 5'd16;
                else            lz = 5'd17;
                s2_lzc <= lz;
            end
        end
    end

    // Stage 3A: shift normalize + base exponent adjust
    logic              s3a_special;
    logic [23:0]       s3a_special_val;
    logic              s3a_is_zero;
    logic              s3a_sign;
    logic [14:0]       s3a_mant;
    logic              s3a_rnd;
    logic signed [9:0] s3a_exp;

    always_ff @(posedge clk) begin
        if (en) begin
            s3a_special     <= s2_special;
            s3a_special_val <= s2_special_val;
            s3a_is_zero     <= s2_is_zero;
            s3a_sign        <= s2_sign;
            if (s2_same_sign) begin
                if (s2_mag[18]) begin
                    s3a_mant <= s2_mag[17:3];
                    s3a_rnd  <= s2_mag[2];
                    s3a_exp  <= $signed({2'b00, s2_exp}) + 10'sd1;
                end else begin
                    s3a_mant <= s2_mag[16:2];
                    s3a_rnd  <= s2_mag[1];
                    s3a_exp  <= $signed({2'b00, s2_exp});
                end
            end else begin
                logic [17:0] sh;
                sh = s2_mag[17:0] << s2_lzc;
                s3a_mant <= sh[16:2];
                s3a_rnd  <= sh[1];
                s3a_exp  <= $signed({2'b00, s2_exp}) - $signed({5'd0, s2_lzc});
            end
        end
    end

    // Stage 3B: round + carry adjust + clamp & pack
    always_ff @(posedge clk) begin
        if (en) begin
            if (s3a_special) begin
                y <= s3a_special_val;
            end else if (s3a_is_zero) begin
                y <= FP24_ZERO;
            end else begin
                logic [15:0]       m_rnd;
                logic signed [9:0] e_r;
                m_rnd = {1'b0, s3a_mant} + {15'd0, s3a_rnd};
                e_r   = m_rnd[15] ? (s3a_exp + 10'sd1) : s3a_exp;
                if (e_r <= 10'sd0) begin
                    y <= FP24_ZERO;
                end else if (e_r >= 10'sd255) begin
                    y <= {s3a_sign, 8'hff, 15'd0};
                end else begin
                    y <= {s3a_sign, e_r[7:0], m_rnd[15] ? 15'd0 : m_rnd[14:0]};
                end
            end
        end
    end
endmodule

// -----------------------------------------------------------------------------
// nr_fp24_rcp: 11-cycle pipelined FP24 reciprocal (1/a, 2 DSPs, ~15-bit accurate)
//   Stage 0    : LUT seed (1 cyc)
//   Stage 1..2 : xr = x_norm * r0_norm (2 cyc)
//   Stage 3..7 : t  = 2.0 - xr         (5 cyc)
//   Stage 8..9 : r1 = r0_norm * t      (2 cyc)
//   Stage 10   : exponent adjust & special mux (1 cyc) => TOTAL LATENCY = 11 CYCLES
// -----------------------------------------------------------------------------
module nr_fp24_rcp (
    input  logic        clk,
    input  logic        en,
    input  logic [23:0] a,
    output logic [23:0] y
);
    import nr_fp24_pkg::*;
    `include "nr_fp24_rcp_lut.svh"

    // Stage 0: LUT seed & normalized operand
    logic [23:0] s0_x_norm;
    logic [23:0] s0_r0_norm;
    logic        s0_sign;
    logic [7:0]  s0_ea;
    logic        s0_pow2;
    logic        s0_is_zero;
    logic        s0_is_inf;

    always_ff @(posedge clk) begin
        if (en) begin
            s0_x_norm  <= {1'b0, 8'd127, a[14:0]};
            s0_r0_norm <= {1'b0, 8'd126, fp24_rcp_seed_lut(a[14:7])};
            s0_sign    <= a[23];
            s0_ea      <= a[22:15];
            s0_pow2    <= (a[14:0] == 15'd0);
            s0_is_zero <= (a[22:15] == 8'd0);
            s0_is_inf  <= (a[22:15] == 8'hff);
        end
    end

    // Delay sideband metadata across stages 1..9 (9 stages)
    logic [23:0] r0_d [0:6]; // needed at stage 7 output -> stage 8 mul
    logic        sgn_d [0:8];
    logic [7:0]  ea_d  [0:8];
    logic        p2_d  [0:8];
    logic        z_d   [0:8];
    logic        inf_d [0:8];

    always_ff @(posedge clk) begin
        if (en) begin
            r0_d[0]  <= s0_r0_norm;
            sgn_d[0] <= s0_sign;
            ea_d[0]  <= s0_ea;
            p2_d[0]  <= s0_pow2;
            z_d[0]   <= s0_is_zero;
            inf_d[0] <= s0_is_inf;
            for (int k = 1; k < 7; k++) r0_d[k]  <= r0_d[k-1];
            for (int k = 1; k < 9; k++) begin
                sgn_d[k] <= sgn_d[k-1];
                ea_d[k]  <= ea_d[k-1];
                p2_d[k]  <= p2_d[k-1];
                z_d[k]   <= z_d[k-1];
                inf_d[k] <= inf_d[k-1];
            end
        end
    end

    logic [23:0] xr;
    nr_fp24_mul u_mul_xr (.clk(clk), .en(en), .a(s0_x_norm), .b(s0_r0_norm), .y(xr));

    logic [23:0] two_minus_xr;
    nr_fp24_add u_sub_2 (.clk(clk), .en(en), .a(FP24_TWO), .b(fp24_neg(xr)), .y(two_minus_xr));

    logic [23:0] r1_norm;
    nr_fp24_mul u_mul_r1 (.clk(clk), .en(en), .a(r0_d[6]), .b(two_minus_xr), .y(r1_norm));

    // Stage 10: final exponent adjust
    always_ff @(posedge clk) begin
        if (en) begin
            if (z_d[8]) begin
                y <= {sgn_d[8], 8'hff, 15'd0};
            end else if (inf_d[8]) begin
                y <= FP24_ZERO;
            end else if (p2_d[8]) begin
                logic signed [9:0] ep;
                ep = 10'sd254 - $signed({2'b00, ea_d[8]});
                if (ep <= 10'sd0)        y <= FP24_ZERO;
                else if (ep >= 10'sd255) y <= {sgn_d[8], 8'hff, 15'd0};
                else                     y <= {sgn_d[8], ep[7:0], 15'd0};
            end else begin
                logic signed [9:0] er;
                er = $signed({2'b00, r1_norm[22:15]}) - ($signed({2'b00, ea_d[8]}) - 10'sd127);
                if (er <= 10'sd0)        y <= FP24_ZERO;
                else if (er >= 10'sd255) y <= {sgn_d[8], 8'hff, 15'd0};
                else                     y <= {sgn_d[8], er[7:0], r1_norm[14:0]};
            end
        end
    end
endmodule
