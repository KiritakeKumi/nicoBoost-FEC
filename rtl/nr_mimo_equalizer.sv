// SPDX-License-Identifier: GPL-3.0-only
// nicoBoost-FEC Phase 5B-1 — Hardened-DSP MIMO Equalizer (1-Layer MRC/ZF & 2-Layer LMMSE)
// Clean-room portable SystemVerilog (Vivado XSim + Quartus Prime Pro 26.3, 0 vendor IP).
// 100% bit-exact to software/nr_phy_phase5.py::equalize_mimo_fp24.
// Supports:
//   - 1-Layer: 1x1, 1x2, 1x4 MRC/ZF @ 1 RE/cycle (250 MRE/s @ 250 MHz)
//   - 2-Layer: 2x2, 2x4 analytical LMMSE @ 1 RE/2 cycles -> 250M layer-symbols/s
//     emitting sequential [layer 0, layer 1] beats directly into nr_qam_demapper.
// Pipelined for 5-cycle nr_fp24_add & 11-cycle nr_fp24_rcp (250 MHz Arria 10 STA clean).
// Total DSPs: 55 Arria 10 18x18 DSP blocks (~3.6% of device).
`timescale 1ns/1ps

module nr_mimo_equalizer (
    input  logic                clk,
    input  logic                rst,
    input  logic                start,

    // Configuration (latched on start && !busy)
    input  logic [19:0]         nof_re,
    input  logic [1:0]          nof_layers,     // 1 or 2
    input  logic [2:0]          nof_ports,      // 1, 2, or 4 (2 or 4 when nof_layers==2)
    input  logic [23:0]         tx_scaling_fp24,
    input  logic [23:0]         nvar0_fp24,
    input  logic [23:0]         nvar1_fp24,
    input  logic [23:0]         nvar2_fp24,
    input  logic [23:0]         nvar3_fp24,

    // Input per-RE stream (4 Rx ports cbf16_t; unused ports tied 0)
    input  logic                in_valid,
    output logic                in_ready,
    input  logic [0:3][15:0]    in_y_re,
    input  logic [0:3][15:0]    in_y_im,
    input  logic [0:3][15:0]    in_h0_re,
    input  logic [0:3][15:0]    in_h0_im,
    input  logic [0:3][15:0]    in_h1_re,
    input  logic [0:3][15:0]    in_h1_im,
    input  logic                in_last,

    // Output per-layer-RE stream (FP24 symbol + post-EQ noise variance)
    output logic                out_valid,
    input  logic                out_ready,
    output logic [23:0]         out_re_fp24,
    output logic [23:0]         out_im_fp24,
    output logic [23:0]         out_nvar_fp24,
    output logic                out_last,

    // Hardware post-EQ SINR telemetry (valid when done pulses)
    output logic [31:0]         sinr_nvar_sum_fp32,
    output logic [31:0]         sinr_valid_cnt,

    // Status
    output logic                busy,
    output logic                done,
    output logic                error
);
    import nr_fp24_pkg::*;

    function automatic logic [23:0] fp24_max(input logic [23:0] a, input logic [23:0] b);
        logic sa, sb;
        sa = a[23];
        sb = b[23];
        if (fp24_is_zero(a) && fp24_is_zero(b)) return FP24_ZERO;
        if (sa != sb) return sa ? b : a;
        if (!sa)      return (a[22:0] >= b[22:0]) ? a : b;
        else          return (a[22:0] <= b[22:0]) ? a : b;
    endfunction

    typedef enum logic [1:0] {
        ST_IDLE        = 2'd0,
        ST_RUN         = 2'd1,
        ST_DRAIN_FLUSH = 2'd2,
        ST_DRAIN_MERGE = 2'd3
    } state_t;

    state_t      state;
    logic [19:0] cfg_nof_re;
    logic        cfg_2l;
    logic [2:0]  cfg_nof_ports;
    logic [23:0] cfg_tx_scaling;
    logic [23:0] cfg_nvar [0:3];
    logic [23:0] cfg_nv_max;

    logic [19:0] in_cnt;
    logic        in_last_seen_q;

    // 2-layer phase-1 hold buffer (guarantees phase 0 and phase 1 are strictly consecutive pipe_en cycles)
    logic        hold_valid;
    logic        hold_last;
    logic [23:0] hold_yr  [0:3];
    logic [23:0] hold_yi  [0:3];
    logic [23:0] hold_h0r [0:3];
    logic [23:0] hold_h0i [0:3];
    logic [23:0] hold_h1r [0:3];
    logic [23:0] hold_h1i [0:3];

    logic        pipe_en;
    logic        in_fire;
    logic        out_fire;

    assign busy     = (state != ST_IDLE);
    assign pipe_en  = (state == ST_RUN) && (!out_valid || out_ready);
    assign in_ready = (state == ST_RUN) && (!hold_valid) && (in_cnt < cfg_nof_re) && pipe_en;
    assign in_fire  = in_valid && in_ready;
    assign out_fire = (state == ST_RUN) && out_valid && out_ready;

    // =========================================================================
    // FRONT-END PIPELINE: Stages 0 .. 49 (mul=2, add=5, rcp=11)
    // =========================================================================
    logic        vld_sr  [0:49];
    logic        ph_sr   [0:49];
    logic        last_sr [0:49];

    // Stage 0 operands
    logic [23:0] fe_hr  [0:3];
    logic [23:0] fe_hi  [0:3];
    logic [23:0] fe_yr  [0:3];
    logic [23:0] fe_yi  [0:3];
    logic [23:0] cx_h0r [0:1];
    logic [23:0] cx_h0i [0:1];
    logic [23:0] cx_h1r [0:1];
    logic [23:0] cx_h1i [0:1];

    // Stage 2 multiplier outputs & Stage 7 adder outputs
    logic [23:0] nsq_s7  [0:3];
    logic [23:0] pr_s7   [0:3];
    logic [23:0] pi_s7   [0:3];
    logic [23:0] c01r_s7 [0:1];
    logic [23:0] c01i_s7 [0:1];

    genvar gp, gk;
    generate
        for (gp = 0; gp < 4; gp++) begin : gen_fe_port
            logic [23:0] hr2, hi2, yhr, yhi, yihr, yrhi;
            nr_fp24_mul u_hr2  (.clk(clk), .en(pipe_en), .a(fe_hr[gp]), .b(fe_hr[gp]), .y(hr2));
            nr_fp24_mul u_hi2  (.clk(clk), .en(pipe_en), .a(fe_hi[gp]), .b(fe_hi[gp]), .y(hi2));
            nr_fp24_mul u_yhr  (.clk(clk), .en(pipe_en), .a(fe_yr[gp]), .b(fe_hr[gp]), .y(yhr));
            nr_fp24_mul u_yhi  (.clk(clk), .en(pipe_en), .a(fe_yi[gp]), .b(fe_hi[gp]), .y(yhi));
            nr_fp24_mul u_yihr (.clk(clk), .en(pipe_en), .a(fe_yi[gp]), .b(fe_hr[gp]), .y(yihr));
            nr_fp24_mul u_yrhi (.clk(clk), .en(pipe_en), .a(fe_yr[gp]), .b(fe_hi[gp]), .y(yrhi));

            nr_fp24_add u_nsq  (.clk(clk), .en(pipe_en), .a(hr2),  .b(hi2),            .y(nsq_s7[gp]));
            nr_fp24_add u_pr   (.clk(clk), .en(pipe_en), .a(yhr),  .b(yhi),            .y(pr_s7[gp]));
            nr_fp24_add u_pi   (.clk(clk), .en(pipe_en), .a(yihr), .b(fp24_neg(yrhi)), .y(pi_s7[gp]));
        end

        for (gk = 0; gk < 2; gk++) begin : gen_fe_cross
            logic [23:0] cr1, cr2, ci1, ci2;
            nr_fp24_mul u_cr1 (.clk(clk), .en(pipe_en), .a(cx_h0r[gk]), .b(cx_h1r[gk]), .y(cr1));
            nr_fp24_mul u_cr2 (.clk(clk), .en(pipe_en), .a(cx_h0i[gk]), .b(cx_h1i[gk]), .y(cr2));
            nr_fp24_mul u_ci1 (.clk(clk), .en(pipe_en), .a(cx_h0r[gk]), .b(cx_h1i[gk]), .y(ci1));
            nr_fp24_mul u_ci2 (.clk(clk), .en(pipe_en), .a(cx_h0i[gk]), .b(cx_h1r[gk]), .y(ci2));

            nr_fp24_add u_c01r (.clk(clk), .en(pipe_en), .a(cr1), .b(cr2),           .y(c01r_s7[gk]));
            nr_fp24_add u_c01i (.clk(clk), .en(pipe_en), .a(ci1), .b(fp24_neg(ci2)), .y(c01i_s7[gk]));
        end
    endgenerate

    // Stage 8: 1-layer per-port validity mask & Stage 8..10 nvar_term multiply
    logic [23:0] nsq_s8  [0:3];
    logic [23:0] pr_s8   [0:3];
    logic [23:0] pi_s8   [0:3];
    logic [23:0] c01r_s8 [0:1];
    logic [23:0] c01i_s8 [0:1];

    logic [23:0] nvt_s10 [0:3];
    generate
        for (gp = 0; gp < 4; gp++) begin : gen_nvt_mul
            nr_fp24_mul u_nvt (.clk(clk), .en(pipe_en), .a(nsq_s8[gp]), .b(cfg_nvar[gp]), .y(nvt_s10[gp]));
        end
    endgenerate

    // Align nsq/pr/pi/c01 from S8 -> S10 (2 cycles)
    logic [23:0] nsq_s9  [0:3], nsq_s10  [0:3];
    logic [23:0] pr_s9   [0:3], pr_s10   [0:3];
    logic [23:0] pi_s9   [0:3], pi_s10   [0:3];
    logic [23:0] c01r_s9 [0:1], c01r_s10 [0:1];
    logic [23:0] c01i_s9 [0:1], c01i_s10 [0:1];

    // Delay port 2 terms S10 -> S15 (5 cyc), port 3 terms S10 -> S20 (10 cyc)
    logic [23:0] nsq2_d [0:4], nvt2_d [0:4], pr2_d [0:4], pi2_d [0:4];
    logic [23:0] nsq3_d [0:9], nvt3_d [0:9], pr3_d [0:9], pi3_d [0:9];
    // Delay c01[0] (port 2 on ph1) S10 -> S14 (4 cyc); c01[1] (port 3 on ph1) S10 -> S19 (9 cyc)
    logic [23:0] c01r0_d [0:3], c01i0_d [0:3];
    logic [23:0] c01r1_d [0:8], c01i1_d [0:8];

    // Stages 10..25: 4-port left-associative reduction (((p0 + p1) + p2) + p3)
    logic [23:0] g_s15, nv_s15, zr_s15, zi_s15, c01r_s15, c01i_s15;
    logic [23:0] g_s20, nv_s20, zr_s20, zi_s20, c01r_s20, c01i_s20;
    logic [23:0] g_s25, nv_s25, zr_s25, zi_s25, g01r_s25, g01i_s25;

    nr_fp24_add u_g01   (.clk(clk), .en(pipe_en), .a(nsq_s10[0]),  .b(nsq_s10[1]),  .y(g_s15));
    nr_fp24_add u_nv01  (.clk(clk), .en(pipe_en), .a(nvt_s10[0]),  .b(nvt_s10[1]),  .y(nv_s15));
    nr_fp24_add u_zr01  (.clk(clk), .en(pipe_en), .a(pr_s10[0]),   .b(pr_s10[1]),   .y(zr_s15));
    nr_fp24_add u_zi01  (.clk(clk), .en(pipe_en), .a(pi_s10[0]),   .b(pi_s10[1]),   .y(zi_s15));
    nr_fp24_add u_cr01  (.clk(clk), .en(pipe_en), .a(c01r_s10[0]), .b(c01r_s10[1]), .y(c01r_s15));
    nr_fp24_add u_ci01  (.clk(clk), .en(pipe_en), .a(c01i_s10[0]), .b(c01i_s10[1]), .y(c01i_s15));

    nr_fp24_add u_g012  (.clk(clk), .en(pipe_en), .a(g_s15),    .b(nsq2_d[4]),  .y(g_s20));
    nr_fp24_add u_nv012 (.clk(clk), .en(pipe_en), .a(nv_s15),   .b(nvt2_d[4]),  .y(nv_s20));
    nr_fp24_add u_zr012 (.clk(clk), .en(pipe_en), .a(zr_s15),   .b(pr2_d[4]),   .y(zr_s20));
    nr_fp24_add u_zi012 (.clk(clk), .en(pipe_en), .a(zi_s15),   .b(pi2_d[4]),   .y(zi_s20));
    nr_fp24_add u_cr012 (.clk(clk), .en(pipe_en), .a(c01r_s15), .b(c01r0_d[3]), .y(c01r_s20));
    nr_fp24_add u_ci012 (.clk(clk), .en(pipe_en), .a(c01i_s15), .b(c01i0_d[3]), .y(c01i_s20));

    nr_fp24_add u_g0123  (.clk(clk), .en(pipe_en), .a(g_s20),    .b(nsq3_d[9]),  .y(g_s25));
    nr_fp24_add u_nv0123 (.clk(clk), .en(pipe_en), .a(nv_s20),   .b(nvt3_d[9]),  .y(nv_s25));
    nr_fp24_add u_zr0123 (.clk(clk), .en(pipe_en), .a(zr_s20),   .b(pr3_d[9]),   .y(zr_s25));
    nr_fp24_add u_zi0123 (.clk(clk), .en(pipe_en), .a(zi_s20),   .b(pi3_d[9]),   .y(zi_s25));
    nr_fp24_add u_cr0123 (.clk(clk), .en(pipe_en), .a(c01r_s20), .b(c01r1_d[8]), .y(g01r_s25));
    nr_fp24_add u_ci0123 (.clk(clk), .en(pipe_en), .a(c01i_s20), .b(c01i1_d[8]), .y(g01i_s25));

    // =========================================================================
    // MID-PIPELINE: Stages 25 .. 49 (Regularization, Det / d_pinv, Reciprocal #1)
    // =========================================================================
    logic [23:0] gn_s30;
    nr_fp24_add u_reg_g (.clk(clk), .en(pipe_en), .a(g_s25), .b(cfg_nv_max), .y(gn_s30));

    logic [23:0] g01r2_s27, g01i2_s27, g01sq_s32, g01sq_s33;
    nr_fp24_mul u_g01r2 (.clk(clk), .en(pipe_en), .a(g01r_s25),  .b(g01r_s25),  .y(g01r2_s27));
    nr_fp24_mul u_g01i2 (.clk(clk), .en(pipe_en), .a(g01i_s25),  .b(g01i_s25),  .y(g01i2_s27));
    nr_fp24_add u_g01sq (.clk(clk), .en(pipe_en), .a(g01r2_s27), .b(g01i2_s27), .y(g01sq_s32));

    // Delay lines from S25 / S30 to S50
    // g_d[0]=S26 .. g_d[12]=S38 (S30=[4] for 1L d_pinv, S37=[11] & S38=[12] for 2L valid)
    logic [23:0] g_d    [0:12];
    // gn_d[0]=S31 .. gn_d[19]=S50 (S31=[0] for g00_n*g11_n, S48=[17]/S50=[19] for solver)
    logic [23:0] gn_d   [0:19];
    // nv_d[0]=S26 .. nv_d[22]=S48 (S37=[11] for 1L valid check, S48=[22] for solver)
    logic [23:0] nv_d   [0:22];
    // zr_d/zi_d/g01r_d/g01i_d[0]=S26 .. [24]=S50 (S48=[22]/S49=[23]/S50=[24] for solver)
    logic [23:0] zr_d   [0:24];
    logic [23:0] zi_d   [0:24];
    logic [23:0] g01r_d [0:24];
    logic [23:0] g01i_d [0:24];

    // Stage 30 -> 32: shared diag product (2L: g00_n * g11_n; 1L: tx_scaling * ch_mod_sq)
    logic [23:0] prod_s32;
    nr_fp24_mul u_diag_mul (
        .clk(clk),
        .en (pipe_en),
        .a  (cfg_2l ? gn_d[0] : cfg_tx_scaling),
        .b  (cfg_2l ? gn_s30  : g_d[4]),
        .y  (prod_s32)
    );

    // Stage 32 -> 37: determinant det = g00_n*g11_n - g01_sq
    logic [23:0] det_s37;
    nr_fp24_add u_det_sub (.clk(clk), .en(pipe_en), .a(prod_s32), .b(fp24_neg(g01sq_s33)), .y(det_s37));

    // Delay prod_s32 (1L d_pinv) S32 -> S37 (5 cycles: [4]=S37)
    logic [23:0] dpinv_d [0:4];

    // Stage 37 -> 48: Reciprocal #1 (11 cycles; 2L: 1/det, 1L: 1/d_pinv)
    logic [23:0] rcp1_s48;
    logic [23:0] rcp1_s49;
    nr_fp24_rcp u_rcp1 (
        .clk(clk),
        .en (pipe_en),
        .a  (cfg_2l ? det_s37 : dpinv_d[4]),
        .y  (rcp1_s48)
    );

    // Validity check at S37, delayed S38..S49 (ok_sr[10]=S48, ok_sr[11]=S49)
    logic        ok_s37;
    logic [11:0] ok_sr;

    always_comb begin
        if (cfg_2l) begin
            ok_s37 = (!fp24_is_zero(g_d[12])) && (!fp24_is_zero(g_d[11])) &&
                     (!fp24_is_zero(cfg_nv_max)) &&
                     (!fp24_is_zero(det_s37)) && (!fp24_is_inf(det_s37)) && (!det_s37[23]);
        end else begin
            ok_s37 = (!fp24_is_zero(dpinv_d[4])) && (!fp24_is_inf(dpinv_d[4])) &&
                     (!fp24_is_zero(nv_d[11]));
        end
    end

    // =========================================================================
    // BACK-END UNIFIED SOLVER: Stages B0 .. B29
    // =========================================================================
    logic        b0_vld;
    logic        b0_last;
    logic        b0_ok;
    logic [23:0] b0_ar, b0_ai, b0_br, b0_bi;
    logic [23:0] b0_dg, b0_dzr, b0_dzi, b0_invd, b0_nv1;

    logic        launch_1l, launch_l0, launch_l1;
    assign launch_1l = (!cfg_2l) && vld_sr[48];
    assign launch_l0 = ( cfg_2l) && vld_sr[48] && ph_sr[48];
    assign launch_l1 = ( cfg_2l) && vld_sr[49] && ph_sr[49];

    // B0 -> B2: 7 multipliers
    logic [23:0] m_arbr_b2, m_aibi_b2, m_arbi_b2, m_aibr_b2;
    logic [23:0] gz_r_b2, gz_i_b2, ginv_b2;

    nr_fp24_mul u_b_arbr (.clk(clk), .en(pipe_en), .a(b0_ar),  .b(b0_br),   .y(m_arbr_b2));
    nr_fp24_mul u_b_aibi (.clk(clk), .en(pipe_en), .a(b0_ai),  .b(b0_bi),   .y(m_aibi_b2));
    nr_fp24_mul u_b_arbi (.clk(clk), .en(pipe_en), .a(b0_ar),  .b(b0_bi),   .y(m_arbi_b2));
    nr_fp24_mul u_b_aibr (.clk(clk), .en(pipe_en), .a(b0_ai),  .b(b0_br),   .y(m_aibr_b2));
    nr_fp24_mul u_b_gzr  (.clk(clk), .en(pipe_en), .a(b0_dg),  .b(b0_dzr),  .y(gz_r_b2));
    nr_fp24_mul u_b_gzi  (.clk(clk), .en(pipe_en), .a(b0_dg),  .b(b0_dzi),  .y(gz_i_b2));
    nr_fp24_mul u_b_ginv (.clk(clk), .en(pipe_en), .a(b0_dg),  .b(b0_invd), .y(ginv_b2));

    // Delay b0_nv1 to B2 (2 cyc: b_nv1_d[1] = B2)
    logic [23:0] b_nv1_d [0:1];
    // Delay b0_invd to B23 (23 cyc: b_invd_d[11] = B12, b_invd_d[22] = B23)
    logic [23:0] b_invd_d [0:22];
    // Delay b0_dzr, b0_dzi to B23 (23 cyc: [22] = B23) for 1L final scaling
    logic [23:0] b_dzr_d [0:22];
    logic [23:0] b_dzi_d [0:22];

    // B2 -> B4: nv_ginv = (2L ? nv_max : nvar_acc) * ginv_b2; delay 3 cyc to B7 ([2]=B7)
    logic [23:0] nv_ginv_b4;
    logic [23:0] nv_ginv_d [0:2];
    nr_fp24_mul u_b_nvg (
        .clk(clk),
        .en (pipe_en),
        .a  (cfg_2l ? cfg_nv_max : b_nv1_d[1]),
        .b  (ginv_b2),
        .y  (nv_ginv_b4)
    );

    // B2 -> B7: t = a * b (5 cyc add)
    logic [23:0] tr_b7, ti_b7;
    nr_fp24_add u_b_tr (.clk(clk), .en(pipe_en), .a(m_arbr_b2), .b(fp24_neg(m_aibi_b2)), .y(tr_b7));
    nr_fp24_add u_b_ti (.clk(clk), .en(pipe_en), .a(m_arbi_b2), .b(m_aibr_b2),           .y(ti_b7));

    // Delay gz_r/gz_i B2 -> B7 (5 cyc: [4] = B7)
    logic [23:0] gzr_d [0:4];
    logic [23:0] gzi_d [0:4];

    // B7 -> B12: num = gz - t, c_l = 1.0 - nv_ginv (5 cyc add)
    logic [23:0] num_r_b12, num_i_b12, cl_b12;
    nr_fp24_add u_b_numr (.clk(clk), .en(pipe_en), .a(gzr_d[4]), .b(fp24_neg(tr_b7)),        .y(num_r_b12));
    nr_fp24_add u_b_numi (.clk(clk), .en(pipe_en), .a(gzi_d[4]), .b(fp24_neg(ti_b7)),        .y(num_i_b12));
    nr_fp24_add u_b_cl   (.clk(clk), .en(pipe_en), .a(FP24_ONE), .b(fp24_neg(nv_ginv_d[2])), .y(cl_b12));

    // B12 -> B14: w = inv_det * num
    logic [23:0] w_r_b14, w_i_b14;
    nr_fp24_mul u_b_wr (.clk(clk), .en(pipe_en), .a(b_invd_d[11]), .b(num_r_b12), .y(w_r_b14));
    nr_fp24_mul u_b_wi (.clk(clk), .en(pipe_en), .a(b_invd_d[11]), .b(num_i_b12), .y(w_i_b14));

    // B12 -> B23: Reciprocal #2 cr = 1 / c_l (11 cycles)
    logic [23:0] cr_b23;
    nr_fp24_rcp u_rcp2 (.clk(clk), .en(pipe_en), .a(cl_b12), .y(cr_b23));

    // Delay w_r, w_i B14 -> B23 (9 cyc: [8] = B23)
    logic [23:0] wr_d [0:8];
    logic [23:0] wi_d [0:8];

    // Delay nv_ginv_d[2] (1L nv_out at B7) B7 -> B28 (21 cyc: [20] = B28)
    logic [23:0] nv1_d [0:20];

    // Delay c_ok B12 -> B28 (16 cyc: cok_sr[0]=B13 .. cok_sr[15]=B28)
    logic [15:0] cok_sr;
    logic        c_ok_b12;
    assign c_ok_b12 = (!fp24_is_zero(cl_b12)) && (!cl_b12[23]);

    // Delay b0_vld/last/ok B0 -> B28 (28 cyc: [0]=B1 .. [27]=B28)
    logic [27:0] bv_sr, bl_sr, bok_sr;

    // B23 -> B25 (delayed 3 cyc to B28): final symbol scaling; B23 -> B28: nv_2l = cr - 1.0
    logic [23:0] eq_r_b25, eq_i_b25, nv2_b28;
    logic [23:0] eq_r_d [0:2], eq_i_d [0:2];
    nr_fp24_mul u_eq_r (
        .clk(clk),
        .en (pipe_en),
        .a  (cfg_2l ? wr_d[8] : b_dzr_d[22]),
        .b  (cfg_2l ? cr_b23  : b_invd_d[22]),
        .y  (eq_r_b25)
    );
    nr_fp24_mul u_eq_i (
        .clk(clk),
        .en (pipe_en),
        .a  (cfg_2l ? wi_d[8] : b_dzi_d[22]),
        .b  (cfg_2l ? cr_b23  : b_invd_d[22]),
        .y  (eq_i_b25)
    );
    nr_fp24_add u_nv2 (.clk(clk), .en(pipe_en), .a(cr_b23), .b(fp24_neg(FP24_ONE)), .y(nv2_b28));

    // =========================================================================
    // POST-EQ SINR TELEMETRY ACCUMULATOR (5-way FP24 adder for 5-cyc add, 0 DSPs)
    // =========================================================================
    logic        sacc_en;
    logic [23:0] sacc_a, sacc_b, sacc_y;
    logic [4:0]  sp_v;
    logic [23:0] partial [0:4];
    logic [4:0]  drain_step;

    always_comb begin
        sacc_en = 1'b0;
        sacc_a  = FP24_ZERO;
        sacc_b  = FP24_ZERO;
        case (state)
            ST_RUN: begin
                sacc_en = out_fire;
                sacc_a  = sp_v[4] ? sacc_y : FP24_ZERO;
                sacc_b  = (!fp24_is_inf(out_nvar_fp24)) ? out_nvar_fp24 : FP24_ZERO;
            end
            ST_DRAIN_FLUSH: begin
                sacc_en = 1'b1;
                sacc_a  = FP24_ZERO;
                sacc_b  = FP24_ZERO;
            end
            ST_DRAIN_MERGE: begin
                sacc_en = 1'b1;
                if (drain_step == 5'd0) begin
                    sacc_a = partial[0];
                    sacc_b = partial[1];
                end else if (drain_step == 5'd5) begin
                    sacc_a = sacc_y;
                    sacc_b = partial[2];
                end else if (drain_step == 5'd10) begin
                    sacc_a = sacc_y;
                    sacc_b = partial[3];
                end else if (drain_step == 5'd15) begin
                    sacc_a = sacc_y;
                    sacc_b = partial[4];
                end
            end
            default: ;
        endcase
    end

    nr_fp24_add u_sinr_acc (.clk(clk), .en(sacc_en), .a(sacc_a), .b(sacc_b), .y(sacc_y));

    // =========================================================================
    // DATAPATH SHIFT REGISTERS (no sync reset for Arria 10 timing)
    // =========================================================================
    always_ff @(posedge clk) begin
        if (pipe_en) begin
            // Stage 8: 1-layer per-port validity masking
            for (int p = 0; p < 4; p++) begin
                logic p_ok;
                if (cfg_2l) begin
                    p_ok = (p < int'(cfg_nof_ports));
                end else begin
                    p_ok = (p < int'(cfg_nof_ports)) &&
                           (!fp24_is_zero(nsq_s7[p])) &&
                           (!fp24_is_inf(nsq_s7[p])) &&
                           (!fp24_is_zero(cfg_nvar[p]));
                end
                nsq_s8[p] <= p_ok ? nsq_s7[p] : FP24_ZERO;
                pr_s8[p]  <= p_ok ? pr_s7[p]  : FP24_ZERO;
                pi_s8[p]  <= p_ok ? pi_s7[p]  : FP24_ZERO;
            end
            for (int k = 0; k < 2; k++) begin
                c01r_s8[k] <= c01r_s7[k];
                c01i_s8[k] <= c01i_s7[k];
            end

            // S8 -> S9 -> S10
            for (int p = 0; p < 4; p++) begin
                nsq_s9[p] <= nsq_s8[p]; nsq_s10[p] <= nsq_s9[p];
                pr_s9[p]  <= pr_s8[p];  pr_s10[p]  <= pr_s9[p];
                pi_s9[p]  <= pi_s8[p];  pi_s10[p]  <= pi_s9[p];
            end
            for (int k = 0; k < 2; k++) begin
                c01r_s9[k] <= c01r_s8[k]; c01r_s10[k] <= c01r_s9[k];
                c01i_s9[k] <= c01i_s8[k]; c01i_s10[k] <= c01i_s9[k];
            end

            // Reduction sideband delays
            nsq2_d[0] <= nsq_s10[2]; nvt2_d[0] <= nvt_s10[2]; pr2_d[0] <= pr_s10[2]; pi2_d[0] <= pi_s10[2];
            for (int i = 1; i < 5; i++) begin
                nsq2_d[i] <= nsq2_d[i-1]; nvt2_d[i] <= nvt2_d[i-1];
                pr2_d[i]  <= pr2_d[i-1];  pi2_d[i]  <= pi2_d[i-1];
            end

            nsq3_d[0] <= nsq_s10[3]; nvt3_d[0] <= nvt_s10[3]; pr3_d[0] <= pr_s10[3]; pi3_d[0] <= pi_s10[3];
            for (int i = 1; i < 10; i++) begin
                nsq3_d[i] <= nsq3_d[i-1]; nvt3_d[i] <= nvt3_d[i-1];
                pr3_d[i]  <= pr3_d[i-1];  pi3_d[i]  <= pi3_d[i-1];
            end

            c01r0_d[0] <= c01r_s10[0]; c01i0_d[0] <= c01i_s10[0];
            for (int i = 1; i < 4; i++) begin
                c01r0_d[i] <= c01r0_d[i-1];
                c01i0_d[i] <= c01i0_d[i-1];
            end

            c01r1_d[0] <= c01r_s10[1]; c01i1_d[0] <= c01i_s10[1];
            for (int i = 1; i < 9; i++) begin
                c01r1_d[i] <= c01r1_d[i-1];
                c01i1_d[i] <= c01i1_d[i-1];
            end

            // Mid-pipeline delays
            g01sq_s33  <= g01sq_s32;
            dpinv_d[0] <= prod_s32;
            for (int i = 1; i < 5; i++) dpinv_d[i] <= dpinv_d[i-1];

            rcp1_s49 <= rcp1_s48;
            ok_sr    <= {ok_sr[10:0], ok_s37};

            g_d[0] <= g_s25;
            for (int i = 1; i < 13; i++) g_d[i] <= g_d[i-1];

            gn_d[0] <= gn_s30;
            for (int i = 1; i < 20; i++) gn_d[i] <= gn_d[i-1];

            nv_d[0] <= nv_s25;
            for (int i = 1; i < 23; i++) nv_d[i] <= nv_d[i-1];

            zr_d[0] <= zr_s25; zi_d[0] <= zi_s25;
            g01r_d[0] <= g01r_s25; g01i_d[0] <= g01i_s25;
            for (int i = 1; i < 25; i++) begin
                zr_d[i]   <= zr_d[i-1];
                zi_d[i]   <= zi_d[i-1];
                g01r_d[i] <= g01r_d[i-1];
                g01i_d[i] <= g01i_d[i-1];
            end

            // Back-end solver B0 operand capture
            if (launch_1l) begin
                b0_ok   <= ok_sr[10];
                b0_ar   <= FP24_ZERO;
                b0_ai   <= FP24_ZERO;
                b0_br   <= FP24_ZERO;
                b0_bi   <= FP24_ZERO;
                b0_dg   <= rcp1_s48;
                b0_dzr  <= zr_d[22];
                b0_dzi  <= zi_d[22];
                b0_invd <= rcp1_s48;
                b0_nv1  <= nv_d[22];
            end else if (launch_l0) begin
                b0_ok   <= ok_sr[10];
                b0_ar   <= g01r_d[23];
                b0_ai   <= g01i_d[23];
                b0_br   <= zr_d[22];
                b0_bi   <= zi_d[22];
                b0_dg   <= gn_d[17];
                b0_dzr  <= zr_d[23];
                b0_dzi  <= zi_d[23];
                b0_invd <= rcp1_s48;
                b0_nv1  <= FP24_ZERO;
            end else if (launch_l1) begin
                b0_ok   <= ok_sr[11];
                b0_ar   <= g01r_d[24];
                b0_ai   <= fp24_neg(g01i_d[24]);
                b0_br   <= zr_d[24];
                b0_bi   <= zi_d[24];
                b0_dg   <= gn_d[19];
                b0_dzr  <= zr_d[23];
                b0_dzi  <= zi_d[23];
                b0_invd <= rcp1_s49;
                b0_nv1  <= FP24_ZERO;
            end

            // Back-end delays
            b_nv1_d[0] <= b0_nv1; b_nv1_d[1] <= b_nv1_d[0];
            b_invd_d[0] <= b0_invd;
            b_dzr_d[0]  <= b0_dzr;
            b_dzi_d[0]  <= b0_dzi;
            for (int i = 1; i < 23; i++) begin
                b_invd_d[i] <= b_invd_d[i-1];
                b_dzr_d[i]  <= b_dzr_d[i-1];
                b_dzi_d[i]  <= b_dzi_d[i-1];
            end

            nv_ginv_d[0] <= nv_ginv_b4;
            nv_ginv_d[1] <= nv_ginv_d[0];
            nv_ginv_d[2] <= nv_ginv_d[1];

            gzr_d[0] <= gz_r_b2; gzi_d[0] <= gz_i_b2;
            for (int i = 1; i < 5; i++) begin
                gzr_d[i] <= gzr_d[i-1];
                gzi_d[i] <= gzi_d[i-1];
            end

            wr_d[0] <= w_r_b14; wi_d[0] <= w_i_b14;
            for (int i = 1; i < 9; i++) begin
                wr_d[i] <= wr_d[i-1];
                wi_d[i] <= wi_d[i-1];
            end

            nv1_d[0] <= nv_ginv_d[2];
            for (int i = 1; i < 21; i++) nv1_d[i] <= nv1_d[i-1];

            cok_sr <= {cok_sr[14:0], c_ok_b12};
            bok_sr <= {bok_sr[26:0], b0_ok};

            eq_r_d[0] <= eq_r_b25; eq_i_d[0] <= eq_i_b25;
            eq_r_d[1] <= eq_r_d[0]; eq_i_d[1] <= eq_i_d[0];
            eq_r_d[2] <= eq_r_d[1]; eq_i_d[2] <= eq_i_d[1];
        end
    end

    // =========================================================================
    // CONTROL FSM, INPUT CAPTURE, VALID TRACKING, OUTPUT & SINR TELEMETRY
    // =========================================================================
    always_ff @(posedge clk) begin
        if (rst) begin
            state              <= ST_IDLE;
            done               <= 1'b0;
            error              <= 1'b0;
            cfg_nof_re         <= 20'd0;
            cfg_2l             <= 1'b0;
            cfg_nof_ports      <= 3'd0;
            cfg_tx_scaling     <= FP24_ONE;
            cfg_nv_max         <= FP24_ZERO;
            in_cnt             <= 20'd0;
            in_last_seen_q     <= 1'b0;
            hold_valid         <= 1'b0;
            hold_last          <= 1'b0;
            for (int i = 0; i < 50; i++) begin
                vld_sr[i]  <= 1'b0;
                ph_sr[i]   <= 1'b0;
                last_sr[i] <= 1'b0;
            end
            b0_vld             <= 1'b0;
            b0_last            <= 1'b0;
            bv_sr              <= 28'd0;
            bl_sr              <= 28'd0;
            out_valid          <= 1'b0;
            out_last           <= 1'b0;
            out_re_fp24        <= FP24_ZERO;
            out_im_fp24        <= FP24_ZERO;
            out_nvar_fp24      <= FP24_POS_INF;
            sp_v               <= 5'd0;
            drain_step         <= 5'd0;
            sinr_nvar_sum_fp32 <= 32'd0;
            sinr_valid_cnt     <= 32'd0;
        end else begin
            done <= 1'b0;

            case (state)
                ST_IDLE: begin
                    out_valid <= 1'b0;
                    out_last  <= 1'b0;
                    if (start) begin
                        logic cfg_ok;
                        error  <= 1'b0;
                        cfg_ok = (nof_re != 20'd0) &&
                                 (((nof_layers == 2'd1) && ((nof_ports == 3'd1) || (nof_ports == 3'd2) || (nof_ports == 3'd4))) ||
                                  ((nof_layers == 2'd2) && ((nof_ports == 3'd2) || (nof_ports == 3'd4))));
                        if (!cfg_ok) begin
                            error <= 1'b1;
                        end else begin
                            cfg_nof_re     <= nof_re;
                            cfg_2l         <= (nof_layers == 2'd2);
                            cfg_nof_ports  <= nof_ports;
                            cfg_tx_scaling <= tx_scaling_fp24;
                            cfg_nvar[0]    <= nvar0_fp24;
                            cfg_nvar[1]    <= nvar1_fp24;
                            cfg_nvar[2]    <= nvar2_fp24;
                            cfg_nvar[3]    <= nvar3_fp24;
                            if (nof_ports == 3'd1) begin
                                cfg_nv_max <= nvar0_fp24;
                            end else if (nof_ports == 3'd2) begin
                                cfg_nv_max <= fp24_max(nvar0_fp24, nvar1_fp24);
                            end else begin
                                cfg_nv_max <= fp24_max(fp24_max(nvar0_fp24, nvar1_fp24),
                                                       fp24_max(nvar2_fp24, nvar3_fp24));
                            end
                            in_cnt             <= 20'd0;
                            in_last_seen_q     <= 1'b0;
                            hold_valid         <= 1'b0;
                            hold_last          <= 1'b0;
                            for (int i = 0; i < 50; i++) begin
                                vld_sr[i]  <= 1'b0;
                                ph_sr[i]   <= 1'b0;
                                last_sr[i] <= 1'b0;
                            end
                            b0_vld             <= 1'b0;
                            b0_last            <= 1'b0;
                            bv_sr              <= 28'd0;
                            bl_sr              <= 28'd0;
                            sp_v               <= 5'd0;
                            for (int k = 0; k < 5; k++) partial[k] <= FP24_ZERO;
                            sinr_nvar_sum_fp32 <= 32'd0;
                            sinr_valid_cnt     <= 32'd0;
                            state              <= ST_RUN;
                        end
                    end
                end

                ST_RUN: begin
                    // Update SINR telemetry accumulator on every accepted output beat
                    if (out_fire) begin
                        sp_v <= {sp_v[3:0], 1'b1};
                        if (!fp24_is_inf(out_nvar_fp24)) begin
                            sinr_valid_cnt <= sinr_valid_cnt + 32'd1;
                        end
                    end

                    if (out_fire && out_last) begin
                        out_valid  <= 1'b0;
                        out_last   <= 1'b0;
                        drain_step <= 5'd0;
                        state      <= ST_DRAIN_FLUSH;
                    end else if (pipe_en) begin
                        // Stage 0 launch
                        if (hold_valid) begin
                            // Phase 1 of 2-layer RE
                            vld_sr[0]  <= 1'b1;
                            ph_sr[0]   <= 1'b1;
                            last_sr[0] <= hold_last;
                            hold_valid <= 1'b0;
                            for (int p = 0; p < 4; p++) begin
                                fe_yr[p] <= hold_yr[p];
                                fe_yi[p] <= hold_yi[p];
                                fe_hr[p] <= hold_h1r[p];
                                fe_hi[p] <= hold_h1i[p];
                            end
                            for (int k = 0; k < 2; k++) begin
                                cx_h0r[k] <= hold_h0r[k + 2];
                                cx_h0i[k] <= hold_h0i[k + 2];
                                cx_h1r[k] <= hold_h1r[k + 2];
                                cx_h1i[k] <= hold_h1i[k + 2];
                            end
                        end else if (in_fire) begin
                            logic is_last_re;
                            is_last_re     = ((in_cnt + 20'd1) == cfg_nof_re);
                            in_cnt         <= in_cnt + 20'd1;
                            in_last_seen_q <= in_last;
                            vld_sr[0]      <= 1'b1;
                            ph_sr[0]       <= 1'b0;
                            last_sr[0]     <= cfg_2l ? 1'b0 : is_last_re;
                            hold_valid     <= cfg_2l;
                            hold_last      <= is_last_re;
                            for (int p = 0; p < 4; p++) begin
                                logic [23:0] yr_f, yi_f, h0r_f, h0i_f, h1r_f, h1i_f;
                                if (p < int'(cfg_nof_ports)) begin
                                    yr_f  = bf16_to_fp24(in_y_re[p]);
                                    yi_f  = bf16_to_fp24(in_y_im[p]);
                                    h0r_f = bf16_to_fp24(in_h0_re[p]);
                                    h0i_f = bf16_to_fp24(in_h0_im[p]);
                                    h1r_f = cfg_2l ? bf16_to_fp24(in_h1_re[p]) : FP24_ZERO;
                                    h1i_f = cfg_2l ? bf16_to_fp24(in_h1_im[p]) : FP24_ZERO;
                                end else begin
                                    yr_f  = FP24_ZERO; yi_f  = FP24_ZERO;
                                    h0r_f = FP24_ZERO; h0i_f = FP24_ZERO;
                                    h1r_f = FP24_ZERO; h1i_f = FP24_ZERO;
                                end
                                fe_yr[p]    <= yr_f;
                                fe_yi[p]    <= yi_f;
                                fe_hr[p]    <= h0r_f;
                                fe_hi[p]    <= h0i_f;
                                hold_yr[p]  <= yr_f;
                                hold_yi[p]  <= yi_f;
                                hold_h0r[p] <= h0r_f;
                                hold_h0i[p] <= h0i_f;
                                hold_h1r[p] <= h1r_f;
                                hold_h1i[p] <= h1i_f;
                                if (p < 2) begin
                                    cx_h0r[p] <= h0r_f;
                                    cx_h0i[p] <= h0i_f;
                                    cx_h1r[p] <= h1r_f;
                                    cx_h1i[p] <= h1i_f;
                                end
                            end
                        end else begin
                            vld_sr[0]  <= 1'b0;
                            ph_sr[0]   <= 1'b0;
                            last_sr[0] <= 1'b0;
                        end

                        // Front-end control shift register
                        for (int i = 1; i < 50; i++) begin
                            vld_sr[i]  <= vld_sr[i-1];
                            ph_sr[i]   <= ph_sr[i-1];
                            last_sr[i] <= last_sr[i-1];
                        end

                        // Back-end solver B0 valid/last
                        b0_vld  <= launch_1l || launch_l0 || launch_l1;
                        b0_last <= launch_1l ? last_sr[48] : (launch_l1 ? last_sr[49] : 1'b0);

                        // Back-end control shift register (B1 .. B28)
                        bv_sr <= {bv_sr[26:0], b0_vld};
                        bl_sr <= {bl_sr[26:0], b0_last};

                        // Output Stage B29
                        out_valid <= bv_sr[27];
                        out_last  <= bl_sr[27];
                        if (cfg_2l) begin
                            if (bok_sr[27] && cok_sr[15]) begin
                                out_re_fp24   <= eq_r_d[2];
                                out_im_fp24   <= eq_i_d[2];
                                out_nvar_fp24 <= nv2_b28;
                            end else begin
                                out_re_fp24   <= FP24_ZERO;
                                out_im_fp24   <= FP24_ZERO;
                                out_nvar_fp24 <= FP24_POS_INF;
                            end
                        end else begin
                            if (bok_sr[27]) begin
                                out_re_fp24   <= eq_r_d[2];
                                out_im_fp24   <= eq_i_d[2];
                                out_nvar_fp24 <= nv1_d[20];
                            end else begin
                                out_re_fp24   <= FP24_ZERO;
                                out_im_fp24   <= FP24_ZERO;
                                out_nvar_fp24 <= FP24_POS_INF;
                            end
                        end
                    end
                end

                ST_DRAIN_FLUSH: begin
                    sp_v <= {sp_v[3:0], 1'b0};
                    partial[drain_step[2:0]] <= sp_v[4] ? sacc_y : FP24_ZERO;
                    if (drain_step == 5'd4) begin
                        drain_step <= 5'd0;
                        state      <= ST_DRAIN_MERGE;
                    end else begin
                        drain_step <= drain_step + 5'd1;
                    end
                end

                ST_DRAIN_MERGE: begin
                    if (drain_step == 5'd20) begin
                        sinr_nvar_sum_fp32 <= fp24_to_fp32(sacc_y);
                        done               <= 1'b1;
                        state              <= ST_IDLE;
                    end else begin
                        drain_step <= drain_step + 5'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
