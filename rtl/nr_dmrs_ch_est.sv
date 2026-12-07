// SPDX-License-Identifier: GPL-3.0-only
// nicoBoost-FEC Phase 5B-2 — TS 38.211 Type 1 DMRS LS Channel Estimator + CDM + Linear Interp + Noise Var
// Clean-room portable SystemVerilog (Vivado XSim + Quartus Prime Pro 26.3, 0 vendor IP).
// 100% bit-exact to software/nr_phy_phase5.py::dmrs_type1_ch_est_fp24 (per Rx port).
// Pipelined for 5-cycle nr_fp24_add & 11-cycle nr_fp24_rcp (250 MHz Arria 10 STA clean).
// Uses nr_gold_prg (#OUT_BITS=2), nr_fp24_ops (10 Arria 10 18x18 DSPs), and M20K-inferred RAMs.
`timescale 1ns/1ps

module nr_dmrs_ch_est (
    input  logic        clk,
    input  logic        rst,
    input  logic        start,

    // Configuration (latched on start && !busy; processes one Rx port per start)
    input  logic [8:0]  nof_prb,         // 1 .. 275 (n_pil = 6*nof_prb, n_sc = 12*nof_prb)
    input  logic [1:0]  nof_layers,      // 1 or 2 (occ_en = (nof_layers == 2))
    input  logic [30:0] c_init,
    input  logic [11:0] pilot_offset,    // Gold bit offset = 2 * pilot_offset
    input  logic [23:0] beta_scale_fp24,

    // Input received DMRS pilot stream (6 * nof_prb cbf16_t pilots for this port)
    input  logic        in_valid,
    output logic        in_ready,
    input  logic [15:0] in_y_re_bf16,
    input  logic [15:0] in_y_im_bf16,
    input  logic        in_last,

    // Output interpolated channel estimates (12 * nof_prb per layer: layer 0, then layer 1 if 2L)
    output logic        out_valid,
    input  logic        out_ready,
    output logic        out_layer,
    output logic [15:0] out_h_re_bf16,
    output logic [15:0] out_h_im_bf16,
    output logic        out_last,

    // Estimated per-port noise variance (valid at done)
    output logic [31:0] noise_var_fp32,

    // Status
    output logic        busy,
    output logic        done,
    output logic        error
);
    import nr_fp24_pkg::*;

    localparam logic [23:0] INV_SQRT2_FP24     = 24'h3f3505; // fp32_to_fp24(1/sqrt(2))
    localparam logic [23:0] NEG_INV_SQRT2_FP24 = 24'hbf3505;

    // Exact conversion of 12-bit unsigned integer (1..4095) -> FP24
    function automatic logic [23:0] u12_to_fp24(input logic [11:0] v);
        logic [3:0]  msb;
        logic [14:0] m;
        if (v == 12'd0) return FP24_ZERO;
        if      (v[11]) msb = 4'd11;
        else if (v[10]) msb = 4'd10;
        else if (v[9])  msb = 4'd9;
        else if (v[8])  msb = 4'd8;
        else if (v[7])  msb = 4'd7;
        else if (v[6])  msb = 4'd6;
        else if (v[5])  msb = 4'd5;
        else if (v[4])  msb = 4'd4;
        else if (v[3])  msb = 4'd3;
        else if (v[2])  msb = 4'd2;
        else if (v[1])  msb = 4'd1;
        else            msb = 4'd0;
        m = ({3'd0, v} << (4'd15 - msb)) & 15'h7fff;
        return {1'b0, (8'd127 + {4'd0, msb}), m};
    endfunction

    typedef enum logic [2:0] {
        ST_IDLE       = 3'd0,
        ST_INIT       = 3'd1,
        ST_INGEST     = 3'd2,
        ST_NVAR_PRE   = 3'd3,
        ST_NVAR       = 3'd4,
        ST_NVAR_FIN   = 3'd5,
        ST_INTERP_PRE = 3'd6,
        ST_INTERP_RUN = 3'd7
    } state_t;

    state_t      state;
    logic [8:0]  cfg_nof_prb;
    logic [11:0] cfg_n_pil;
    logic        cfg_occ_en;
    logic [23:0] cfg_beta;
    logic [23:0] cfg_inv_beta;
    logic [23:0] cfg_inv_npil;

    logic [4:0]  init_step;
    logic [11:0] in_cnt;
    logic [11:0] ing_wr_cnt;
    logic        in_last_seen_q;

    assign busy     = (state != ST_IDLE);
    assign in_ready = (state == ST_INGEST) && (in_cnt < cfg_n_pil);
    logic in_fire;
    assign in_fire  = in_valid && in_ready;

    logic interp_en;
    assign interp_en = (state == ST_INTERP_RUN) && (!out_valid || out_ready);
    logic out_fire;
    assign out_fire  = (state == ST_INTERP_RUN) && out_valid && out_ready;

    // =========================================================================
    // TS 38.211 Gold PRG (2 bits/pilot = 1 QPSK DMRS symbol per cycle)
    // =========================================================================
    logic        gold_init_valid;
    logic [30:0] gold_c_init;
    logic [20:0] gold_bit_offset;
    logic        gold_ready;
    logic        gold_step_en;
    logic [1:0]  gold_seq_bits;

    assign gold_step_en = in_fire;

    nr_gold_prg #(.OUT_BITS(2)) u_gold (
        .clk       (clk),
        .rst       (rst),
        .init_valid(gold_init_valid),
        .c_init    (gold_c_init),
        .bit_offset(gold_bit_offset),
        .ready     (gold_ready),
        .step_en   (gold_step_en),
        .seq_bits  (gold_seq_bits)
    );

    // =========================================================================
    // Shared Reciprocal Engine (11 cycles; computes inv_beta & inv_npil in ST_INIT)
    // =========================================================================
    logic [23:0] rcp_in, rcp_out;
    assign rcp_in = (init_step == 5'd0) ? cfg_beta : u12_to_fp24(cfg_n_pil);
    nr_fp24_rcp u_rcp (.clk(clk), .en(1'b1), .a(rcp_in), .y(rcp_out));

    // =========================================================================
    // M20K-Inferred Pilot & Channel Estimate Buffers (depth 2048 >= 1650 max)
    // =========================================================================
    (* ramstyle = "M20K, no_rw_check" *) logic [33:0] ypil_mem  [0:2047];
    (* ramstyle = "M20K, no_rw_check" *) logic [47:0] hbar0_mem [0:2047];
    (* ramstyle = "M20K, no_rw_check" *) logic [47:0] hbar1_mem [0:2047];

    logic        ypil_wr_en;
    logic [10:0] ypil_wr_addr;
    logic [33:0] ypil_wr_data;
    logic        ypil_rd_en;
    logic [10:0] ypil_rd_addr;
    logic [33:0] ypil_rd_data;

    logic        hbar0_wr_en, hbar1_wr_en;
    logic [10:0] hbar_wr_addr;
    logic [47:0] hbar_wr_data;
    logic        hbar_rd_en;
    logic [10:0] hbar_rd_addr;
    logic [47:0] hbar0_rd_data, hbar1_rd_data;

    always_ff @(posedge clk) begin
        if (ypil_wr_en) ypil_mem[ypil_wr_addr] <= ypil_wr_data;
        if (ypil_rd_en) ypil_rd_data           <= ypil_mem[ypil_rd_addr];
    end

    always_ff @(posedge clk) begin
        if (hbar0_wr_en) hbar0_mem[hbar_wr_addr] <= hbar_wr_data;
        if (hbar1_wr_en) hbar1_mem[hbar_wr_addr] <= hbar_wr_data;
        if (hbar_rd_en) begin
            hbar0_rd_data <= hbar0_mem[hbar_rd_addr];
            hbar1_rd_data <= hbar1_mem[hbar_rd_addr];
        end
    end

    assign ypil_wr_en   = in_fire;
    assign ypil_wr_addr = in_cnt[10:0];
    assign ypil_wr_data = {gold_seq_bits[1:0], in_y_re_bf16, in_y_im_bf16};

    // =========================================================================
    // Shared Complex Multiplier (4 DSPs, 2+5=7 cyc) + Scale Unit (2 DSPs, +2=9 cyc)
    //   ST_INGEST:   y * conj(r) -> * cfg_beta
    //   ST_NVAR:     h_bar * r   -> * cfg_inv_beta
    //   ST_NVAR_FIN: err_acc     -> * cfg_inv_npil
    // =========================================================================
    logic [23:0] cm0_ar, cm0_ai, cm0_br, cm0_bi;
    logic        cm0_conj_b;
    logic [1:0]  cm_conj_d;

    logic [23:0] cm_m0, cm_m1, cm_m2, cm_m3;
    nr_fp24_mul u_cm_m0 (.clk(clk), .en(1'b1), .a(cm0_ar), .b(cm0_br), .y(cm_m0));
    nr_fp24_mul u_cm_m1 (.clk(clk), .en(1'b1), .a(cm0_ai), .b(cm0_bi), .y(cm_m1));
    nr_fp24_mul u_cm_m2 (.clk(clk), .en(1'b1), .a(cm0_ar), .b(cm0_bi), .y(cm_m2));
    nr_fp24_mul u_cm_m3 (.clk(clk), .en(1'b1), .a(cm0_ai), .b(cm0_br), .y(cm_m3));

    logic [23:0] cm_r, cm_i;
    nr_fp24_add u_cm_re (
        .clk(clk), .en(1'b1),
        .a  (cm_m0),
        .b  (cm_conj_d[1] ? cm_m1 : fp24_neg(cm_m1)),
        .y  (cm_r)
    );
    nr_fp24_add u_cm_im (
        .clk(clk), .en(1'b1),
        .a  (cm_conj_d[1] ? cm_m3 : cm_m2),
        .b  (cm_conj_d[1] ? fp24_neg(cm_m2) : cm_m3),
        .y  (cm_i)
    );

    // Scale unit inputs
    logic [23:0] sc_in_ar, sc_in_ai, sc_in_b;
    logic [23:0] sc_r, sc_i;
    logic [23:0] err_acc_y;
    logic [2:0]  fin_step;

    always_comb begin
        if (state == ST_NVAR_FIN) begin
            sc_in_ar = err_acc_y;
            sc_in_ai = FP24_ZERO;
            sc_in_b  = cfg_inv_npil;
        end else if (state == ST_NVAR) begin
            sc_in_ar = cm_r;
            sc_in_ai = cm_i;
            sc_in_b  = cfg_inv_beta;
        end else begin
            sc_in_ar = cm_r;
            sc_in_ai = cm_i;
            sc_in_b  = cfg_beta;
        end
    end

    nr_fp24_mul u_sc_r (.clk(clk), .en(1'b1), .a(sc_in_ar), .b(sc_in_b), .y(sc_r));
    nr_fp24_mul u_sc_i (.clk(clk), .en(1'b1), .a(sc_in_ai), .b(sc_in_b), .y(sc_i));

    // =========================================================================
    // Shared Add/Half/Square Unit (2 DSPs, add=5 + mul=2 = 7 cyc):
    //   ST_INGEST (CDM):      cdm_add = (even +/- odd), half_mul = cdm_add * 0.5
    //   ST_INTERP_RUN:        cdm_add = (h_cur + h_nxt), half_mul = cdm_add * 0.5
    //   ST_NVAR:              half_mul = (er*er, ei*ei), cdm_add[0] = er2 + ei2
    // =========================================================================
    logic        shared_en;
    assign shared_en = (state == ST_INTERP_RUN) ? interp_en : 1'b1;

    // CDM stage 0 regs (ST_INGEST)
    logic [23:0] cdm0_ar, cdm0_ai, cdm0_br, cdm0_bi;
    // Interp stage 0 regs (ST_INTERP_RUN)
    logic        i0_vld, i0_last, i0_layer, i0_layer_end, i0_is_interp;
    logic [23:0] i0_ar, i0_ai, i0_br, i0_bi;
    // NVAR er, ei
    logic [23:0] nvar_er, nvar_ei;

    logic [23:0] cdm_add_ar, cdm_add_br, cdm_add_ai, cdm_add_bi;
    logic [23:0] cdm_sum_r, cdm_sum_i;
    logic [23:0] half_mul_ar, half_mul_br, half_mul_ai, half_mul_bi;
    logic [23:0] half_r, half_i;

    always_comb begin
        if (state == ST_NVAR) begin
            half_mul_ar = nvar_er;
            half_mul_br = nvar_er;
            half_mul_ai = nvar_ei;
            half_mul_bi = nvar_ei;
            cdm_add_ar  = half_r;
            cdm_add_br  = half_i;
            cdm_add_ai  = FP24_ZERO;
            cdm_add_bi  = FP24_ZERO;
        end else if (state == ST_INTERP_RUN) begin
            cdm_add_ar  = i0_ar;
            cdm_add_br  = i0_br;
            cdm_add_ai  = i0_ai;
            cdm_add_bi  = i0_bi;
            half_mul_ar = cdm_sum_r;
            half_mul_br = FP24_HALF;
            half_mul_ai = cdm_sum_i;
            half_mul_bi = FP24_HALF;
        end else begin
            cdm_add_ar  = cdm0_ar;
            cdm_add_br  = cdm0_br;
            cdm_add_ai  = cdm0_ai;
            cdm_add_bi  = cdm0_bi;
            half_mul_ar = cdm_sum_r;
            half_mul_br = FP24_HALF;
            half_mul_ai = cdm_sum_i;
            half_mul_bi = FP24_HALF;
        end
    end

    nr_fp24_add u_cdm_add_r (.clk(clk), .en(shared_en), .a(cdm_add_ar), .b(cdm_add_br), .y(cdm_sum_r));
    nr_fp24_add u_cdm_add_i (.clk(clk), .en(shared_en), .a(cdm_add_ai), .b(cdm_add_bi), .y(cdm_sum_i));
    nr_fp24_mul u_half_r    (.clk(clk), .en(shared_en), .a(half_mul_ar), .b(half_mul_br), .y(half_r));
    nr_fp24_mul u_half_i    (.clk(clk), .en(shared_en), .a(half_mul_ai), .b(half_mul_bi), .y(half_i));

    // =========================================================================
    // ST_INGEST Pipeline Tracking (cm0 -> +2 mul -> +5 add -> +2 scale = 9 cyc)
    // =========================================================================
    logic [9:0]  ing_v;
    logic [10:0] ing_idx [0:9];

    logic [23:0] even_r, even_i;
    logic        cdm_pend;
    logic [23:0] cdm_pend_er, cdm_pend_ei, cdm_pend_or, cdm_pend_oi;
    logic [10:0] cdm_pend_k;

    // CDM: cdm0 -> +5 add -> +2 mul = 7 cyc
    logic [7:0]  cdm_v;
    logic [7:0]  cdm_l;
    logic [10:0] cdm_k [0:7];

    // Write port mux for hbar0_mem / hbar1_mem
    always_comb begin
        hbar0_wr_en  = 1'b0;
        hbar1_wr_en  = 1'b0;
        hbar_wr_addr = 11'd0;
        hbar_wr_data = 48'd0;
        if (state == ST_INGEST) begin
            if (!cfg_occ_en) begin
                hbar0_wr_en  = ing_v[9];
                hbar_wr_addr = ing_idx[9];
                hbar_wr_data = {sc_r, sc_i};
            end else begin
                hbar0_wr_en  = cdm_v[7] && (!cdm_l[7]);
                hbar1_wr_en  = cdm_v[7] && ( cdm_l[7]);
                hbar_wr_addr = cdm_k[7];
                hbar_wr_data = {half_r, half_i};
            end
        end
    end

    // =========================================================================
    // ST_NVAR Dedicated Residual Adders (0 DSPs; 1 pilot every 5 cycles)
    // =========================================================================
    logic [11:0] nvar_m;
    logic [2:0]  nvar_sub;
    logic [11:0] nvar_acc_cnt;

    logic [23:0] nv_yr, nv_yi;
    logic [23:0] nv_pil_r, nv_pil_i;
    logic [23:0] nv_h1r, nv_h1i;
    logic        nv_m_odd;

    // L1 launch at T+1: +2 mul(T+3), +5 add(T+8), +2 scale(T+10), +5 pred(T+15),
    //                   +5 err(T+20), +2 sq(T+22), +5 sq_add(T+27) -> nv_l1_v[26]
    logic [26:0] nv_l1_v;
    logic [23:0] sc_r_d1, sc_i_d1;
    logic [23:0] nv_yr_d [0:14];
    logic [23:0] nv_yi_d [0:14];

    logic [23:0] pred_r, pred_i;
    nr_fp24_add u_pred_r (.clk(clk), .en(1'b1), .a(sc_r_d1), .b(sc_r), .y(pred_r));
    nr_fp24_add u_pred_i (.clk(clk), .en(1'b1), .a(sc_i_d1), .b(sc_i), .y(pred_i));

    nr_fp24_add u_err_r (.clk(clk), .en(1'b1), .a(nv_yr_d[14]), .b(fp24_neg(pred_r)), .y(nvar_er));
    nr_fp24_add u_err_i (.clk(clk), .en(1'b1), .a(nv_yi_d[14]), .b(fp24_neg(pred_i)), .y(nvar_ei));

    logic [23:0] err_acc_a;
    assign err_acc_a = (nvar_acc_cnt == 12'd0) ? FP24_ZERO : err_acc_y;
    nr_fp24_add u_err_acc (.clk(clk), .en(1'b1), .a(err_acc_a), .b(cdm_sum_r), .y(err_acc_y));

    // =========================================================================
    // ST_INTERP Pipeline Tracking (i0 -> +5 add -> +2 mul = 7 cyc)
    // =========================================================================
    logic        cur_layer;
    logic [1:0]  pre_step;
    logic [11:0] int_m;
    logic        int_odd;
    logic        sc_feed_done;
    logic [47:0] h_cur, h_nxt;

    logic [6:0]  iv_sr, il_sr, ily_sr, ilend_sr, iint_sr;
    logic [23:0] byp_r [0:6];
    logic [23:0] byp_i [0:6];
    logic        out_layer_end_q;

    // RAM read address & enable mux across ST_NVAR / ST_INTERP
    logic [47:0] hbar_sel_rd;
    assign hbar_sel_rd = cur_layer ? hbar1_rd_data : hbar0_rd_data;

    always_comb begin
        ypil_rd_en   = 1'b0;
        ypil_rd_addr = 11'd0;
        hbar_rd_en   = 1'b0;
        hbar_rd_addr = 11'd0;

        case (state)
            ST_NVAR_PRE: begin
                ypil_rd_en   = 1'b1;
                ypil_rd_addr = 11'd0;
                hbar_rd_en   = 1'b1;
                hbar_rd_addr = 11'd0;
            end

            ST_NVAR: begin
                if ((nvar_sub == 3'd1) && ((nvar_m + 12'd1) < cfg_n_pil)) begin
                    logic [11:0] nxt_m;
                    nxt_m        = nvar_m + 12'd1;
                    ypil_rd_en   = 1'b1;
                    ypil_rd_addr = nxt_m[10:0];
                    hbar_rd_en   = 1'b1;
                    hbar_rd_addr = cfg_occ_en ? {1'b0, nxt_m[10:1]} : nxt_m[10:0];
                end
            end

            ST_INTERP_PRE: begin
                hbar_rd_en = 1'b1;
                if (pre_step == 2'd0) begin
                    hbar_rd_addr = 11'd0;
                end else if (pre_step == 2'd1) begin
                    hbar_rd_addr = cfg_occ_en ? 11'd0 : 11'd1;
                end else begin
                    hbar_rd_addr = cfg_occ_en ? 11'd1 : 11'd2;
                end
            end

            ST_INTERP_RUN: begin
                if (interp_en && (!sc_feed_done) && int_odd) begin
                    logic [11:0] pref_m;
                    pref_m = int_m + 12'd3;
                    if (pref_m < cfg_n_pil) begin
                        hbar_rd_en   = 1'b1;
                        hbar_rd_addr = cfg_occ_en ? {1'b0, pref_m[10:1]} : pref_m[10:0];
                    end
                end
            end

            default: ;
        endcase
    end

    // =========================================================================
    // DATAPATH SHIFT REGISTERS
    // =========================================================================
    always_ff @(posedge clk) begin
        cm_conj_d <= {cm_conj_d[0], cm0_conj_b};
        sc_r_d1   <= sc_r;
        sc_i_d1   <= sc_i;

        nv_yr_d[0] <= nv_yr;
        nv_yi_d[0] <= nv_yi;
        for (int i = 1; i < 15; i++) begin
            nv_yr_d[i] <= nv_yr_d[i-1];
            nv_yi_d[i] <= nv_yi_d[i-1];
        end

        if (interp_en) begin
            byp_r[0] <= i0_ar;
            byp_i[0] <= i0_ai;
            for (int i = 1; i < 7; i++) begin
                byp_r[i] <= byp_r[i-1];
                byp_i[i] <= byp_i[i-1];
            end
        end
    end

    // =========================================================================
    // MAIN FSM & PIPELINE CONTROL
    // =========================================================================
    always_ff @(posedge clk) begin
        if (rst) begin
            state           <= ST_IDLE;
            done            <= 1'b0;
            error           <= 1'b0;
            cfg_nof_prb     <= 9'd0;
            cfg_n_pil       <= 12'd0;
            cfg_occ_en      <= 1'b0;
            cfg_beta        <= FP24_ONE;
            cfg_inv_beta    <= FP24_ONE;
            cfg_inv_npil    <= FP24_ONE;
            init_step       <= 5'd0;
            in_cnt          <= 12'd0;
            ing_wr_cnt      <= 12'd0;
            in_last_seen_q  <= 1'b0;
            gold_init_valid <= 1'b0;
            gold_c_init     <= 31'd0;
            gold_bit_offset <= 21'd0;
            cm0_ar          <= FP24_ZERO;
            cm0_ai          <= FP24_ZERO;
            cm0_br          <= FP24_ZERO;
            cm0_bi          <= FP24_ZERO;
            cm0_conj_b      <= 1'b0;
            ing_v           <= 10'd0;
            cdm_pend        <= 1'b0;
            cdm_v           <= 8'd0;
            cdm_l           <= 8'd0;
            nvar_m          <= 12'd0;
            nvar_sub        <= 3'd0;
            nvar_acc_cnt    <= 12'd0;
            nv_l1_v         <= 27'd0;
            fin_step        <= 3'd0;
            noise_var_fp32  <= 32'd0;
            cur_layer       <= 1'b0;
            pre_step        <= 2'd0;
            int_m           <= 12'd0;
            int_odd         <= 1'b0;
            sc_feed_done    <= 1'b0;
            i0_vld          <= 1'b0;
            i0_last         <= 1'b0;
            i0_layer        <= 1'b0;
            i0_layer_end    <= 1'b0;
            i0_is_interp    <= 1'b0;
            iv_sr           <= 7'd0;
            il_sr           <= 7'd0;
            ily_sr          <= 7'd0;
            ilend_sr        <= 7'd0;
            iint_sr         <= 7'd0;
            out_valid       <= 1'b0;
            out_layer       <= 1'b0;
            out_h_re_bf16   <= 16'd0;
            out_h_im_bf16   <= 16'd0;
            out_last        <= 1'b0;
            out_layer_end_q <= 1'b0;
        end else begin
            done            <= 1'b0;
            gold_init_valid <= 1'b0;

            case (state)
                ST_IDLE: begin
                    out_valid <= 1'b0;
                    out_last  <= 1'b0;
                    if (start) begin
                        error <= 1'b0;
                        if ((nof_prb == 9'd0) || (nof_prb > 9'd275) ||
                            ((nof_layers != 2'd1) && (nof_layers != 2'd2))) begin
                            error <= 1'b1;
                        end else begin
                            cfg_nof_prb     <= nof_prb;
                            cfg_n_pil       <= ({3'd0, nof_prb} << 2) + ({3'd0, nof_prb} << 1);
                            cfg_occ_en      <= (nof_layers == 2'd2);
                            cfg_beta        <= beta_scale_fp24;
                            gold_init_valid <= 1'b1;
                            gold_c_init     <= c_init;
                            gold_bit_offset <= {8'd0, pilot_offset, 1'b0};
                            init_step       <= 5'd0;
                            in_cnt          <= 12'd0;
                            ing_wr_cnt      <= 12'd0;
                            in_last_seen_q  <= 1'b0;
                            ing_v           <= 10'd0;
                            cdm_pend        <= 1'b0;
                            cdm_v           <= 8'd0;
                            cdm_l           <= 8'd0;
                            state           <= ST_INIT;
                        end
                    end
                end

                ST_INIT: begin
                    if (init_step == 5'd11) cfg_inv_beta <= rcp_out;
                    if (init_step == 5'd12) cfg_inv_npil <= rcp_out;
                    if (init_step < 5'd13) begin
                        init_step <= init_step + 5'd1;
                    end else if (gold_ready) begin
                        state <= ST_INGEST;
                    end
                end

                ST_INGEST: begin
                    // Launch LS complex multiply on accepted pilot
                    if (in_fire) begin
                        cm0_ar         <= bf16_to_fp24(in_y_re_bf16);
                        cm0_ai         <= bf16_to_fp24(in_y_im_bf16);
                        cm0_br         <= gold_seq_bits[0] ? NEG_INV_SQRT2_FP24 : INV_SQRT2_FP24;
                        cm0_bi         <= gold_seq_bits[1] ? NEG_INV_SQRT2_FP24 : INV_SQRT2_FP24;
                        cm0_conj_b     <= 1'b1;
                        ing_v[0]       <= 1'b1;
                        ing_idx[0]     <= in_cnt[10:0];
                        in_cnt         <= in_cnt + 12'd1;
                        in_last_seen_q <= in_last;
                    end else begin
                        ing_v[0]   <= 1'b0;
                        ing_idx[0] <= 11'd0;
                    end

                    for (int i = 1; i < 10; i++) begin
                        ing_v[i]   <= ing_v[i-1];
                        ing_idx[i] <= ing_idx[i-1];
                    end

                    // CDM pair averaging (when 2-layer)
                    if (cfg_occ_en) begin
                        if (ing_v[9] && (!ing_idx[9][0])) begin
                            even_r <= sc_r;
                            even_i <= sc_i;
                        end

                        if (ing_v[9] && ing_idx[9][0]) begin
                            // Launch layer 0: 0.5 * (even + odd)
                            cdm0_ar     <= even_r;
                            cdm0_ai     <= even_i;
                            cdm0_br     <= sc_r;
                            cdm0_bi     <= sc_i;
                            cdm_v[0]    <= 1'b1;
                            cdm_l[0]    <= 1'b0;
                            cdm_k[0]    <= {1'b0, ing_idx[9][10:1]};
                            // Queue layer 1 for next cycle: 0.5 * (even - odd)
                            cdm_pend    <= 1'b1;
                            cdm_pend_er <= even_r;
                            cdm_pend_ei <= even_i;
                            cdm_pend_or <= sc_r;
                            cdm_pend_oi <= sc_i;
                            cdm_pend_k  <= {1'b0, ing_idx[9][10:1]};
                        end else if (cdm_pend) begin
                            cdm0_ar  <= cdm_pend_er;
                            cdm0_ai  <= cdm_pend_ei;
                            cdm0_br  <= fp24_neg(cdm_pend_or);
                            cdm0_bi  <= fp24_neg(cdm_pend_oi);
                            cdm_v[0] <= 1'b1;
                            cdm_l[0] <= 1'b1;
                            cdm_k[0] <= cdm_pend_k;
                            cdm_pend <= 1'b0;
                        end else begin
                            cdm_v[0] <= 1'b0;
                            cdm_l[0] <= 1'b0;
                            cdm_k[0] <= 11'd0;
                        end

                        for (int i = 1; i < 8; i++) begin
                            cdm_v[i] <= cdm_v[i-1];
                            cdm_l[i] <= cdm_l[i-1];
                            cdm_k[i] <= cdm_k[i-1];
                        end

                        if (cdm_v[7]) begin
                            if ((ing_wr_cnt + 12'd1) == cfg_n_pil) begin
                                state <= ST_NVAR_PRE;
                            end
                            ing_wr_cnt <= ing_wr_cnt + 12'd1;
                        end
                    end else begin
                        if (ing_v[9]) begin
                            if ((ing_wr_cnt + 12'd1) == cfg_n_pil) begin
                                state <= ST_NVAR_PRE;
                            end
                            ing_wr_cnt <= ing_wr_cnt + 12'd1;
                        end
                    end
                end

                ST_NVAR_PRE: begin
                    nvar_m       <= 12'd0;
                    nvar_sub     <= 3'd0;
                    nvar_acc_cnt <= 12'd0;
                    nv_l1_v      <= 27'd0;
                    state        <= ST_NVAR;
                end

                ST_NVAR: begin
                    // Launch 1 pilot every 5 cycles (L0 on sub=0, L1 on sub=1, idle sub=2..4)
                    if (nvar_sub == 3'd0) begin
                        if (nvar_m < cfg_n_pil) begin
                            logic [23:0] pr, pi;
                            pr         = ypil_rd_data[32] ? NEG_INV_SQRT2_FP24 : INV_SQRT2_FP24;
                            pi         = ypil_rd_data[33] ? NEG_INV_SQRT2_FP24 : INV_SQRT2_FP24;
                            nv_yr      <= bf16_to_fp24(ypil_rd_data[31:16]);
                            nv_yi      <= bf16_to_fp24(ypil_rd_data[15:0]);
                            nv_pil_r   <= pr;
                            nv_pil_i   <= pi;
                            nv_h1r     <= hbar1_rd_data[47:24];
                            nv_h1i     <= hbar1_rd_data[23:0];
                            nv_m_odd   <= nvar_m[0];
                            cm0_ar     <= hbar0_rd_data[47:24];
                            cm0_ai     <= hbar0_rd_data[23:0];
                            cm0_br     <= pr;
                            cm0_bi     <= pi;
                            cm0_conj_b <= 1'b0;
                        end
                        nv_l1_v  <= {nv_l1_v[25:0], 1'b0};
                        nvar_sub <= 3'd1;
                    end else if (nvar_sub == 3'd1) begin
                        if (nvar_m < cfg_n_pil) begin
                            if (cfg_occ_en) begin
                                cm0_ar <= nv_m_odd ? fp24_neg(nv_h1r) : nv_h1r;
                                cm0_ai <= nv_m_odd ? fp24_neg(nv_h1i) : nv_h1i;
                                cm0_br <= nv_pil_r;
                                cm0_bi <= nv_pil_i;
                            end else begin
                                cm0_ar <= FP24_ZERO;
                                cm0_ai <= FP24_ZERO;
                                cm0_br <= FP24_ZERO;
                                cm0_bi <= FP24_ZERO;
                            end
                            cm0_conj_b <= 1'b0;
                            nv_l1_v    <= {nv_l1_v[25:0], 1'b1};
                        end else begin
                            nv_l1_v    <= {nv_l1_v[25:0], 1'b0};
                        end
                        nvar_sub <= 3'd2;
                    end else if (nvar_sub == 3'd4) begin
                        nv_l1_v  <= {nv_l1_v[25:0], 1'b0};
                        nvar_sub <= 3'd0;
                        if (nvar_m < cfg_n_pil) nvar_m <= nvar_m + 12'd1;
                    end else begin
                        nv_l1_v  <= {nv_l1_v[25:0], 1'b0};
                        nvar_sub <= nvar_sub + 3'd1;
                    end

                    // Count accumulated squared residuals entering u_err_acc (5-cycle adder)
                    if (nv_l1_v[26]) begin
                        if ((nvar_acc_cnt + 12'd1) == cfg_n_pil) begin
                            fin_step <= 3'd0;
                            state    <= ST_NVAR_FIN;
                        end
                        nvar_acc_cnt <= nvar_acc_cnt + 12'd1;
                    end
                end

                ST_NVAR_FIN: begin
                    if (fin_step == 3'd6) begin
                        noise_var_fp32 <= fp24_to_fp32(sc_r);
                        cur_layer      <= 1'b0;
                        pre_step       <= 2'd0;
                        state          <= ST_INTERP_PRE;
                    end else begin
                        fin_step <= fin_step + 3'd1;
                    end
                end

                ST_INTERP_PRE: begin
                    if (pre_step == 2'd0) begin
                        pre_step <= 2'd1;
                    end else if (pre_step == 2'd1) begin
                        h_cur    <= hbar_sel_rd;
                        pre_step <= 2'd2;
                    end else begin
                        h_nxt        <= hbar_sel_rd;
                        int_m        <= 12'd0;
                        int_odd      <= 1'b0;
                        sc_feed_done <= 1'b0;
                        i0_vld       <= 1'b0;
                        i0_last      <= 1'b0;
                        i0_layer     <= cur_layer;
                        i0_layer_end <= 1'b0;
                        i0_is_interp <= 1'b0;
                        iv_sr        <= 7'd0;
                        il_sr        <= 7'd0;
                        ily_sr       <= 7'd0;
                        ilend_sr     <= 7'd0;
                        iint_sr      <= 7'd0;
                        state        <= ST_INTERP_RUN;
                    end
                end

                ST_INTERP_RUN: begin
                    if (out_fire && out_last) begin
                        out_valid <= 1'b0;
                        out_last  <= 1'b0;
                        done      <= 1'b1;
                        state     <= ST_IDLE;
                    end else if (out_fire && out_layer_end_q) begin
                        out_valid       <= 1'b0;
                        out_layer_end_q <= 1'b0;
                        cur_layer       <= 1'b1;
                        pre_step        <= 2'd0;
                        state           <= ST_INTERP_PRE;
                    end else if (interp_en) begin
                        if (!sc_feed_done) begin
                            i0_vld   <= 1'b1;
                            i0_layer <= cur_layer;
                            i0_ar    <= h_cur[47:24];
                            i0_ai    <= h_cur[23:0];
                            i0_br    <= h_nxt[47:24];
                            i0_bi    <= h_nxt[23:0];
                            if (!int_odd) begin
                                i0_is_interp <= 1'b0;
                                i0_layer_end <= 1'b0;
                                i0_last      <= 1'b0;
                                int_odd      <= 1'b1;
                            end else begin
                                logic last_pil;
                                last_pil     = ((int_m + 12'd1) == cfg_n_pil);
                                i0_is_interp <= !last_pil;
                                i0_layer_end <= last_pil;
                                i0_last      <= last_pil && ((!cfg_occ_en) || cur_layer);
                                h_cur        <= h_nxt;
                                h_nxt        <= hbar_sel_rd;
                                int_m        <= int_m + 12'd1;
                                int_odd      <= 1'b0;
                                if (last_pil) sc_feed_done <= 1'b1;
                            end
                        end else begin
                            i0_vld       <= 1'b0;
                            i0_last      <= 1'b0;
                            i0_layer_end <= 1'b0;
                            i0_is_interp <= 1'b0;
                        end

                        iv_sr    <= {iv_sr[5:0],    i0_vld};
                        il_sr    <= {il_sr[5:0],    i0_last};
                        ily_sr   <= {ily_sr[5:0],   i0_layer};
                        ilend_sr <= {ilend_sr[5:0], i0_layer_end};
                        iint_sr  <= {iint_sr[5:0],  i0_is_interp};

                        out_valid       <= iv_sr[6];
                        out_last        <= il_sr[6];
                        out_layer       <= ily_sr[6];
                        out_layer_end_q <= ilend_sr[6];
                        out_h_re_bf16   <= fp24_to_bf16(iint_sr[6] ? half_r : byp_r[6]);
                        out_h_im_bf16   <= fp24_to_bf16(iint_sr[6] ? half_i : byp_i[6]);
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
