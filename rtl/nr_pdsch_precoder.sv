// SPDX-License-Identifier: GPL-3.0-only
// nicoBoost-FEC Phase 5B-3 — PDSCH Complex Precoder (1-2 Layers x 1-4 Ports, ci8_t -> cbf16_t)
// Clean-room portable SystemVerilog (Vivado XSim + Quartus Prime Pro 26.3, 0 vendor IP).
// 100% bit-exact to software/nr_phy_phase5.py::pdsch_precode_fp24.
// Throughput: 1 RE/cycle @ 250 MHz (all 4 ports in parallel, 32 Arria 10 18x18 DSPs).
`timescale 1ns/1ps

module nr_pdsch_precoder (
    input  logic                    clk,
    input  logic                    rst,
    input  logic                    start,

    // Configuration (latched on start && !busy)
    input  logic [19:0]             nof_re,
    input  logic [1:0]              nof_layers,   // 1 or 2
    input  logic [2:0]              nof_ports,    // 1, 2, or 4
    input  logic [0:3][0:1][15:0]   w_re_bf16,    // W[port][layer] real (bf16)
    input  logic [0:3][0:1][15:0]   w_im_bf16,    // W[port][layer] imag (bf16)

    // Input layer symbol stream (ci8_t, 1 RE per beat; l1 ignored when nof_layers == 1)
    input  logic                    in_valid,
    output logic                    in_ready,
    input  logic signed [7:0]       in_l0_re,
    input  logic signed [7:0]       in_l0_im,
    input  logic signed [7:0]       in_l1_re,
    input  logic signed [7:0]       in_l1_im,
    input  logic                    in_last,

    // Output port symbol stream (cbf16_t, all active ports in parallel, 1 RE/cycle)
    output logic                    out_valid,
    input  logic                    out_ready,
    output logic [0:3][15:0]        out_p_re_bf16,
    output logic [0:3][15:0]        out_p_im_bf16,
    output logic                    out_last,

    // Status
    output logic                    busy,
    output logic                    done,
    output logic                    error
);
    import nr_fp24_pkg::*;

    typedef enum logic [0:0] {
        ST_IDLE = 1'b0,
        ST_RUN  = 1'b1
    } state_t;

    state_t      state;
    logic [19:0] cfg_nof_re;
    logic [1:0]  cfg_nof_layers;
    logic [2:0]  cfg_nof_ports;
    logic [23:0] cfg_w_re [0:3][0:1];
    logic [23:0] cfg_w_im [0:3][0:1];

    logic [19:0] in_cnt;
    logic        pipe_en;
    logic        in_fire;

    // Reference in_last cleanly without affecting deterministic nof_re beat count
    logic        in_last_seen_q;

    assign busy     = (state == ST_RUN);
    assign pipe_en  = (state == ST_RUN) && (!out_valid || out_ready);
    assign in_ready = (state == ST_RUN) && (in_cnt < cfg_nof_re) && pipe_en;
    assign in_fire  = in_valid && in_ready;

    // -------------------------------------------------------------------------
    // Stage 0: int8 -> FP24 symbol conversion & pipeline launch
    // -------------------------------------------------------------------------
    logic        s0_vld;
    logic        s0_last;
    logic [23:0] s0_sr [0:1];
    logic [23:0] s0_si [0:1];

    // Valid/last shift register across stages 1..12 (mul: 2 cyc, add1: 5 cyc, add2: 5 cyc)
    logic [11:0] v_sr;
    logic [11:0] l_sr;

    // -------------------------------------------------------------------------
    // Stages 1..8: 4 ports x 2 layers complex multiply + layer accumulation
    // -------------------------------------------------------------------------
    logic [23:0] acc_r [0:3];
    logic [23:0] acc_i [0:3];

    genvar gp, gl;
    generate
        for (gp = 0; gp < 4; gp++) begin : gen_port
            logic [23:0] pr [0:1];
            logic [23:0] pi [0:1];

            for (gl = 0; gl < 2; gl++) begin : gen_layer
                logic [23:0] m_rr, m_ii, m_ri, m_ir;

                nr_fp24_mul u_mul_rr (.clk(clk), .en(pipe_en), .a(s0_sr[gl]), .b(cfg_w_re[gp][gl]), .y(m_rr));
                nr_fp24_mul u_mul_ii (.clk(clk), .en(pipe_en), .a(s0_si[gl]), .b(cfg_w_im[gp][gl]), .y(m_ii));
                nr_fp24_mul u_mul_ri (.clk(clk), .en(pipe_en), .a(s0_sr[gl]), .b(cfg_w_im[gp][gl]), .y(m_ri));
                nr_fp24_mul u_mul_ir (.clk(clk), .en(pipe_en), .a(s0_si[gl]), .b(cfg_w_re[gp][gl]), .y(m_ir));

                nr_fp24_add u_sub_re (.clk(clk), .en(pipe_en), .a(m_rr), .b(fp24_neg(m_ii)), .y(pr[gl]));
                nr_fp24_add u_add_im (.clk(clk), .en(pipe_en), .a(m_ri), .b(m_ir),           .y(pi[gl]));
            end

            nr_fp24_add u_acc_re (.clk(clk), .en(pipe_en), .a(pr[0]), .b(pr[1]), .y(acc_r[gp]));
            nr_fp24_add u_acc_im (.clk(clk), .en(pipe_en), .a(pi[0]), .b(pi[1]), .y(acc_i[gp]));
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Control FSM & Output Stage 9 (FP24 -> BF16 round-to-nearest-even)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state          <= ST_IDLE;
            done           <= 1'b0;
            error          <= 1'b0;
            cfg_nof_re     <= 20'd0;
            cfg_nof_layers <= 2'd0;
            cfg_nof_ports  <= 3'd0;
            in_cnt         <= 20'd0;
            in_last_seen_q <= 1'b0;
            s0_vld         <= 1'b0;
            s0_last        <= 1'b0;
            v_sr           <= 12'd0;
            l_sr           <= 12'd0;
            out_valid      <= 1'b0;
            out_last       <= 1'b0;
            out_p_re_bf16  <= '0;
            out_p_im_bf16  <= '0;
        end else begin
            done <= 1'b0;

            case (state)
                ST_IDLE: begin
                    out_valid <= 1'b0;
                    out_last  <= 1'b0;
                    if (start) begin
                        error <= 1'b0;
                        if ((nof_re == 20'd0) ||
                            ((nof_layers != 2'd1) && (nof_layers != 2'd2)) ||
                            ((nof_ports != 3'd1) && (nof_ports != 3'd2) && (nof_ports != 3'd4))) begin
                            error <= 1'b1;
                        end else begin
                            cfg_nof_re     <= nof_re;
                            cfg_nof_layers <= nof_layers;
                            cfg_nof_ports  <= nof_ports;
                            for (int p = 0; p < 4; p++) begin
                                for (int l = 0; l < 2; l++) begin
                                    if ((p < int'(nof_ports)) && (l < int'(nof_layers))) begin
                                        cfg_w_re[p][l] <= bf16_to_fp24(w_re_bf16[p][l]);
                                        cfg_w_im[p][l] <= bf16_to_fp24(w_im_bf16[p][l]);
                                    end else begin
                                        cfg_w_re[p][l] <= FP24_ZERO;
                                        cfg_w_im[p][l] <= FP24_ZERO;
                                    end
                                end
                            end
                            in_cnt         <= 20'd0;
                            in_last_seen_q <= 1'b0;
                            s0_vld         <= 1'b0;
                            s0_last        <= 1'b0;
                            v_sr           <= 12'd0;
                            l_sr           <= 12'd0;
                            state          <= ST_RUN;
                        end
                    end
                end

                ST_RUN: begin
                    if (out_valid && out_ready && out_last) begin
                        out_valid <= 1'b0;
                        out_last  <= 1'b0;
                        s0_vld    <= 1'b0;
                        v_sr      <= 12'd0;
                        l_sr      <= 12'd0;
                        done      <= 1'b1;
                        state     <= ST_IDLE;
                    end else if (pipe_en) begin
                        // Stage 0 capture
                        if (in_fire) begin
                            s0_vld         <= 1'b1;
                            s0_last        <= ((in_cnt + 20'd1) == cfg_nof_re);
                            s0_sr[0]       <= s8_to_fp24(in_l0_re);
                            s0_si[0]       <= s8_to_fp24(in_l0_im);
                            if (cfg_nof_layers == 2'd2) begin
                                s0_sr[1] <= s8_to_fp24(in_l1_re);
                                s0_si[1] <= s8_to_fp24(in_l1_im);
                            end else begin
                                s0_sr[1] <= FP24_ZERO;
                                s0_si[1] <= FP24_ZERO;
                            end
                            in_cnt         <= in_cnt + 20'd1;
                            in_last_seen_q <= in_last;
                        end else begin
                            s0_vld  <= 1'b0;
                            s0_last <= 1'b0;
                        end

                        // Pipeline control shift register (stages 1..12)
                        v_sr <= {v_sr[10:0], s0_vld};
                        l_sr <= {l_sr[10:0], s0_last};

                        // Stage 13: output BF16 pack
                        out_valid <= v_sr[11];
                        out_last  <= l_sr[11];
                        for (int p = 0; p < 4; p++) begin
                            if (p < int'(cfg_nof_ports)) begin
                                out_p_re_bf16[p] <= fp24_to_bf16(acc_r[p]);
                                out_p_im_bf16[p] <= fp24_to_bf16(acc_i[p]);
                            end else begin
                                out_p_re_bf16[p] <= 16'd0;
                                out_p_im_bf16[p] <= 16'd0;
                            end
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
