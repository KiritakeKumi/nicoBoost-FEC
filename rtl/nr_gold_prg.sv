// SPDX-License-Identifier: GPL-3.0-only
// nicoBoost-FEC Phase 5 — TS 38.211 §5.2.1 Gold Sequence Generator with GF(2) Fast-Advance
// Clean-room portable SystemVerilog (Vivado XSim + Quartus Prime Pro 26.3, 0 DSPs).
// Computes exact x1/x2 states at (1600 + bit_offset) via 2-stage pipelined GF(2) jump
// (<= 3 LUT levels per stage @ 250 MHz Arria 10), then steps OUT_BITS (e.g., 2, 8, 64)
// bits per clock cycle with seq_bits[0] = earliest bit c(n).
`timescale 1ns/1ps

module nr_gold_prg #(
    parameter int OUT_BITS = 64
) (
    input  logic                clk,
    input  logic                rst,
    input  logic                init_valid,
    input  logic [30:0]         c_init,
    input  logic [20:0]         bit_offset,
    output logic                ready,
    input  logic                step_en,
    output logic [OUT_BITS-1:0] seq_bits
);
    `include "nr_gold_tables.svh"

    typedef enum logic [1:0] {
        ST_IDLE   = 2'd0,
        ST_JUMP_A = 2'd1,
        ST_JUMP_B = 2'd2,
        ST_RUN    = 2'd3
    } state_t;

    state_t      state;
    logic [30:0] x1_reg;
    logic [30:0] x2_reg;
    logic [20:0] off_reg;
    logic [4:0]  jump_idx;

    // 2-stage jump group registers (breaks 21-way jump matrix mux into 4-way + 6-way -> <=3 LUTs)
    logic [30:0] grp_x1 [0:5];
    logic [30:0] grp_x2 [0:5];

    // Combinational OUT_BITS output sequence & flattened next-state transition
    logic [30:0]         x1_next;
    logic [30:0]         x2_next;
    logic [OUT_BITS-1:0] seq_comb;

    always_comb begin
        logic [30:0] s1, s2;
        s1 = x1_reg;
        s2 = x2_reg;
        for (int k = 0; k < OUT_BITS; k++) begin
            logic f1, f2;
            seq_comb[k] = s1[0] ^ s2[0];
            f1 = s1[3] ^ s1[0];
            f2 = s2[3] ^ s2[2] ^ s2[1] ^ s2[0];
            s1 = {f1, s1[30:1]};
            s2 = {f2, s2[30:1]};
        end
        seq_bits = seq_comb;

        // Use algebraically flattened GF(2) transition matrix for power-of-2 OUT_BITS
        // (e.g., OUT_BITS=64: x1 max 4-bit XOR = 1 LUT, x2 max 7-bit XOR = 2 LUTs)
        if      (OUT_BITS == 1)   begin x1_next = gold_jump_x1(5'd0, x1_reg); x2_next = gold_jump_x2(5'd0, x2_reg); end
        else if (OUT_BITS == 2)   begin x1_next = gold_jump_x1(5'd1, x1_reg); x2_next = gold_jump_x2(5'd1, x2_reg); end
        else if (OUT_BITS == 4)   begin x1_next = gold_jump_x1(5'd2, x1_reg); x2_next = gold_jump_x2(5'd2, x2_reg); end
        else if (OUT_BITS == 8)   begin x1_next = gold_jump_x1(5'd3, x1_reg); x2_next = gold_jump_x2(5'd3, x2_reg); end
        else if (OUT_BITS == 16)  begin x1_next = gold_jump_x1(5'd4, x1_reg); x2_next = gold_jump_x2(5'd4, x2_reg); end
        else if (OUT_BITS == 32)  begin x1_next = gold_jump_x1(5'd5, x1_reg); x2_next = gold_jump_x2(5'd5, x2_reg); end
        else if (OUT_BITS == 64)  begin x1_next = gold_jump_x1(5'd6, x1_reg); x2_next = gold_jump_x2(5'd6, x2_reg); end
        else if (OUT_BITS == 128) begin x1_next = gold_jump_x1(5'd7, x1_reg); x2_next = gold_jump_x2(5'd7, x2_reg); end
        else if (OUT_BITS == 256) begin x1_next = gold_jump_x1(5'd8, x1_reg); x2_next = gold_jump_x2(5'd8, x2_reg); end
        else                      begin x1_next = s1;                         x2_next = s2;                         end
    end

    // Selected jump result from Stage B (6-to-1 mux on registered group outputs -> 2 LUTs)
    logic [30:0] jump_x1_sel;
    logic [30:0] jump_x2_sel;

    always_comb begin
        case (jump_idx[4:2])
            3'd0:    begin jump_x1_sel = grp_x1[0]; jump_x2_sel = grp_x2[0]; end
            3'd1:    begin jump_x1_sel = grp_x1[1]; jump_x2_sel = grp_x2[1]; end
            3'd2:    begin jump_x1_sel = grp_x1[2]; jump_x2_sel = grp_x2[2]; end
            3'd3:    begin jump_x1_sel = grp_x1[3]; jump_x2_sel = grp_x2[3]; end
            3'd4:    begin jump_x1_sel = grp_x1[4]; jump_x2_sel = grp_x2[4]; end
            default: begin jump_x1_sel = grp_x1[5]; jump_x2_sel = grp_x2[5]; end
        endcase
    end

    assign ready = (state == ST_RUN);

    // Stage A: compute 6 x 4-way jump group candidates (<= 3 LUT levels from x1_reg/x2_reg)
    always_ff @(posedge clk) begin
        if (state == ST_JUMP_A && off_reg[0]) begin
            grp_x1[0] <= gold_jump_x1({3'd0, jump_idx[1:0]}, x1_reg);
            grp_x1[1] <= gold_jump_x1({3'd1, jump_idx[1:0]}, x1_reg);
            grp_x1[2] <= gold_jump_x1({3'd2, jump_idx[1:0]}, x1_reg);
            grp_x1[3] <= gold_jump_x1({3'd3, jump_idx[1:0]}, x1_reg);
            grp_x1[4] <= gold_jump_x1({3'd4, jump_idx[1:0]}, x1_reg);
            grp_x1[5] <= gold_jump_x1(5'd20,                 x1_reg);

            grp_x2[0] <= gold_jump_x2({3'd0, jump_idx[1:0]}, x2_reg);
            grp_x2[1] <= gold_jump_x2({3'd1, jump_idx[1:0]}, x2_reg);
            grp_x2[2] <= gold_jump_x2({3'd2, jump_idx[1:0]}, x2_reg);
            grp_x2[3] <= gold_jump_x2({3'd3, jump_idx[1:0]}, x2_reg);
            grp_x2[4] <= gold_jump_x2({3'd4, jump_idx[1:0]}, x2_reg);
            grp_x2[5] <= gold_jump_x2(5'd20,                 x2_reg);
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state    <= ST_IDLE;
            x1_reg   <= 31'd0;
            x2_reg   <= 31'd0;
            off_reg  <= 21'd0;
            jump_idx <= 5'd0;
        end else if (init_valid) begin
            x1_reg   <= GOLD_X1_NC;
            x2_reg   <= gold_mul_m2_nc(c_init);
            off_reg  <= bit_offset;
            jump_idx <= 5'd0;
            state    <= (bit_offset == 21'd0) ? ST_RUN : ST_JUMP_A;
        end else begin
            case (state)
                ST_JUMP_A: begin
                    if (off_reg[0]) begin
                        // Group candidates latched into grp_x1/grp_x2; commit in ST_JUMP_B
                        state <= ST_JUMP_B;
                    end else begin
                        off_reg <= {1'b0, off_reg[20:1]};
                        if ((off_reg[20:1] == 20'd0) || (jump_idx == 5'd20)) begin
                            state <= ST_RUN;
                        end else begin
                            jump_idx <= jump_idx + 5'd1;
                        end
                    end
                end

                ST_JUMP_B: begin
                    x1_reg  <= jump_x1_sel;
                    x2_reg  <= jump_x2_sel;
                    off_reg <= {1'b0, off_reg[20:1]};
                    if ((off_reg[20:1] == 20'd0) || (jump_idx == 5'd20)) begin
                        state <= ST_RUN;
                    end else begin
                        jump_idx <= jump_idx + 5'd1;
                        state    <= ST_JUMP_A;
                    end
                end

                ST_RUN: begin
                    if (step_en) begin
                        x1_reg <= x1_next;
                        x2_reg <= x2_next;
                    end
                end

                default: ;
            endcase
        end
    end
endmodule
