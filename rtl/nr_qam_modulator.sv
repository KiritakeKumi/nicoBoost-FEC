// SPDX-License-Identifier: GPL-3.0-only
// nicoBoost-FEC Phase 5A — TS 38.211 Gold Scrambler + QPSK/16/64/256QAM ci8_t Modulator
// Clean-room portable SystemVerilog (Vivado XSim + Quartus Prime Pro 26.3, 0 DSPs, 250 MHz).
// Fuses directly onto nr_ldpc_encode_chain (BIT_ORDER_MSB_IN_BYTE=1, 256-bit AXI-Stream).
// Processes 8 symbols/step (chunk_bits = 8*q_m in {16, 32, 48, 64}) -> 2 steps per 256-bit
// output beat (16 packed ci8_t symbols = {im_s8, re_s8}, little-endian, zero-padded tail).
`timescale 1ns/1ps

module nr_qam_modulator (
    input  logic         clk,
    input  logic         rst,
    input  logic         start,
    // Configuration (latched on start && !busy)
    input  logic [19:0]  e_bits,        // Total coded bits (>0, multiple of q_m)
    input  logic [3:0]   q_m,           // Modulation order: 2, 4, 6, 8
    input  logic         scram_en,      // 1 = apply 3GPP TS 38.211 Gold XOR
    input  logic [30:0]  c_init,        // Gold PRG seed
    input  logic [20:0]  scram_offset,  // Gold PRG bit offset
    // Input 256-bit AXI-Stream (MSB-first packed bits within each byte)
    input  logic         in_valid,
    output logic         in_ready,
    input  logic [255:0] in_data,
    input  logic         in_last,
    // Output 256-bit AXI-Stream (16 packed ci8_t = {im_s8, re_s8}, little-endian)
    output logic         out_valid,
    input  logic         out_ready,
    output logic [255:0] out_data,
    output logic         out_last,
    // Status
    output logic         busy,
    output logic         done,
    output logic         error
);

    // ------------------------------------------------------------------------
    // Pure Helper Functions (0 DSPs, <= 3 LUT levels)
    // ------------------------------------------------------------------------

    // Unswizzle MSB-first-within-byte input word into flat LSB-first bit order:
    // flat[byte*8 + b] = in_data[byte*8 + (7 - b)]  (0 LUTs, pure wiring)
    function automatic logic [255:0] unswizzle_256(input logic [255:0] w);
        logic [255:0] r;
        for (int by = 0; by < 32; by++) begin
            for (int b = 0; b < 8; b++) begin
                r[by*8 + b] = w[by*8 + (7 - b)];
            end
        end
        return r;
    endfunction

    // Fast 20-bit divisibility-by-3 check (~3 LUT levels)
    function automatic logic is_div3_20b(input logic [19:0] val);
        logic [4:0] s;
        logic [3:0] r;
        s = 5'd0;
        for (int i = 0; i < 10; i++) begin
            s = s + {3'd0, val[2*i +: 2]};
        end
        r = {2'd0, s[1:0]} + {2'd0, s[3:2]} + {3'd0, s[4]};
        return (r == 4'd0) || (r == 4'd3) || (r == 4'd6) || (r == 4'd9);
    endfunction

    // Exact 1D PAM LUT matching OCUDU modulation_mapper_lut_impl.cpp::ci8_table
    // and software/nr_phy_phase5.py::QAM_CI8_TABLES (1 LUT level per output bit)
    function automatic logic signed [7:0] pam_map(
        input logic [3:0] qm,
        input logic [3:0] bits
    );
        case (qm)
            4'd2: begin
                // bits[0] = axis bit
                return bits[0] ? -8'sd1 : 8'sd1;
            end
            4'd4: begin
                // bits[1:0] = {b0, b1}
                case (bits[1:0])
                    2'd0: return  8'sd1;
                    2'd1: return  8'sd3;
                    2'd2: return -8'sd1;
                    2'd3: return -8'sd3;
                endcase
            end
            4'd6: begin
                // bits[2:0] = {b0, b1, b2}
                case (bits[2:0])
                    3'd0: return  8'sd3;
                    3'd1: return  8'sd1;
                    3'd2: return  8'sd5;
                    3'd3: return  8'sd7;
                    3'd4: return -8'sd3;
                    3'd5: return -8'sd1;
                    3'd6: return -8'sd5;
                    3'd7: return -8'sd7;
                endcase
            end
            default: begin
                // q_m == 8: bits[3:0] = {b0, b1, b2, b3}
                case (bits)
                    4'd0:  return  8'sd5;
                    4'd1:  return  8'sd7;
                    4'd2:  return  8'sd3;
                    4'd3:  return  8'sd1;
                    4'd4:  return  8'sd11;
                    4'd5:  return  8'sd9;
                    4'd6:  return  8'sd13;
                    4'd7:  return  8'sd15;
                    4'd8:  return -8'sd5;
                    4'd9:  return -8'sd7;
                    4'd10: return -8'sd3;
                    4'd11: return -8'sd1;
                    4'd12: return -8'sd11;
                    4'd13: return -8'sd9;
                    4'd14: return -8'sd13;
                    4'd15: return -8'sd15;
                endcase
            end
        endcase
    endfunction

    // ------------------------------------------------------------------------
    // State & Configuration Registers
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] {
        ST_IDLE  = 2'd0,
        ST_INIT  = 2'd1,
        ST_RUN   = 2'd2,
        ST_FLUSH = 2'd3
    } state_t;

    state_t      state;
    logic [19:0] e_bits_reg;
    logic [3:0]  qm_reg;
    logic        scram_en_reg;
    logic [30:0] c_init_reg;
    logic [20:0] scram_off_reg;

    // Derived step geometry (from qm_reg)
    logic [3:0]  chunk_words;   // 16-bit words per 8-symbol step: 1, 2, 3, 4
    logic [6:0]  chunk_bits;    // Bits per 8-symbol step: 16, 32, 48, 64

    // Input 256-bit beat reservoir (304 bits = 19 x 16-bit words; max fill = 3 + 16 = 19)
    logic [303:0] in_buf;       // No reset (wide datapath)
    logic [4:0]   in_words;     // 0..19 valid 16-bit words in in_buf
    logic [12:0]  in_beats_rem; // Remaining 256-bit beats to accept from upstream
    logic [19:0]  rem_bits;     // Remaining coded bits to modulate

    // Output half-beat packing state
    logic         half_sel;     // 0 = writing out_data[127:0], 1 = writing out_data[255:128]

    // ------------------------------------------------------------------------
    // TS 38.211 Gold PRG (OUT_BITS = 64 -> <= 3 LUT levels) + 1-deep stage + 128b reservoir
    // ------------------------------------------------------------------------
    logic        gold_init_valid;
    logic        gold_ready;
    logic        gold_ready_q;
    logic        gold_step_en;
    logic [63:0] gold_seq_bits;

    nr_gold_prg #(
        .OUT_BITS(64)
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

    logic [63:0]  gold_q_data;    // Registered 64-bit Gold output stage
    logic         gold_q_valid;
    logic [127:0] gold_buf;       // 8 x 16-bit Gold bit reservoir
    logic [3:0]   gold_cnt_16;    // 0..8 valid 16-bit words in gold_buf

    // ------------------------------------------------------------------------
    // Combinational Control & 8-Symbol Mapper
    // ------------------------------------------------------------------------
    logic        cfg_qm_ok;
    logic        cfg_e_ok;
    logic        cfg_ok;

    logic        need_in_beat;
    logic        in_fire;
    logic        can_write_out;
    logic        gold_have;
    logic        do_step;
    logic        is_last_step;
    logic [3:0]  step_sym_cnt;   // 1..8 valid symbols in this step

    logic [63:0] step_bits;
    logic [127:0] step_syms;

    logic [3:0]  gold_cnt_after;
    logic        gold_pop;
    logic [127:0] gold_buf_shifted;
    logic [127:0] gold_buf_next;
    logic [3:0]  gold_cnt_next;

    // Suppress unused-input lint on in_last (exact framing uses e_bits)
    logic        unused_in_last;
    assign unused_in_last = in_last;

    // Separate continuous assigns for clean sensitivity (no shared always_comb with u_gold)
    assign cfg_qm_ok = (qm_reg == 4'd2) || (qm_reg == 4'd4) ||
                       (qm_reg == 4'd6) || (qm_reg == 4'd8);
    always_comb begin
        case (qm_reg)
            4'd2:    cfg_e_ok = (e_bits_reg != 20'd0) && (e_bits_reg[0] == 1'b0);
            4'd4:    cfg_e_ok = (e_bits_reg != 20'd0) && (e_bits_reg[1:0] == 2'd0);
            4'd6:    cfg_e_ok = (e_bits_reg != 20'd0) && (e_bits_reg[0] == 1'b0) && is_div3_20b(e_bits_reg);
            4'd8:    cfg_e_ok = (e_bits_reg != 20'd0) && (e_bits_reg[2:0] == 3'd0);
            default: cfg_e_ok = 1'b0;
        endcase
    end
    assign cfg_ok          = cfg_qm_ok && cfg_e_ok;
    assign chunk_words     = {1'b0, qm_reg[3:1]}; // 1, 2, 3, 4
    assign chunk_bits      = {qm_reg, 3'b000};    // 16, 32, 48, 64
    assign gold_init_valid = (state == ST_INIT) && cfg_ok && scram_en_reg;

    assign need_in_beat    = (state == ST_RUN) && (in_beats_rem != 13'd0) && (in_words < {1'b0, chunk_words});
    assign in_ready        = need_in_beat;
    assign in_fire         = in_valid && in_ready;

    assign can_write_out   = (!out_valid) || out_ready;
    assign gold_have       = (!scram_en_reg) || (gold_cnt_16 >= chunk_words);
    assign do_step         = (state == ST_RUN) && (!need_in_beat) && can_write_out && gold_have;
    assign is_last_step    = (rem_bits <= {13'd0, chunk_bits});

    assign gold_cnt_after  = gold_cnt_16 - (do_step ? chunk_words : 4'd0);
    assign gold_pop        = (state == ST_RUN) && scram_en_reg && gold_q_valid && (gold_cnt_after <= 4'd4);
    assign gold_step_en    = (state == ST_RUN) && scram_en_reg && gold_ready_q && (!gold_q_valid || gold_pop);
    assign busy            = (state != ST_IDLE);

    // 8-symbol parallel mapper & Gold reservoir next-state combinational logic
    always_comb begin
        // Number of valid symbols in this step (1..8)
        if (!is_last_step) begin
            step_sym_cnt = 4'd8;
        end else begin
            case (qm_reg)
                4'd2:    step_sym_cnt = rem_bits[4:1];
                4'd4:    step_sym_cnt = rem_bits[5:2];
                4'd8:    step_sym_cnt = rem_bits[6:3];
                default: begin
                    // q_m == 6: rem_bits in {6, 12, 18, 24, 30, 36, 42, 48}
                    case (rem_bits[5:0])
                        6'd6:    step_sym_cnt = 4'd1;
                        6'd12:   step_sym_cnt = 4'd2;
                        6'd18:   step_sym_cnt = 4'd3;
                        6'd24:   step_sym_cnt = 4'd4;
                        6'd30:   step_sym_cnt = 4'd5;
                        6'd36:   step_sym_cnt = 4'd6;
                        6'd42:   step_sym_cnt = 4'd7;
                        default: step_sym_cnt = 4'd8;
                    endcase
                end
            endcase
        end

        // Scramble up to 64 bits and map 8 symbols in parallel
        step_bits = scram_en_reg ? (in_buf[63:0] ^ gold_buf[63:0]) : in_buf[63:0];
        step_syms = 128'd0;
        for (int s = 0; s < 8; s++) begin
            logic [3:0] b_re, b_im;
            logic signed [7:0] re_v, im_v;
            b_re = 4'd0;
            b_im = 4'd0;
            case (qm_reg)
                4'd2: begin
                    b_re = {3'd0, step_bits[s*2 + 0]};
                    b_im = {3'd0, step_bits[s*2 + 1]};
                end
                4'd4: begin
                    b_re = {2'd0, step_bits[s*4 + 0], step_bits[s*4 + 2]};
                    b_im = {2'd0, step_bits[s*4 + 1], step_bits[s*4 + 3]};
                end
                4'd6: begin
                    b_re = {1'b0, step_bits[s*6 + 0], step_bits[s*6 + 2], step_bits[s*6 + 4]};
                    b_im = {1'b0, step_bits[s*6 + 1], step_bits[s*6 + 3], step_bits[s*6 + 5]};
                end
                default: begin
                    b_re = {step_bits[s*8 + 0], step_bits[s*8 + 2], step_bits[s*8 + 4], step_bits[s*8 + 6]};
                    b_im = {step_bits[s*8 + 1], step_bits[s*8 + 3], step_bits[s*8 + 5], step_bits[s*8 + 7]};
                end
            endcase
            re_v = pam_map(qm_reg, b_re);
            im_v = pam_map(qm_reg, b_im);
            if (s < int'(step_sym_cnt)) begin
                step_syms[s*16 +: 8]     = re_v;
                step_syms[s*16 + 8 +: 8] = im_v;
            end else begin
                step_syms[s*16 +: 16]    = 16'd0;
            end
        end
    end

    always_comb begin
        if (do_step) begin
            case (chunk_words)
                4'd1:    gold_buf_shifted = {16'd0, gold_buf[127:16]};
                4'd2:    gold_buf_shifted = {32'd0, gold_buf[127:32]};
                4'd3:    gold_buf_shifted = {48'd0, gold_buf[127:48]};
                default: gold_buf_shifted = {64'd0, gold_buf[127:64]};
            endcase
        end else begin
            gold_buf_shifted = gold_buf;
        end

        gold_buf_next = gold_buf_shifted;
        if (gold_pop) begin
            case (gold_cnt_after)
                4'd0:    gold_buf_next[63:0]   = gold_q_data;
                4'd1:    gold_buf_next[79:16]  = gold_q_data;
                4'd2:    gold_buf_next[95:32]  = gold_q_data;
                4'd3:    gold_buf_next[111:48] = gold_q_data;
                default: gold_buf_next[127:64] = gold_q_data;
            endcase
            gold_cnt_next = gold_cnt_after + 4'd4;
        end else begin
            gold_cnt_next = gold_cnt_after;
        end
    end

    // ------------------------------------------------------------------------
    // Sequential Control & Datapath Registers
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state         <= ST_IDLE;
            e_bits_reg    <= 20'd0;
            qm_reg        <= 4'd2;
            scram_en_reg  <= 1'b0;
            c_init_reg    <= 31'd0;
            scram_off_reg <= 21'd0;
            in_words      <= 5'd0;
            in_beats_rem  <= 13'd0;
            rem_bits      <= 20'd0;
            half_sel      <= 1'b0;
            out_valid     <= 1'b0;
            out_last      <= 1'b0;
            gold_ready_q  <= 1'b0;
            gold_q_valid  <= 1'b0;
            gold_cnt_16   <= 4'd0;
            done          <= 1'b0;
            error         <= 1'b0;
        end else begin
            done  <= 1'b0;
            error <= 1'b0;

            case (state)
                ST_IDLE: begin
                    out_valid <= 1'b0;
                    out_last  <= 1'b0;
                    if (start) begin
                        e_bits_reg    <= e_bits;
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
                        logic [19:0] e_m1;
                        e_m1 = e_bits_reg - 20'd1;
                        rem_bits     <= e_bits_reg;
                        in_beats_rem <= {1'b0, e_m1[19:8]} + 13'd1;
                        in_words     <= 5'd0;
                        half_sel     <= 1'b0;
                        out_valid    <= 1'b0;
                        out_last     <= 1'b0;
                        gold_ready_q <= 1'b0;
                        gold_q_valid <= 1'b0;
                        gold_cnt_16  <= 4'd0;
                        state        <= ST_RUN;
                    end
                end

                ST_RUN: begin
                    gold_ready_q <= gold_ready;
                    // Gold 1-deep output stage & reservoir
                    if (gold_step_en) begin
                        gold_q_valid <= 1'b1;
                    end else if (gold_pop) begin
                        gold_q_valid <= 1'b0;
                    end
                    gold_cnt_16 <= gold_cnt_next;

                    // Input beat load or step shift
                    if (in_fire) begin
                        in_words     <= in_words + 5'd16;
                        in_beats_rem <= in_beats_rem - 13'd1;
                    end else if (do_step) begin
                        if (is_last_step) begin
                            rem_bits <= 20'd0;
                            in_words <= 5'd0;
                        end else begin
                            rem_bits <= rem_bits - {13'd0, chunk_bits};
                            in_words <= in_words - {1'b0, chunk_words};
                        end
                    end

                    // Output 256-bit beat assembly
                    if (do_step) begin
                        if (!half_sel) begin
                            if (is_last_step) begin
                                out_valid <= 1'b1;
                                out_last  <= 1'b1;
                                half_sel  <= 1'b0;
                                state     <= ST_FLUSH;
                            end else begin
                                out_valid <= 1'b0;
                                out_last  <= 1'b0;
                                half_sel  <= 1'b1;
                            end
                        end else begin
                            out_valid <= 1'b1;
                            out_last  <= is_last_step;
                            half_sel  <= 1'b0;
                            if (is_last_step) begin
                                state <= ST_FLUSH;
                            end
                        end
                    end else if (out_valid && out_ready) begin
                        out_valid <= 1'b0;
                        out_last  <= 1'b0;
                    end
                end

                ST_FLUSH: begin
                    if (out_valid && out_ready) begin
                        out_valid <= 1'b0;
                        out_last  <= 1'b0;
                        done      <= 1'b1;
                        state     <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // Wide datapath registers (no synchronous reset for clean Arria 10 routing)
    always_ff @(posedge clk) begin
        if (gold_step_en) begin
            gold_q_data <= gold_seq_bits;
        end
        if (state == ST_RUN) begin
            gold_buf <= gold_buf_next;
            if (in_fire) begin
                logic [255:0] unsw;
                unsw = unswizzle_256(in_data);
                case (in_words[1:0])
                    2'd0: in_buf[255:0]  <= unsw;
                    2'd1: in_buf[271:16] <= unsw;
                    2'd2: in_buf[287:32] <= unsw;
                    2'd3: in_buf[303:48] <= unsw;
                endcase
            end else if (do_step && !is_last_step) begin
                case (chunk_words)
                    4'd1:    in_buf <= {16'd0, in_buf[303:16]};
                    4'd2:    in_buf <= {32'd0, in_buf[303:32]};
                    4'd3:    in_buf <= {48'd0, in_buf[303:48]};
                    default: in_buf <= {64'd0, in_buf[303:64]};
                endcase
            end

            if (do_step) begin
                if (!half_sel) begin
                    out_data[127:0] <= step_syms;
                    if (is_last_step) begin
                        out_data[255:128] <= 128'd0;
                    end
                end else begin
                    out_data[255:128] <= step_syms;
                end
            end
        end
    end

endmodule
