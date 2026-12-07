// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// Full 3GPP TS 38.212 NR LDPC Code-Block Encode Chain (250+ MHz Arria 10)
//   [Optional CRC-24B Attach] -> [Filler Zero-Pad] -> [Full NR LDPC Encoder]
//   -> [2-Slot Skid Register Slice] -> [38.212 5.4.2 Rate Matcher / Bypass]
// ============================================================================
// Directly matches ABI v1 descriptor fields (bg, z, rv, e, ncb, n_filler, q_m,
// crc_req) so it plugs straight into hardware/ms1768-a10/pcie_fec/rtl/fec_ldpc_enc_worker.sv.
//
// Timing-Closure Highlights (Arria 10 250 MHz / 4.0 ns):
//   - Unconditional raw input port latching on `start` (0 combo logic on latch
//     enables); fast 1-cycle rejection for invalid Z / q_m / E / crc_req
//     (<=3 LUT levels) + 2-cycle registered geometry validation for filler/N_eff.
//   - 2-slot AXI-Stream skid register slice between u_enc.out_* and u_rm.in_*
//     (and top-level out_* in bypass mode), completely breaking forward
//     valid/data/last AND backward ready paths (`enc_out_ready = !skid_valid`).
//   - Zero synchronous reset on wide 256/280-bit datapath buffers.
// ============================================================================
module nr_ldpc_encode_chain #(
    parameter int DATA_WIDTH            = 256,
    parameter bit BIT_ORDER_MSB_IN_BYTE = 1'b0
) (
    input  logic                  clk,
    input  logic                  rst,
    // Control & ABI v1 descriptor fields (latched on start && !busy)
    input  logic                  start,
    input  logic                  basegraph,     // 1 = BG1, 0 = BG2
    input  logic [8:0]            z,             // Lifting size Z in {2..384}
    input  logic [1:0]            rv,            // Redundancy version 0..3
    input  logic [3:0]            q_m,           // Modulation order in {1, 2, 4, 6, 8}
    input  logic [19:0]           e,             // Rate-matched output bits E (>0)
    input  logic [14:0]           ncb,           // Circular buffer size (0 or >n_short*Z -> full)
    input  logic [13:0]           n_filler,      // Systematic filler (<NULL>) bit count
    input  logic [7:0]            crc_req,       // 0 = NONE, 1 = ATTACH_24B
    input  logic                  rm_bypass,     // 1 = bypass rate matcher (emit n_short*Z)
    // Input payload stream: (K - n_filler - (crc_attach ? 24 : 0)) bits, 256-bit beats
    input  logic                  in_valid,
    output logic                  in_ready,
    input  logic [DATA_WIDTH-1:0] in_data,
    // Output coded stream: E bits (or n_short*Z if rm_bypass=1), 256-bit beats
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

    function automatic logic is_valid_z(input logic [8:0] z_val);
        case (z_val)
            9'd2,  9'd4,  9'd8,  9'd16, 9'd32, 9'd64, 9'd128, 9'd256,
            9'd3,  9'd6,  9'd12, 9'd24, 9'd48, 9'd96, 9'd192, 9'd384,
            9'd5,  9'd10, 9'd20, 9'd40, 9'd80, 9'd160, 9'd320,
            9'd7,  9'd14, 9'd28, 9'd56, 9'd112, 9'd224,
            9'd9,  9'd18, 9'd36, 9'd72, 9'd144, 9'd288,
            9'd11, 9'd22, 9'd44, 9'd88, 9'd176, 9'd352,
            9'd13, 9'd26, 9'd52, 9'd104, 9'd208,
            9'd15, 9'd30, 9'd60, 9'd120, 9'd240: is_valid_z = 1'b1;
            default:                             is_valid_z = 1'b0;
        endcase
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

    function automatic logic [DW-1:0] make_mask256(input logic [7:0] nbits);
        logic [DW-1:0] m;
        for (int i = 0; i < DW; i++) begin
            m[i] = (i < int'(nbits));
        end
        return m;
    endfunction

    function automatic logic [23:0] bitrev24(input logic [23:0] v);
        logic [23:0] r;
        for (int i = 0; i < 24; i++) begin
            r[i] = v[23 - i];
        end
        return r;
    endfunction

    // Latched configuration (unconditionally latched on start)
    logic        bg_reg;
    logic [8:0]  z_reg;
    logic [1:0]  rv_reg;
    logic [3:0]  qm_reg;
    logic [19:0] e_reg;
    logic [14:0] ncb_reg;
    logic [13:0] n_filler_reg;
    logic [7:0]  crc_req_reg;
    logic        rm_bypass_in_reg;
    logic        crc_attach_reg;
    logic        bypass_rm_reg;

    // ------------------------------------------------------------------------
    // Submodule Interconnect Signals (internal buses are pure LSB-first)
    // ------------------------------------------------------------------------
    logic          enc_start;
    logic          enc_in_valid;
    logic          enc_in_ready;
    logic [DW-1:0] enc_in_data;
    logic          enc_out_valid;
    logic          enc_out_ready;
    logic [DW-1:0] enc_out_data;
    logic          enc_out_last;
    logic          enc_busy;
    logic          enc_done;
    logic          enc_error;

    logic          rm_start;
    logic          rm_in_valid;
    logic          rm_in_ready;
    logic [DW-1:0] rm_in_data;
    logic          rm_out_valid;
    logic          rm_out_ready;
    logic [DW-1:0] rm_out_data;
    logic          rm_out_last;
    logic          rm_busy;
    logic          rm_done;
    logic          rm_error;

    logic          crc_init;
    logic          crc_in_valid;
    logic [63:0]   crc_in_data;
    logic [6:0]    crc_in_bits;
    logic          crc_in_last;
    logic          crc_valid;
    logic [23:0]   crc_out;

    // ------------------------------------------------------------------------
    // Submodule Instances
    // ------------------------------------------------------------------------
    nr_crc24b #(.DATA_WIDTH(64)) u_crc24b (
        .clk          (clk),
        .rst          (rst),
        .init         (crc_init),
        .in_valid     (crc_in_valid),
        .in_data      (crc_in_data),
        .in_bit_count (crc_in_bits),
        .in_last      (crc_in_last),
        .crc_valid    (crc_valid),
        .crc_out      (crc_out)
    );

    nr_ldpc_encoder_full #(
        .DATA_WIDTH(DW),
        .BIT_ORDER_MSB_IN_BYTE(1'b0)
    ) u_enc (
        .clk       (clk),
        .rst       (rst),
        .start     (enc_start),
        .basegraph (bg_reg),
        .z         (z_reg),
        .in_valid  (enc_in_valid),
        .in_ready  (enc_in_ready),
        .in_data   (enc_in_data),
        .out_valid (enc_out_valid),
        .out_ready (enc_out_ready),
        .out_data  (enc_out_data),
        .out_last  (enc_out_last),
        .busy      (enc_busy),
        .done      (enc_done),
        .error     (enc_error)
    );

    nr_rate_matcher #(
        .DATA_WIDTH(DW),
        .BIT_ORDER_MSB_IN_BYTE(1'b0)
    ) u_rm (
        .clk       (clk),
        .rst       (rst),
        .start     (rm_start),
        .basegraph (bg_reg),
        .z         (z_reg),
        .rv        (rv_reg),
        .q_m       (qm_reg),
        .e         (e_reg),
        .ncb       (ncb_reg),
        .n_filler  (n_filler_reg),
        .in_valid  (rm_in_valid),
        .in_ready  (rm_in_ready),
        .in_data   (rm_in_data),
        .out_valid (rm_out_valid),
        .out_ready (rm_out_ready),
        .out_data  (rm_out_data),
        .out_last  (rm_out_last),
        .busy      (rm_busy),
        .done      (rm_done),
        .error     (rm_error)
    );

    // ------------------------------------------------------------------------
    // Front-End Feeder & Top-Level Control FSM
    // ------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE        = 4'd0,
        ST_VAL0        = 4'd1,
        ST_VAL1        = 4'd2,
        ST_VAL2        = 4'd3,
        ST_KICK        = 4'd4,
        ST_PASS_NO_CRC = 4'd5,
        ST_CRC_ACCEPT  = 4'd6,
        ST_CRC_FEED    = 4'd7,
        ST_CRC_WAIT    = 4'd8,
        ST_CRC_SHIFT0  = 4'd9,
        ST_CRC_SHIFT1  = 4'd10,
        ST_CRC_EMIT0   = 4'd11,
        ST_CRC_EMIT1   = 4'd12,
        ST_PAD_ZERO    = 4'd13,
        ST_WAIT_DONE   = 4'd14
    } state_t;

    state_t state;

    // Registered validation & geometry intermediates (ST_VAL0..ST_VAL2)
    logic [13:0] k_bits_reg;
    logic [14:0] n_short_reg;
    logic [14:0] sys_short_reg;
    logic [14:0] ncb_eff_reg;
    logic [14:0] f0_raw_reg;
    logic [13:0] k_prime_reg;
    logic        val_filler_ok;
    logic [13:0] payload_bits_reg;
    logic [5:0]  payload_beats_total;
    logic [5:0]  payload_beats_rcvd;
    logic [5:0]  enc_beats_total;
    logic [5:0]  enc_beats_sent;
    logic [7:0]  tail_off_reg;
    logic        tail_straddle_reg;

    // CRC feeder state
    logic [DW-1:0]  crc_word_buf;     // No reset
    logic [DW-1:0]  tail_masked_buf;  // No reset
    logic [279:0]   crc_shift_buf;    // No reset
    logic [279:0]   tail_merge_buf;   // No reset
    logic [23:0]    crc_lsb_reg;
    logic [8:0]     beat_bits_rem;
    logic [1:0]     crc_chunk_idx;
    logic           crc_first_chunk;
    logic           beat_is_last_payload;
    logic           beat_fwd_pending;
    logic           crc_done_for_beat;
    logic           crc_captured;

    // 2-slot AXI-Stream skid register slice on u_enc.out_*
    // Completely breaks forward valid/data/last AND backward ready paths!
    logic          s0_valid;
    logic          s0_last;
    logic [DW-1:0] s0_data;           // No reset
    logic          skid_valid;
    logic          skid_last;
    logic [DW-1:0] skid_data;         // No reset

    // Combinational helpers
    logic        fast_z_ok;
    logic        fast_crc_ok;
    logic        fast_qm_ok;
    logic        fast_e_ok;
    logic        fast_ok;
    logic [14:0] val2_f0;
    logic [14:0] val2_f1;
    logic [14:0] val2_n_eff;

    logic [DW-1:0] in_word_swizzled;
    logic [DW-1:0] pass_masked_word;

    logic          up_fire;
    logic          dn_ready;
    logic          dn_fire;

    always_comb begin
        // Shallow 1-cycle fast validation (<=3 LUT levels) — gates ONLY state/error,
        // NEVER the raw input port latches!
        fast_z_ok   = is_valid_z(z);
        fast_crc_ok = (crc_req == 8'd0) || (crc_req == 8'd1);
        fast_qm_ok  = (q_m == 4'd1) || (q_m == 4'd2) || (q_m == 4'd4) || (q_m == 4'd6) || (q_m == 4'd8);
        case (q_m)
            4'd2:    fast_e_ok = (e != 20'd0) && (e[0] == 1'b0);
            4'd4:    fast_e_ok = (e != 20'd0) && (e[1:0] == 2'd0);
            4'd6:    fast_e_ok = (e != 20'd0) && (e[0] == 1'b0) && is_div3_20b(e);
            4'd8:    fast_e_ok = (e != 20'd0) && (e[2:0] == 3'd0);
            default: fast_e_ok = (e != 20'd0);
        endcase
        fast_ok = fast_z_ok && fast_crc_ok && (rm_bypass || (fast_qm_ok && fast_e_ok));

        // Registered ST_VAL2 geometry helper
        val2_f0    = (f0_raw_reg > ncb_eff_reg) ? ncb_eff_reg : f0_raw_reg;
        val2_f1    = (sys_short_reg > ncb_eff_reg) ? ncb_eff_reg : sys_short_reg;
        val2_n_eff = ncb_eff_reg - (val2_f1 - val2_f0);

        // Input swizzle & mask for no-CRC pass-through
        in_word_swizzled = swizzle_word(in_data);
        if (((payload_beats_rcvd + 6'd1) == payload_beats_total) && (tail_off_reg != 8'd0)) begin
            pass_masked_word = in_word_swizzled & make_mask256(tail_off_reg);
        end else begin
            pass_masked_word = in_word_swizzled;
        end

        // Status
        busy = (state != ST_IDLE);

        // Input handshake
        in_ready = 1'b0;
        if (state == ST_PASS_NO_CRC) begin
            in_ready = enc_in_ready;
        end else if (state == ST_CRC_ACCEPT) begin
            in_ready = 1'b1;
        end

        // Encoder input mux
        enc_in_valid = 1'b0;
        enc_in_data  = 256'd0;
        case (state)
            ST_PASS_NO_CRC: begin
                enc_in_valid = in_valid;
                enc_in_data  = pass_masked_word;
            end
            ST_CRC_FEED: begin
                enc_in_valid = beat_fwd_pending;
                enc_in_data  = crc_word_buf;
            end
            ST_CRC_EMIT0: begin
                enc_in_valid = 1'b1;
                enc_in_data  = tail_merge_buf[DW-1:0];
            end
            ST_CRC_EMIT1: begin
                enc_in_valid = 1'b1;
                enc_in_data  = {232'd0, tail_merge_buf[279:256]};
            end
            ST_PAD_ZERO: begin
                enc_in_valid = 1'b1;
                enc_in_data  = 256'd0;
            end
            default: begin end
        endcase

        // 2-slot skid register slice handshakes on u_enc.out_*
        enc_out_ready = !skid_valid; // Single FF -> 0 combo levels into u_enc!
        up_fire       = enc_out_valid && enc_out_ready;
        dn_ready      = bypass_rm_reg ? out_ready : rm_in_ready;
        dn_fire       = s0_valid && dn_ready;

        // Registered slice output -> RM or Top Output
        if (bypass_rm_reg) begin
            rm_in_valid  = 1'b0;
            rm_in_data   = 256'd0;
            rm_out_ready = 1'b1;
            out_valid    = s0_valid;
            out_data     = swizzle_word(s0_data);
            out_last     = s0_last;
        end else begin
            rm_in_valid  = s0_valid;
            rm_in_data   = s0_data;
            rm_out_ready = out_ready;
            out_valid    = rm_out_valid;
            out_data     = swizzle_word(rm_out_data);
            out_last     = rm_out_last;
        end
    end

    // ------------------------------------------------------------------------
    // Wide Datapath Buffers (no synchronous reset -> clean Arria 10 timing)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (state == ST_CRC_ACCEPT && in_valid && in_ready) begin
            crc_word_buf <= in_word_swizzled;
        end
        if (state == ST_CRC_SHIFT0) begin
            tail_masked_buf <= (tail_off_reg == 8'd0) ? 256'd0 : (crc_word_buf & make_mask256(tail_off_reg));
            crc_shift_buf   <= {256'd0, crc_lsb_reg} << {tail_off_reg[7:4], 4'd0};
        end
        if (state == ST_CRC_SHIFT1) begin
            tail_merge_buf  <= {24'd0, tail_masked_buf} | (crc_shift_buf << tail_off_reg[3:0]);
        end

        // 2-slot skid register slice data registers
        if (dn_fire) begin
            if (skid_valid) begin
                s0_data <= skid_data;
                s0_last <= skid_last;
            end else if (up_fire) begin
                s0_data <= enc_out_data;
                s0_last <= enc_out_last;
            end
        end else if (up_fire) begin
            if (!s0_valid) begin
                s0_data <= enc_out_data;
                s0_last <= enc_out_last;
            end else begin
                skid_data <= enc_out_data;
                skid_last <= enc_out_last;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Main Control FSM & Skid Slice Valid Control
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state                <= ST_IDLE;
            done                 <= 1'b0;
            error                <= 1'b0;
            enc_start            <= 1'b0;
            rm_start             <= 1'b0;
            crc_init             <= 1'b0;
            crc_in_valid         <= 1'b0;
            crc_in_data          <= 64'd0;
            crc_in_bits          <= 7'd0;
            crc_in_last          <= 1'b0;
            bg_reg               <= 1'b1;
            z_reg                <= 9'd2;
            rv_reg               <= 2'd0;
            qm_reg               <= 4'd1;
            e_reg                <= 20'd0;
            ncb_reg              <= 15'd0;
            n_filler_reg         <= 14'd0;
            crc_req_reg          <= 8'd0;
            rm_bypass_in_reg     <= 1'b0;
            crc_attach_reg       <= 1'b0;
            bypass_rm_reg        <= 1'b0;
            k_bits_reg           <= 14'd0;
            n_short_reg          <= 15'd0;
            sys_short_reg        <= 15'd0;
            ncb_eff_reg          <= 15'd0;
            f0_raw_reg           <= 15'd0;
            k_prime_reg          <= 14'd0;
            val_filler_ok        <= 1'b0;
            payload_bits_reg     <= 14'd0;
            payload_beats_total  <= 6'd0;
            payload_beats_rcvd   <= 6'd0;
            enc_beats_total      <= 6'd0;
            enc_beats_sent       <= 6'd0;
            tail_off_reg         <= 8'd0;
            tail_straddle_reg    <= 1'b0;
            crc_lsb_reg          <= 24'd0;
            beat_bits_rem        <= 9'd0;
            crc_chunk_idx        <= 2'd0;
            crc_first_chunk      <= 1'b0;
            beat_is_last_payload <= 1'b0;
            beat_fwd_pending     <= 1'b0;
            crc_done_for_beat    <= 1'b0;
            crc_captured         <= 1'b0;
            s0_valid             <= 1'b0;
            skid_valid           <= 1'b0;
        end else begin
            // Default single-cycle pulses
            done         <= 1'b0;
            enc_start    <= 1'b0;
            rm_start     <= 1'b0;
            crc_init     <= 1'b0;
            crc_in_valid <= 1'b0;
            crc_in_last  <= 1'b0;

            // Capture CRC-24B result whenever u_crc24b completes
            if (crc_valid) begin
                crc_lsb_reg  <= bitrev24(crc_out);
                crc_captured <= 1'b1;
            end

            // 2-slot skid register slice valid state update
            if (state == ST_KICK) begin
                s0_valid   <= 1'b0;
                skid_valid <= 1'b0;
            end else if (dn_fire) begin
                if (skid_valid) begin
                    s0_valid   <= 1'b1;
                    skid_valid <= 1'b0;
                end else if (up_fire) begin
                    s0_valid   <= 1'b1;
                end else begin
                    s0_valid   <= 1'b0;
                end
            end else if (up_fire) begin
                if (!s0_valid) begin
                    s0_valid   <= 1'b1;
                end else begin
                    skid_valid <= 1'b1;
                end
            end

            case (state)
                ST_IDLE: begin
                    if (start) begin
                        // Unconditionally latch raw input ports (0 combo logic on latch enables!)
                        bg_reg           <= basegraph;
                        z_reg            <= z;
                        rv_reg           <= rv;
                        qm_reg           <= q_m;
                        e_reg            <= e;
                        ncb_reg          <= ncb;
                        n_filler_reg     <= n_filler;
                        crc_req_reg      <= crc_req;
                        rm_bypass_in_reg <= rm_bypass;

                        // Fast 1-cycle rejection (<=3 LUT levels) for invalid Z/q_m/E/crc_req
                        if (!fast_ok) begin
                            error <= 1'b1;
                        end else begin
                            error <= 1'b0;
                            state <= ST_VAL0;
                        end
                    end
                end

                ST_VAL0: begin
                    crc_attach_reg <= (crc_req_reg == 8'd1);
                    if (bg_reg) begin
                        k_bits_reg    <= ({5'd0, z_reg} << 4) + ({5'd0, z_reg} << 2) + ({5'd0, z_reg} << 1); // 22*Z
                        n_short_reg   <= ({6'd0, z_reg} << 6) + ({6'd0, z_reg} << 1);                        // 66*Z
                        sys_short_reg <= ({6'd0, z_reg} << 4) + ({6'd0, z_reg} << 2);                        // 20*Z
                    end else begin
                        k_bits_reg    <= ({5'd0, z_reg} << 3) + ({5'd0, z_reg} << 1);                        // 10*Z
                        n_short_reg   <= ({6'd0, z_reg} << 5) + ({6'd0, z_reg} << 4) + ({6'd0, z_reg} << 1); // 50*Z
                        sys_short_reg <= ({6'd0, z_reg} << 3);                                               //  8*Z
                    end
                    state <= ST_VAL1;
                end

                ST_VAL1: begin
                    ncb_eff_reg   <= ((ncb_reg == 15'd0) || (ncb_reg > n_short_reg)) ? n_short_reg : ncb_reg;
                    f0_raw_reg    <= ({1'b0, n_filler_reg} >= sys_short_reg) ? 15'd0 : (sys_short_reg - {1'b0, n_filler_reg});
                    k_prime_reg   <= k_bits_reg - n_filler_reg;
                    val_filler_ok <= (n_filler_reg <= k_bits_reg) &&
                                     (!crc_attach_reg || ((k_bits_reg - n_filler_reg) >= 14'd24));
                    bypass_rm_reg <= rm_bypass_in_reg ||
                                     ((rv_reg == 2'd0) && (qm_reg == 4'd1) && (n_filler_reg == 14'd0) &&
                                      (e_reg == {5'd0, n_short_reg}) &&
                                      ((ncb_reg == 15'd0) || (ncb_reg >= n_short_reg)));
                    state         <= ST_VAL2;
                end

                ST_VAL2: begin
                    if (!val_filler_ok || (!bypass_rm_reg && (val2_n_eff == 15'd0))) begin
                        error <= 1'b1;
                        state <= ST_IDLE;
                    end else begin
                        logic [13:0] pbits;
                        pbits = crc_attach_reg ? (k_prime_reg - 14'd24) : k_prime_reg;

                        payload_bits_reg    <= pbits;
                        payload_beats_total <= (pbits + 14'd255) >> DW_LOG2;
                        payload_beats_rcvd  <= 6'd0;
                        enc_beats_total     <= (k_bits_reg + 14'd255) >> DW_LOG2;
                        enc_beats_sent      <= 6'd0;
                        tail_off_reg        <= pbits[7:0];
                        tail_straddle_reg   <= (pbits[7:0] > 8'd232);
                        crc_first_chunk     <= 1'b1;
                        crc_captured        <= 1'b0;
                        state               <= ST_KICK;
                    end
                end

                ST_KICK: begin
                    enc_start <= 1'b1;
                    if (!bypass_rm_reg) begin
                        rm_start <= 1'b1;
                    end
                    if (payload_beats_total == 6'd0) begin
                        if (crc_attach_reg) begin
                            crc_lsb_reg <= 24'd0;
                            state       <= ST_CRC_SHIFT0;
                        end else begin
                            state       <= ST_PAD_ZERO;
                        end
                    end else if (crc_attach_reg) begin
                        state <= ST_CRC_ACCEPT;
                    end else begin
                        state <= ST_PASS_NO_CRC;
                    end
                end

                ST_PASS_NO_CRC: begin
                    if (in_valid && in_ready) begin
                        payload_beats_rcvd <= payload_beats_rcvd + 6'd1;
                        enc_beats_sent     <= enc_beats_sent + 6'd1;
                        if ((payload_beats_rcvd + 6'd1) == payload_beats_total) begin
                            if ((enc_beats_sent + 6'd1) == enc_beats_total) begin
                                state <= ST_WAIT_DONE;
                            end else begin
                                state <= ST_PAD_ZERO;
                            end
                        end
                    end
                end

                ST_CRC_ACCEPT: begin
                    if (in_valid && in_ready) begin
                        logic is_last;
                        logic [8:0] bbits;
                        is_last = ((payload_beats_rcvd + 6'd1) == payload_beats_total);
                        bbits   = (is_last && (tail_off_reg != 8'd0)) ? {1'b0, tail_off_reg} : 9'd256;

                        payload_beats_rcvd   <= payload_beats_rcvd + 6'd1;
                        beat_is_last_payload <= is_last;
                        beat_bits_rem        <= bbits;
                        crc_chunk_idx        <= 2'd0;
                        crc_done_for_beat    <= 1'b0;
                        beat_fwd_pending     <= !(is_last && (tail_off_reg != 8'd0));
                        state                <= ST_CRC_FEED;
                    end
                end

                ST_CRC_FEED: begin
                    logic fwd_done_next;
                    logic crc_done_next;

                    fwd_done_next = !beat_fwd_pending;
                    if (beat_fwd_pending && enc_in_ready) begin
                        beat_fwd_pending <= 1'b0;
                        enc_beats_sent   <= enc_beats_sent + 6'd1;
                        fwd_done_next     = 1'b1;
                    end

                    crc_done_next = crc_done_for_beat;
                    if (!crc_done_for_beat) begin
                        logic [6:0] take;
                        logic       last_chunk_in_beat;
                        take               = (beat_bits_rem >= 9'd64) ? 7'd64 : beat_bits_rem[6:0];
                        last_chunk_in_beat = (beat_bits_rem <= 9'd64);

                        crc_init        <= crc_first_chunk;
                        crc_first_chunk <= 1'b0;
                        crc_in_valid    <= 1'b1;
                        case (crc_chunk_idx)
                            2'd0:    crc_in_data <= crc_word_buf[63:0];
                            2'd1:    crc_in_data <= crc_word_buf[127:64];
                            2'd2:    crc_in_data <= crc_word_buf[191:128];
                            default: crc_in_data <= crc_word_buf[255:192];
                        endcase
                        crc_in_bits <= take;
                        crc_in_last <= beat_is_last_payload && last_chunk_in_beat;

                        if (last_chunk_in_beat) begin
                            crc_done_for_beat <= 1'b1;
                            crc_done_next      = 1'b1;
                        end else begin
                            beat_bits_rem <= beat_bits_rem - 9'd64;
                            crc_chunk_idx <= crc_chunk_idx + 2'd1;
                        end
                    end

                    if (fwd_done_next && crc_done_next) begin
                        if (beat_is_last_payload) begin
                            state <= ST_CRC_WAIT;
                        end else begin
                            state <= ST_CRC_ACCEPT;
                        end
                    end
                end

                ST_CRC_WAIT: begin
                    if (crc_captured || crc_valid) begin
                        state <= ST_CRC_SHIFT0;
                    end
                end

                ST_CRC_SHIFT0: begin
                    state <= ST_CRC_SHIFT1;
                end

                ST_CRC_SHIFT1: begin
                    state <= ST_CRC_EMIT0;
                end

                ST_CRC_EMIT0: begin
                    if (enc_in_ready) begin
                        enc_beats_sent <= enc_beats_sent + 6'd1;
                        if (tail_straddle_reg) begin
                            state <= ST_CRC_EMIT1;
                        end else if ((enc_beats_sent + 6'd1) == enc_beats_total) begin
                            state <= ST_WAIT_DONE;
                        end else begin
                            state <= ST_PAD_ZERO;
                        end
                    end
                end

                ST_CRC_EMIT1: begin
                    if (enc_in_ready) begin
                        enc_beats_sent <= enc_beats_sent + 6'd1;
                        if ((enc_beats_sent + 6'd1) == enc_beats_total) begin
                            state <= ST_WAIT_DONE;
                        end else begin
                            state <= ST_PAD_ZERO;
                        end
                    end
                end

                ST_PAD_ZERO: begin
                    if (enc_in_ready) begin
                        enc_beats_sent <= enc_beats_sent + 6'd1;
                        if ((enc_beats_sent + 6'd1) == enc_beats_total) begin
                            state <= ST_WAIT_DONE;
                        end
                    end
                end

                ST_WAIT_DONE: begin
                    if (enc_error || (!bypass_rm_reg && rm_error)) begin
                        error <= 1'b1;
                        state <= ST_IDLE;
                    end else if (bypass_rm_reg ? (dn_fire && s0_last) : rm_done) begin
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end
endmodule
