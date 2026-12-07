// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// Comprehensive Verification Testbench for nr_ldpc_encoder_full
//   1. All 102 golden vectors (BG1 & BG2 x all 51 3GPP lifting sizes Z=2..384)
//   2. Output backpressure (out_ready toggling) & input bubble (in_valid) tests
//      with strict AXI-Stream / Avalon-ST stability assertions
//   3. Invalid Z error detection & clean recovery tests (no hang)
//   4. 3GPP/DPDK MSB-in-byte packing mode (BIT_ORDER_MSB_IN_BYTE=1) check
//   5. Cycle count & 250 MHz throughput reporting for key OCUDU sizes
// ============================================================================
module tb_nr_ldpc_encoder_full;
    localparam int DW = 256;
    localparam int MAX_IN_BEATS  = 64;   // 22*384/256 = 33
    localparam int MAX_OUT_BEATS = 128;  // 66*384/256 = 99

    logic          clk = 1'b0;
    logic          rst = 1'b1;
    logic          start = 1'b0;
    logic          basegraph = 1'b1;
    logic [8:0]    z = 9'd2;
    logic          in_valid = 1'b0;
    logic          in_ready;
    logic [DW-1:0] in_data = '0;
    logic          out_valid;
    logic          out_ready = 1'b1;
    logic [DW-1:0] out_data;
    logic          out_last;
    logic          busy;
    logic          done;
    logic          error;

    // Second DUT instance testing BIT_ORDER_MSB_IN_BYTE = 1 (3GPP/DPDK byte order)
    logic          sw_start = 1'b0;
    logic          sw_bg = 1'b1;
    logic [8:0]    sw_z = 9'd2;
    logic          sw_in_valid = 1'b0;
    logic          sw_in_ready;
    logic [DW-1:0] sw_in_data = '0;
    logic          sw_out_valid;
    logic          sw_out_ready = 1'b1;
    logic [DW-1:0] sw_out_data;
    logic          sw_out_last;
    logic          sw_busy;
    logic          sw_done;
    logic          sw_error;

    // Companion CRC-24B engine signals
    logic          crc_init = 1'b0;
    logic          crc_in_valid = 1'b0;
    logic [63:0]   crc_in_data = 64'd0;
    logic [6:0]    crc_in_bits = 7'd0;
    logic          crc_in_last = 1'b0;
    logic          crc_valid;
    logic [23:0]   crc_out;

    always #2 clk = ~clk; // 250 MHz clock (4 ns period)

    nr_ldpc_encoder_full #(
        .DATA_WIDTH(DW),
        .BIT_ORDER_MSB_IN_BYTE(1'b0)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .start     (start),
        .basegraph (basegraph),
        .z         (z),
        .in_valid  (in_valid),
        .in_ready  (in_ready),
        .in_data   (in_data),
        .out_valid (out_valid),
        .out_ready (out_ready),
        .out_data  (out_data),
        .out_last  (out_last),
        .busy      (busy),
        .done      (done),
        .error     (error)
    );

    nr_ldpc_encoder_full #(
        .DATA_WIDTH(DW),
        .BIT_ORDER_MSB_IN_BYTE(1'b1)
    ) dut_swizzle (
        .clk       (clk),
        .rst       (rst),
        .start     (sw_start),
        .basegraph (sw_bg),
        .z         (sw_z),
        .in_valid  (sw_in_valid),
        .in_ready  (sw_in_ready),
        .in_data   (sw_in_data),
        .out_valid (sw_out_valid),
        .out_ready (sw_out_ready),
        .out_data  (sw_out_data),
        .out_last  (sw_out_last),
        .busy      (sw_busy),
        .done      (sw_done),
        .error     (sw_error)
    );

    nr_crc24b #(.DATA_WIDTH(64)) dut_crc24b (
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

    // AXI-Stream / Avalon-ST stability checker during backpressure
    logic          prev_stalled;
    logic [DW-1:0] prev_out_data;
    logic          prev_out_last;
    always_ff @(posedge clk) begin
        if (rst) begin
            prev_stalled  <= 1'b0;
            prev_out_data <= '0;
            prev_out_last <= 1'b0;
        end else begin
            if (prev_stalled) begin
                if (!out_valid)
                    $fatal(1, "PROTOCOL VIOLATION: out_valid dropped while out_ready was 0");
                if (out_data !== prev_out_data)
                    $fatal(1, "PROTOCOL VIOLATION: out_data changed while stalled");
                if (out_last !== prev_out_last)
                    $fatal(1, "PROTOCOL VIOLATION: out_last changed while stalled");
            end
            prev_stalled  <= out_valid && !out_ready;
            prev_out_data <= out_data;
            prev_out_last <= out_last;
        end
    end

    function automatic logic [DW-1:0] swizzle_bits_in_bytes(input logic [DW-1:0] w);
        logic [DW-1:0] res;
        for (int b = 0; b < DW / 8; b++) begin
            for (int i = 0; i < 8; i++) begin
                res[b*8 + i] = w[b*8 + (7 - i)];
            end
        end
        return res;
    endfunction

    logic [DW-1:0] vec_in  [0:MAX_IN_BEATS-1];
    logic [DW-1:0] vec_exp [0:MAX_OUT_BEATS-1];

    // Save selected vectors for backpressure and swizzle tests
    logic [DW-1:0] bp_in  [0:7][0:MAX_IN_BEATS-1];
    logic [DW-1:0] bp_exp [0:7][0:MAX_OUT_BEATS-1];
    int            bp_bg  [0:7];
    int            bp_z   [0:7];
    int            bp_inb [0:7];
    int            bp_outb[0:7];
    int            bp_count = 0;

    task automatic run_vector(
        input  int bg_flag,
        input  int zv,
        input  int n_in,
        input  int n_out,
        input  bit stress_bp,
        output int total_cycles
    );
        int in_idx, out_idx, cyc, lfsr;
        bit saw_done;
        begin
            @(negedge clk);
            basegraph = bg_flag[0];
            z         = zv[8:0];
            start     = 1'b1;
            in_valid  = 1'b0;
            out_ready = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start     = 1'b0;

            in_idx   = 0;
            out_idx  = 0;
            cyc      = 0;
            saw_done = 1'b0;
            lfsr     = 32'hACE1_0001 ^ (zv * 17) ^ (bg_flag * 131);

            while (!saw_done) begin
                // Drive stimulus on negedge before next posedge
                lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                if (in_idx < n_in) begin
                    if (!stress_bp || (lfsr[1:0] != 2'b00)) begin
                        in_valid = 1'b1;
                        in_data  = vec_in[in_idx];
                    end else begin
                        in_valid = 1'b0;
                        in_data  = '0;
                    end
                end else begin
                    in_valid = 1'b0;
                    in_data  = '0;
                end

                if (stress_bp) begin
                    // Mix single-cycle and multi-cycle backpressure stalls
                    out_ready = (lfsr[4:2] != 3'b000) && (lfsr[7:6] != 2'b11);
                end else begin
                    out_ready = 1'b1;
                end

                @(posedge clk);
                cyc = cyc + 1;

                if (error) begin
                    $fatal(1, "Unexpected error asserted for valid BG%0d Z=%0d", bg_flag ? 1 : 2, zv);
                end

                if (in_valid && in_ready) begin
                    in_idx = in_idx + 1;
                end

                if (out_valid && out_ready) begin
                    if (out_idx >= n_out) begin
                        $fatal(1, "Extra output beat at BG%0d Z=%0d beat=%0d", bg_flag ? 1 : 2, zv, out_idx);
                    end
                    if (out_data !== vec_exp[out_idx]) begin
                        $display("MISMATCH BG%0d Z=%0d beat=%0d/%0d", bg_flag ? 1 : 2, zv, out_idx, n_out);
                        $display("  GOT: %064x", out_data);
                        $display("  EXP: %064x", vec_exp[out_idx]);
                        $display("  XOR: %064x", out_data ^ vec_exp[out_idx]);
                        $fatal(1, "Bit mismatch detected!");
                    end
                    if (out_last !== (out_idx == n_out - 1)) begin
                        $fatal(1, "out_last mismatch at BG%0d Z=%0d beat=%0d (got=%0d exp=%0d)",
                               bg_flag ? 1 : 2, zv, out_idx, out_last, (out_idx == n_out - 1));
                    end
                    out_idx = out_idx + 1;
                end

                if (done) begin
                    saw_done = 1'b1;
                end

                if (cyc > 20000) begin
                    $fatal(1, "TIMEOUT BG%0d Z=%0d in=%0d/%0d out=%0d/%0d busy=%0d",
                           bg_flag ? 1 : 2, zv, in_idx, n_in, out_idx, n_out, busy);
                end
                @(negedge clk);
            end

            in_valid  = 1'b0;
            out_ready = 1'b1;
            if (in_idx != n_in)
                $fatal(1, "Input beat count mismatch BG%0d Z=%0d: %0d vs %0d", bg_flag ? 1 : 2, zv, in_idx, n_in);
            if (out_idx != n_out)
                $fatal(1, "Output beat count mismatch BG%0d Z=%0d: %0d vs %0d", bg_flag ? 1 : 2, zv, out_idx, n_out);

            @(posedge clk);
            if (busy)
                $fatal(1, "busy still high after done for BG%0d Z=%0d", bg_flag ? 1 : 2, zv);
            total_cycles = cyc;
        end
    endtask

    task automatic run_swizzle_check(input int idx);
        int n_in, n_out, in_idx, out_idx, cyc;
        bit saw_done;
        begin
            n_in  = bp_inb[idx];
            n_out = bp_outb[idx];
            @(negedge clk);
            sw_bg        = bp_bg[idx][0];
            sw_z         = bp_z[idx][8:0];
            sw_start     = 1'b1;
            sw_in_valid  = 1'b0;
            sw_out_ready = 1'b1;
            @(posedge clk);
            @(negedge clk);
            sw_start     = 1'b0;

            in_idx   = 0;
            out_idx  = 0;
            cyc      = 0;
            saw_done = 1'b0;
            while (!saw_done) begin
                if (in_idx < n_in) begin
                    sw_in_valid = 1'b1;
                    sw_in_data  = swizzle_bits_in_bytes(bp_in[idx][in_idx]);
                end else begin
                    sw_in_valid = 1'b0;
                    sw_in_data  = '0;
                end
                @(posedge clk);
                cyc = cyc + 1;
                if (sw_error) $fatal(1, "Swizzle DUT error on BG%0d Z=%0d", bp_bg[idx] ? 1 : 2, bp_z[idx]);
                if (sw_in_valid && sw_in_ready) in_idx = in_idx + 1;
                if (sw_out_valid && sw_out_ready) begin
                    if (sw_out_data !== swizzle_bits_in_bytes(bp_exp[idx][out_idx])) begin
                        $fatal(1, "Swizzle DUT mismatch on BG%0d Z=%0d beat %0d",
                               bp_bg[idx] ? 1 : 2, bp_z[idx], out_idx);
                    end
                    if (sw_out_last !== (out_idx == n_out - 1))
                        $fatal(1, "Swizzle DUT out_last mismatch");
                    out_idx = out_idx + 1;
                end
                if (sw_done) saw_done = 1'b1;
                if (cyc > 5000) $fatal(1, "Swizzle DUT timeout");
                @(negedge clk);
            end
            sw_in_valid = 1'b0;
        end
    endtask

    task automatic check_invalid_z(input logic bg_flag, input logic [8:0] bad_z);
        begin
            @(negedge clk);
            basegraph = bg_flag;
            z         = bad_z;
            start     = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start     = 1'b0;
            @(posedge clk);
            if (!error)
                $fatal(1, "Invalid Z=%0d (BG%0d) did not assert error", bad_z, bg_flag ? 1 : 2);
            if (busy)
                $fatal(1, "Invalid Z=%0d (BG%0d) left busy=1 (hang risk)", bad_z, bg_flag ? 1 : 2);
            if (done)
                $fatal(1, "Invalid Z=%0d (BG%0d) asserted done=1", bad_z, bg_flag ? 1 : 2);
        end
    endtask

    initial begin
        string vec_path;
        int fd, rc, v_bg, v_z, v_in_beats, v_out_beats, i, total_cyc;
        int vec_count;
        real info_gbps, coded_gbps;
        int k_bits, n_bits;

        if ($value$plusargs("VEC_FILE=%s", vec_path)) begin
            fd = $fopen(vec_path, "r");
        end else begin
            vec_path = "nr_ldpc_full_vectors.mem";
            fd = $fopen(vec_path, "r");
            if (fd == 0) begin
                vec_path = "../../rtl/nr_ldpc_full_vectors.mem";
                fd = $fopen(vec_path, "r");
            end
            if (fd == 0) begin
                vec_path = "rtl/nr_ldpc_full_vectors.mem";
                fd = $fopen(vec_path, "r");
            end
        end
        if (fd == 0) begin
            $fatal(1, "Failed to open vector file: %s", vec_path);
        end

        // Reset sequence
        rst = 1'b1;
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        repeat (2) @(posedge clk);

        $display("======================================================================");
        $display("  Running 102-Vector 3GPP TS 38.212 5.3.2 Full NR LDPC Encoder Suite  ");
        $display("======================================================================");

        vec_count = 0;
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%d %d %d %d\n", v_bg, v_z, v_in_beats, v_out_beats);
            if (rc != 4) break;

            for (i = 0; i < v_in_beats; i++) begin
                rc = $fscanf(fd, "%h\n", vec_in[i]);
                if (rc != 1) $fatal(1, "Failed reading input word %0d for BG%0d Z=%0d", i, v_bg ? 1 : 2, v_z);
            end
            for (i = 0; i < v_out_beats; i++) begin
                rc = $fscanf(fd, "%h\n", vec_exp[i]);
                if (rc != 1) $fatal(1, "Failed reading output word %0d for BG%0d Z=%0d", i, v_bg ? 1 : 2, v_z);
            end

            run_vector(v_bg, v_z, v_in_beats, v_out_beats, 1'b0, total_cyc);
            vec_count = vec_count + 1;

            // Report detailed metrics for key lifting sizes
            if (v_z == 2 || v_z == 15 || v_z == 88 || v_z == 256 || v_z == 288 || v_z == 352 || v_z == 384) begin
                k_bits = (v_bg ? 22 : 10) * v_z;
                n_bits = (v_bg ? 66 : 50) * v_z;
                info_gbps  = (k_bits * 0.25) / total_cyc; // at 250 MHz (0.25 GHz)
                coded_gbps = (n_bits * 0.25) / total_cyc;
                $display("  [PASS] BG%0d Z=%3d | K=%4d N_short=%5d | cycles=%3d | @250MHz: %5.2f Gbps info, %5.2f Gbps coded",
                         v_bg ? 1 : 2, v_z, k_bits, n_bits, total_cyc, info_gbps, coded_gbps);
            end

            // Save key sizes for backpressure and swizzle tests
            if ((v_z == 2 || v_z == 15 || v_z == 352 || v_z == 384) && bp_count < 8) begin
                bp_bg[bp_count]   = v_bg;
                bp_z[bp_count]    = v_z;
                bp_inb[bp_count]  = v_in_beats;
                bp_outb[bp_count] = v_out_beats;
                for (i = 0; i < v_in_beats;  i++) bp_in[bp_count][i]  = vec_in[i];
                for (i = 0; i < v_out_beats; i++) bp_exp[bp_count][i] = vec_exp[i];
                bp_count = bp_count + 1;
            end
        end
        $fclose(fd);

        if (vec_count != 102) begin
            $fatal(1, "Expected 102 vectors (BG1+BG2 x 51 lifting sizes), ran %0d", vec_count);
        end
        $display("  -> All %0d/102 golden vectors PASSED with 0 bit mismatches!", vec_count);

        // --------------------------------------------------------------------
        // Output backpressure & input bubble stress tests
        // --------------------------------------------------------------------
        $display("----------------------------------------------------------------------");
        $display("  Running Backpressure (out_ready toggling) & Input Bubble Stress...");
        for (int idx = 0; idx < bp_count; idx++) begin
            for (i = 0; i < bp_inb[idx];  i++) vec_in[i]  = bp_in[idx][i];
            for (i = 0; i < bp_outb[idx]; i++) vec_exp[i] = bp_exp[idx][i];
            run_vector(bp_bg[idx], bp_z[idx], bp_inb[idx], bp_outb[idx], 1'b1, total_cyc);
            $display("  [PASS-BP] BG%0d Z=%3d (stalled cycles=%0d)", bp_bg[idx] ? 1 : 2, bp_z[idx], total_cyc);
        end

        // --------------------------------------------------------------------
        // BIT_ORDER_MSB_IN_BYTE = 1 (3GPP/DPDK byte order) verification
        // --------------------------------------------------------------------
        $display("----------------------------------------------------------------------");
        $display("  Running BIT_ORDER_MSB_IN_BYTE=1 (3GPP/DPDK DMA packing) Check...");
        for (int idx = 0; idx < bp_count; idx++) begin
            run_swizzle_check(idx);
        end
        $display("  -> All %0d/8 swizzled 3GPP/DPDK byte-order cases PASSED!", bp_count);

        // --------------------------------------------------------------------
        // Invalid Z error handling & clean recovery tests
        // --------------------------------------------------------------------
        $display("----------------------------------------------------------------------");
        $display("  Running Invalid Z Error Handling & Recovery Tests...");
        check_invalid_z(1'b1, 9'd0);
        check_invalid_z(1'b1, 9'd1);
        check_invalid_z(1'b0, 9'd17);
        check_invalid_z(1'b1, 9'd100);
        check_invalid_z(1'b0, 9'd255);
        check_invalid_z(1'b1, 9'd385);
        check_invalid_z(1'b0, 9'd511);
        $display("  -> All 7 invalid Z values deterministically rejected with error=1, busy=0!");

        // Verify clean recovery after invalid Z error
        for (i = 0; i < bp_inb[bp_count-1];  i++) vec_in[i]  = bp_in[bp_count-1][i];
        for (i = 0; i < bp_outb[bp_count-1]; i++) vec_exp[i] = bp_exp[bp_count-1][i];
        run_vector(bp_bg[bp_count-1], bp_z[bp_count-1], bp_inb[bp_count-1], bp_outb[bp_count-1], 1'b0, total_cyc);
        $display("  -> Post-error recovery on BG%0d Z=%0d PASSED (cycles=%0d)!",
                 bp_bg[bp_count-1] ? 1 : 2, bp_z[bp_count-1], total_cyc);

        // --------------------------------------------------------------------
        // Companion nr_crc24b verification against software/nr_ldpc.py
        // --------------------------------------------------------------------
        $display("----------------------------------------------------------------------");
        $display("  Running Companion 3GPP TS 38.212 CRC-24B Verification...");
        // Vector 1: 64-bit word -> 24'h7551a6
        @(negedge clk);
        crc_init = 1'b1; crc_in_valid = 1'b1; crc_in_data = 64'h0123456789ABCDEF;
        crc_in_bits = 7'd64; crc_in_last = 1'b1;
        @(posedge clk); @(negedge clk);
        crc_init = 1'b0; crc_in_valid = 1'b0; crc_in_last = 1'b0;
        if (!crc_valid || crc_out !== 24'h7551a6)
            $fatal(1, "CRC24B 64-bit mismatch: got=%06x exp=7551a6 valid=%0d", crc_out, crc_valid);

        // Vector 2: 77-bit non-byte-aligned (64 + 13 bits) -> 24'h0275ba
        crc_init = 1'b1; crc_in_valid = 1'b1; crc_in_data = 64'hCAFEBABE_DEADBEEF;
        crc_in_bits = 7'd64; crc_in_last = 1'b0;
        @(posedge clk); @(negedge clk);
        crc_init = 1'b0; crc_in_valid = 1'b1; crc_in_data = 64'h00000000_000015A3;
        crc_in_bits = 7'd13; crc_in_last = 1'b1;
        @(posedge clk); @(negedge clk);
        crc_in_valid = 1'b0; crc_in_last = 1'b0;
        if (!crc_valid || crc_out !== 24'h0275ba)
            $fatal(1, "CRC24B 77-bit mismatch: got=%06x exp=0275ba valid=%0d", crc_out, crc_valid);

        // Vector 3: 128-bit (2 x 64 bits) -> 24'h4ef9c6
        crc_init = 1'b1; crc_in_valid = 1'b1; crc_in_data = 64'hF0E1D2C3B4A59687;
        crc_in_bits = 7'd64; crc_in_last = 1'b0;
        @(posedge clk); @(negedge clk);
        crc_init = 1'b0; crc_in_valid = 1'b1; crc_in_data = 64'h0123456789ABCDEF;
        crc_in_bits = 7'd64; crc_in_last = 1'b1;
        @(posedge clk); @(negedge clk);
        crc_in_valid = 1'b0; crc_in_last = 1'b0;
        if (!crc_valid || crc_out !== 24'h4ef9c6)
            $fatal(1, "CRC24B 128-bit mismatch: got=%06x exp=4ef9c6 valid=%0d", crc_out, crc_valid);
        $display("  -> All 3/3 companion nr_crc24b vectors (64b, 77b, 128b) PASSED!");

        $display("======================================================================");
        $display("NR_LDPC_FULL_ENCODER_PASS");
        $display("======================================================================");
        $finish;
    end
endmodule
