// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// Comprehensive Verification Testbench for nr_ldpc_encode_chain
//   (CRC-24B Attach + Filler Padding + Full NR LDPC Encoder + 38.212 Rate
//    Matcher & Bit Interleaver)
// ============================================================================
module tb_nr_ldpc_encode_chain;
    localparam int DW = 256;
    localparam int MAX_IN_BEATS  = 64;
    localparam int MAX_OUT_BEATS = 256;

    logic          clk = 1'b0;
    logic          rst = 1'b1;

    // Primary DUT (BIT_ORDER_MSB_IN_BYTE = 0)
    logic          start = 1'b0;
    logic          basegraph = 1'b1;
    logic [8:0]    z = 9'd2;
    logic [1:0]    rv = 2'd0;
    logic [3:0]    q_m = 4'd1;
    logic [19:0]   e = 20'd132;
    logic [14:0]   ncb = 15'd0;
    logic [13:0]   n_filler = 14'd0;
    logic [7:0]    crc_req = 8'd0;
    logic          rm_bypass = 1'b0;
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

    // Secondary DUT (BIT_ORDER_MSB_IN_BYTE = 1: 3GPP/DPDK DMA byte packing)
    logic          sw_start = 1'b0;
    logic          sw_bg = 1'b1;
    logic [8:0]    sw_z = 9'd2;
    logic [1:0]    sw_rv = 2'd0;
    logic [3:0]    sw_qm = 4'd1;
    logic [19:0]   sw_e = 20'd132;
    logic [14:0]   sw_ncb = 15'd0;
    logic [13:0]   sw_filler = 14'd0;
    logic [7:0]    sw_crc_req = 8'd0;
    logic          sw_bypass = 1'b0;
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

    always #2 clk = ~clk; // 250 MHz clock (4 ns period)

    nr_ldpc_encode_chain #(
        .DATA_WIDTH(DW),
        .BIT_ORDER_MSB_IN_BYTE(1'b0)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .start     (start),
        .basegraph (basegraph),
        .z         (z),
        .rv        (rv),
        .q_m       (q_m),
        .e         (e),
        .ncb       (ncb),
        .n_filler  (n_filler),
        .crc_req   (crc_req),
        .rm_bypass (rm_bypass),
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

    nr_ldpc_encode_chain #(
        .DATA_WIDTH(DW),
        .BIT_ORDER_MSB_IN_BYTE(1'b1)
    ) dut_swizzle (
        .clk       (clk),
        .rst       (rst),
        .start     (sw_start),
        .basegraph (sw_bg),
        .z         (sw_z),
        .rv        (sw_rv),
        .q_m       (sw_qm),
        .e         (sw_e),
        .ncb       (sw_ncb),
        .n_filler  (sw_filler),
        .crc_req   (sw_crc_req),
        .rm_bypass (sw_bypass),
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

    // Strict AXI-Stream / Avalon-ST stability checker during backpressure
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
                    $fatal(1, "PROTOCOL VIOLATION: out_valid dropped while out_ready=0");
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

    // Saved subset for backpressure & MSB-in-byte tests
    localparam int MAX_SAVED = 8;
    string         sv_name   [0:MAX_SAVED-1];
    int            sv_bg     [0:MAX_SAVED-1];
    int            sv_z      [0:MAX_SAVED-1];
    int            sv_rv     [0:MAX_SAVED-1];
    int            sv_qm     [0:MAX_SAVED-1];
    int            sv_e      [0:MAX_SAVED-1];
    int            sv_ncb    [0:MAX_SAVED-1];
    int            sv_filler [0:MAX_SAVED-1];
    int            sv_crc    [0:MAX_SAVED-1];
    int            sv_bypass [0:MAX_SAVED-1];
    int            sv_inb    [0:MAX_SAVED-1];
    int            sv_outb   [0:MAX_SAVED-1];
    logic [DW-1:0] sv_in     [0:MAX_SAVED-1][0:MAX_IN_BEATS-1];
    logic [DW-1:0] sv_exp    [0:MAX_SAVED-1][0:MAX_OUT_BEATS-1];
    int            sv_count = 0;

    task automatic run_case(
        input  string cname,
        input  int c_bg,
        input  int c_z,
        input  int c_rv,
        input  int c_qm,
        input  int c_e,
        input  int c_ncb,
        input  int c_filler,
        input  int c_crc,
        input  int c_bypass,
        input  int n_in,
        input  int n_out,
        input  bit stress_bp,
        output int total_cycles
    );
        int in_idx, out_idx, cyc, lfsr;
        bit saw_done;
        begin
            @(negedge clk);
            basegraph = c_bg[0];
            z         = c_z[8:0];
            rv        = c_rv[1:0];
            q_m       = c_qm[3:0];
            e         = c_e[19:0];
            ncb       = c_ncb[14:0];
            n_filler  = c_filler[13:0];
            crc_req   = c_crc[7:0];
            rm_bypass = c_bypass[0];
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
            lfsr     = 32'hBEEF_0001 ^ (c_z * 29) ^ (c_e * 7) ^ (c_rv * 13);

            while (!saw_done) begin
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
                    out_ready = (lfsr[4:2] != 3'b000) && (lfsr[7:6] != 2'b11);
                end else begin
                    out_ready = 1'b1;
                end

                @(posedge clk);
                cyc = cyc + 1;

                if (error) begin
                    $fatal(1, "Unexpected error on valid case %s", cname);
                end

                if (in_valid && in_ready) begin
                    in_idx = in_idx + 1;
                end

                if (out_valid && out_ready) begin
                    if (out_idx >= n_out) begin
                        $fatal(1, "Extra output beat on %s (beat=%0d)", cname, out_idx);
                    end
                    if (out_data !== vec_exp[out_idx]) begin
                        $display("MISMATCH on %s beat=%0d/%0d", cname, out_idx, n_out);
                        $display("  GOT: %064x", out_data);
                        $display("  EXP: %064x", vec_exp[out_idx]);
                        $display("  XOR: %064x", out_data ^ vec_exp[out_idx]);
                        $fatal(1, "Bit mismatch detected on %s!", cname);
                    end
                    if (out_last !== (out_idx == n_out - 1)) begin
                        $fatal(1, "out_last mismatch on %s beat=%0d (got=%0d exp=%0d)",
                               cname, out_idx, out_last, (out_idx == n_out - 1));
                    end
                    out_idx = out_idx + 1;
                end

                if (done) begin
                    saw_done = 1'b1;
                end

                if (cyc > 30000) begin
                    $fatal(1, "TIMEOUT on %s in=%0d/%0d out=%0d/%0d busy=%0d",
                           cname, in_idx, n_in, out_idx, n_out, busy);
                end
                @(negedge clk);
            end

            in_valid  = 1'b0;
            out_ready = 1'b1;
            if (in_idx != n_in)
                $fatal(1, "Input beat count mismatch on %s: %0d vs %0d", cname, in_idx, n_in);
            if (out_idx != n_out)
                $fatal(1, "Output beat count mismatch on %s: %0d vs %0d", cname, out_idx, n_out);

            @(posedge clk);
            if (busy)
                $fatal(1, "busy still high after done on %s", cname);
            total_cycles = cyc;
        end
    endtask

    task automatic run_swizzle_case(input int idx);
        int in_idx, out_idx, cyc;
        bit saw_done;
        begin
            @(negedge clk);
            sw_bg        = sv_bg[idx][0];
            sw_z         = sv_z[idx][8:0];
            sw_rv        = sv_rv[idx][1:0];
            sw_qm        = sv_qm[idx][3:0];
            sw_e         = sv_e[idx][19:0];
            sw_ncb       = sv_ncb[idx][14:0];
            sw_filler    = sv_filler[idx][13:0];
            sw_crc_req   = sv_crc[idx][7:0];
            sw_bypass    = sv_bypass[idx][0];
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
                if (in_idx < sv_inb[idx]) begin
                    sw_in_valid = 1'b1;
                    sw_in_data  = swizzle_bits_in_bytes(sv_in[idx][in_idx]);
                end else begin
                    sw_in_valid = 1'b0;
                    sw_in_data  = '0;
                end
                @(posedge clk);
                cyc = cyc + 1;
                if (sw_error) $fatal(1, "Swizzle DUT error on %s", sv_name[idx]);
                if (sw_in_valid && sw_in_ready) in_idx = in_idx + 1;
                if (sw_out_valid && sw_out_ready) begin
                    if (sw_out_data !== swizzle_bits_in_bytes(sv_exp[idx][out_idx])) begin
                        $fatal(1, "Swizzle DUT mismatch on %s beat=%0d", sv_name[idx], out_idx);
                    end
                    if (sw_out_last !== (out_idx == sv_outb[idx] - 1))
                        $fatal(1, "Swizzle DUT out_last mismatch on %s", sv_name[idx]);
                    out_idx = out_idx + 1;
                end
                if (sw_done) saw_done = 1'b1;
                if (cyc > 20000) $fatal(1, "Swizzle DUT timeout on %s", sv_name[idx]);
                @(negedge clk);
            end
            sw_in_valid = 1'b0;
        end
    endtask

    task automatic check_invalid_cfg(
        input string tag,
        input logic c_bg,
        input logic [8:0] c_z,
        input logic [1:0] c_rv,
        input logic [3:0] c_qm,
        input logic [19:0] c_e,
        input logic [14:0] c_ncb,
        input logic [13:0] c_filler,
        input logic [7:0] c_crc,
        input logic c_bypass
    );
        begin
            @(negedge clk);
            basegraph = c_bg;
            z         = c_z;
            rv        = c_rv;
            q_m       = c_qm;
            e         = c_e;
            ncb       = c_ncb;
            n_filler  = c_filler;
            crc_req   = c_crc;
            rm_bypass = c_bypass;
            start     = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start     = 1'b0;
            // Allow up to 4 cycles for registered ST_VAL0..ST_VAL2 geometry validation
            begin
                int wait_c;
                wait_c = 0;
                @(posedge clk);
                while (busy && wait_c < 6) begin
                    @(posedge clk);
                    wait_c = wait_c + 1;
                end
            end
            if (!error || busy || done) begin
                $fatal(1, "Invalid cfg %s failed: error=%0d busy=%0d done=%0d", tag, error, busy, done);
            end
        end
    endtask

    initial begin
        string vec_path, cname;
        int fd, rc, c_bg, c_z, c_rv, c_qm, c_e, c_ncb, c_filler, c_crc, c_bypass, n_in, n_out;
        int i, total_cyc, vec_count;
        real info_gbps, out_gbps;
        int k_eff;

        if ($value$plusargs("VEC_FILE=%s", vec_path)) begin
            fd = $fopen(vec_path, "r");
        end else begin
            vec_path = "encode_chain_vectors.mem";
            fd = $fopen(vec_path, "r");
            if (fd == 0) begin
                vec_path = "build/nr_ldpc_encode_chain_sim/encode_chain_vectors.mem";
                fd = $fopen(vec_path, "r");
            end
        end
        if (fd == 0) begin
            $fatal(1, "Failed to open vector file: %s", vec_path);
        end

        rst = 1'b1;
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        repeat (2) @(posedge clk);

        $display("============================================================================");
        $display("  Running Full 3GPP TS 38.212 NR LDPC Encode Chain Verification Suite       ");
        $display("  (CRC-24B + Filler Pad + Full LDPC Encoder + Rate Matcher + Interleaver)   ");
        $display("============================================================================");

        vec_count = 0;
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%s %d %d %d %d %d %d %d %d %d %d %d\n",
                         cname, c_bg, c_z, c_rv, c_qm, c_e, c_ncb, c_filler, c_crc, c_bypass, n_in, n_out);
            if (rc != 12) break;

            for (i = 0; i < n_in; i++) begin
                rc = $fscanf(fd, "%h\n", vec_in[i]);
                if (rc != 1) $fatal(1, "Failed reading input word %0d for %s", i, cname);
            end
            for (i = 0; i < n_out; i++) begin
                rc = $fscanf(fd, "%h\n", vec_exp[i]);
                if (rc != 1) $fatal(1, "Failed reading output word %0d for %s", i, cname);
            end

            run_case(cname, c_bg, c_z, c_rv, c_qm, c_e, c_ncb, c_filler, c_crc, c_bypass,
                     n_in, n_out, 1'b0, total_cyc);
            vec_count = vec_count + 1;

            k_eff = (c_bg ? 22 : 10) * c_z - c_filler;
            info_gbps = (k_eff * 0.25) / total_cyc;
            out_gbps  = (c_e   * 0.25) / total_cyc;
            $display("  [PASS] %-26s | BG%0d Z=%3d RV=%0d qm=%0d F=%3d CRC=%0d E=%5d | cyc=%4d | @250MHz: %4.2f/%5.2f Gbps",
                     cname, c_bg ? 1 : 2, c_z, c_rv, c_qm, c_filler, c_crc, c_e, total_cyc, info_gbps, out_gbps);

            // Save representative cases for backpressure & MSB-in-byte verification
            if ((cname == "bg1_z2_rv1_qm4_lim_wrap"   ||
                 cname == "bg1_z15_straddle248_crc"   ||
                 cname == "bg2_z15_rv1_qm6_wrap"      ||
                 cname == "bg1_z256_rv0_qm4_crc"      ||
                 cname == "bg1_z384_rv0_qm6_crc"      ||
                 cname == "bg1_z384_rv2_qm6_lim_wrap" ||
                 cname == "bg1_z384_rv3_qm8_crc"      ||
                 cname == "bg2_z384_rv3_qm8_wrap") && sv_count < MAX_SAVED) begin
                sv_name[sv_count]   = cname;
                sv_bg[sv_count]     = c_bg;
                sv_z[sv_count]      = c_z;
                sv_rv[sv_count]     = c_rv;
                sv_qm[sv_count]     = c_qm;
                sv_e[sv_count]      = c_e;
                sv_ncb[sv_count]    = c_ncb;
                sv_filler[sv_count] = c_filler;
                sv_crc[sv_count]    = c_crc;
                sv_bypass[sv_count] = c_bypass;
                sv_inb[sv_count]    = n_in;
                sv_outb[sv_count]   = n_out;
                for (i = 0; i < n_in;  i++) sv_in[sv_count][i]  = vec_in[i];
                for (i = 0; i < n_out; i++) sv_exp[sv_count][i] = vec_exp[i];
                sv_count = sv_count + 1;
            end
        end
        $fclose(fd);

        if (vec_count < 40)
            $fatal(1, "Expected >=40 golden encode-chain vectors, ran %0d", vec_count);
        $display("  -> All %0d/%0d golden encode-chain vectors PASSED with 0 bit mismatches!", vec_count, vec_count);

        // --------------------------------------------------------------------
        // Backpressure (out_ready toggling) & input bubble stress
        // --------------------------------------------------------------------
        $display("----------------------------------------------------------------------------");
        $display("  Running Backpressure (out_ready toggling) & Input Bubble Stress...");
        for (int idx = 0; idx < sv_count; idx++) begin
            for (i = 0; i < sv_inb[idx];  i++) vec_in[i]  = sv_in[idx][i];
            for (i = 0; i < sv_outb[idx]; i++) vec_exp[i] = sv_exp[idx][i];
            run_case(sv_name[idx], sv_bg[idx], sv_z[idx], sv_rv[idx], sv_qm[idx], sv_e[idx],
                     sv_ncb[idx], sv_filler[idx], sv_crc[idx], sv_bypass[idx],
                     sv_inb[idx], sv_outb[idx], 1'b1, total_cyc);
            $display("  [PASS-BP] %-26s (stalled cyc=%0d)", sv_name[idx], total_cyc);
        end

        // --------------------------------------------------------------------
        // BIT_ORDER_MSB_IN_BYTE = 1 (3GPP/DPDK DMA byte packing) check
        // --------------------------------------------------------------------
        $display("----------------------------------------------------------------------------");
        $display("  Running BIT_ORDER_MSB_IN_BYTE=1 (3GPP/DPDK DMA packing) Check...");
        for (int idx = 0; idx < sv_count; idx++) begin
            run_swizzle_case(idx);
        end
        $display("  -> All %0d/%0d swizzled 3GPP/DPDK encode-chain cases PASSED!", sv_count, sv_count);

        // --------------------------------------------------------------------
        // Invalid configuration rejection & post-error recovery
        // --------------------------------------------------------------------
        $display("----------------------------------------------------------------------------");
        $display("  Running Invalid Configuration Rejection & Recovery Tests...");
        check_invalid_cfg("bad_z_17",       1'b1, 9'd17,  2'd0, 4'd4, 20'd100, 15'd0,   14'd0,   8'd0, 1'b0);
        check_invalid_cfg("bad_qm_3",       1'b1, 9'd384, 2'd0, 4'd3, 20'd300, 15'd0,   14'd0,   8'd0, 1'b0);
        check_invalid_cfg("bad_e_mod6",     1'b1, 9'd384, 2'd0, 4'd6, 20'd100, 15'd0,   14'd0,   8'd0, 1'b0);
        check_invalid_cfg("bad_e_zero",     1'b1, 9'd384, 2'd0, 4'd4, 20'd0,   15'd0,   14'd0,   8'd0, 1'b0);
        check_invalid_cfg("bad_crc_req",    1'b1, 9'd384, 2'd0, 4'd4, 20'd400, 15'd0,   14'd0,   8'd2, 1'b0);
        check_invalid_cfg("bad_filler_gtK", 1'b0, 9'd2,   2'd0, 4'd2, 20'd100, 15'd0,   14'd21,  8'd0, 1'b0);
        check_invalid_cfg("bad_crc_lt24",   1'b0, 9'd2,   2'd0, 4'd2, 20'd100, 15'd0,   14'd0,   8'd1, 1'b0); // BG2 Z=2 K=20 < 24
        check_invalid_cfg("bad_neff_zero",  1'b0, 9'd2,   2'd0, 4'd2, 20'd100, 15'd16,  14'd16,  8'd0, 1'b0); // all Ncb=16 bits are filler
        $display("  -> All 8 invalid configurations deterministically rejected (error=1, busy=0)!");

        // Post-error recovery check on BG1 Z=384 64QAM + CRC24B
        for (int idx = 0; idx < sv_count; idx++) begin
            if (sv_name[idx] == "bg1_z384_rv0_qm6_crc") begin
                for (i = 0; i < sv_inb[idx];  i++) vec_in[i]  = sv_in[idx][i];
                for (i = 0; i < sv_outb[idx]; i++) vec_exp[i] = sv_exp[idx][i];
                run_case(sv_name[idx], sv_bg[idx], sv_z[idx], sv_rv[idx], sv_qm[idx], sv_e[idx],
                         sv_ncb[idx], sv_filler[idx], sv_crc[idx], sv_bypass[idx],
                         sv_inb[idx], sv_outb[idx], 1'b0, total_cyc);
                $display("  -> Post-error recovery on %s PASSED (cyc=%0d)!", sv_name[idx], total_cyc);
            end
        end

        $display("============================================================================");
        $display("NR_LDPC_ENCODE_CHAIN_PASS");
        $display("============================================================================");
        $finish;
    end
endmodule
