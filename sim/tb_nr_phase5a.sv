// SPDX-License-Identifier: GPL-3.0-only
// nicoBoost-FEC Phase 5A Comprehensive Verification Testbench
// Verifies 100% bit-exact parity against software/nr_phy_phase5.py for:
//   1. nr_fp24_mul, nr_fp24_add, nr_fp24_rcp (corners + randomized + stall)
//   2. nr_gold_prg (OUT_BITS=64 and OUT_BITS=8, multiple c_init & offsets)
//   3. nr_qam_modulator (QPSK/16/64/256QAM, tails, backpressure, error check)
//   4. nr_qam_demapper (QPSK/16/64/256QAM, corner nvars, 64QAM spill, backpressure, error check)
//   5. End-to-End nr_qam_modulator -> FP24 AWGN channel -> nr_qam_demapper
`timescale 1ns/1ps

module tb_nr_phase5a;
    import nr_fp24_pkg::*;

    localparam int MUL_LAT = 2;
    localparam int ADD_LAT = 5;
    localparam int RCP_LAT = 11;

    logic clk;
    logic rst;

    initial clk = 1'b0;
    always #2.0 clk = ~clk; // 250 MHz

    // =========================================================================
    // 1. FP24 Unit DUTs (mul, add, rcp)
    // =========================================================================
    logic        fp_en;
    logic [23:0] mul_a, mul_b, mul_y;
    logic [23:0] add_a, add_b, add_y;
    logic [23:0] rcp_a, rcp_y;

    nr_fp24_mul u_mul (.clk(clk), .en(fp_en), .a(mul_a), .b(mul_b), .y(mul_y));
    nr_fp24_add u_add (.clk(clk), .en(fp_en), .a(add_a), .b(add_b), .y(add_y));
    nr_fp24_rcp u_rcp (.clk(clk), .en(fp_en), .a(rcp_a), .y(rcp_y));

    // =========================================================================
    // 2. Gold PRG DUTs (OUT_BITS = 64 and OUT_BITS = 8)
    // =========================================================================
    logic        g64_init, g64_ready, g64_step;
    logic [30:0] g64_cinit;
    logic [20:0] g64_off;
    logic [63:0] g64_bits;

    nr_gold_prg #(.OUT_BITS(64)) u_gold64 (
        .clk        (clk),
        .rst        (rst),
        .init_valid (g64_init),
        .c_init     (g64_cinit),
        .bit_offset (g64_off),
        .ready      (g64_ready),
        .step_en    (g64_step),
        .seq_bits   (g64_bits)
    );

    logic        g8_init, g8_ready, g8_step;
    logic [30:0] g8_cinit;
    logic [20:0] g8_off;
    logic [7:0]  g8_bits;

    nr_gold_prg #(.OUT_BITS(8)) u_gold8 (
        .clk        (clk),
        .rst        (rst),
        .init_valid (g8_init),
        .c_init     (g8_cinit),
        .bit_offset (g8_off),
        .ready      (g8_ready),
        .step_en    (g8_step),
        .seq_bits   (g8_bits)
    );

    // =========================================================================
    // 3. DL QAM Modulator DUT
    // =========================================================================
    logic         mod_start;
    logic [19:0]  mod_ebits;
    logic [3:0]   mod_qm;
    logic         mod_scram;
    logic [30:0]  mod_cinit;
    logic [20:0]  mod_off;
    logic         mod_in_valid, mod_in_ready, mod_in_last;
    logic [255:0] mod_in_data;
    logic         mod_out_valid, mod_out_ready, mod_out_last;
    logic [255:0] mod_out_data;
    logic         mod_busy, mod_done, mod_error;

    nr_qam_modulator u_mod (
        .clk          (clk),
        .rst          (rst),
        .start        (mod_start),
        .e_bits       (mod_ebits),
        .q_m          (mod_qm),
        .scram_en     (mod_scram),
        .c_init       (mod_cinit),
        .scram_offset (mod_off),
        .in_valid     (mod_in_valid),
        .in_ready     (mod_in_ready),
        .in_data      (mod_in_data),
        .in_last      (mod_in_last),
        .out_valid    (mod_out_valid),
        .out_ready    (mod_out_ready),
        .out_data     (mod_out_data),
        .out_last     (mod_out_last),
        .busy         (mod_busy),
        .done         (mod_done),
        .error        (mod_error)
    );

    // =========================================================================
    // 4. UL QAM Demapper DUT
    // =========================================================================
    logic         dem_start;
    logic [19:0]  dem_nof_re;
    logic [3:0]   dem_qm;
    logic         dem_scram;
    logic [30:0]  dem_cinit;
    logic [20:0]  dem_off;
    logic         dem_in_valid, dem_in_ready, dem_in_last;
    logic [23:0]  dem_in_re, dem_in_im, dem_in_nvar;
    logic         dem_re_valid, dem_re_last;
    logic [63:0]  dem_re_llrs;
    logic         dem_out_valid, dem_out_ready, dem_out_last;
    logic [255:0] dem_out_data;
    logic         dem_busy, dem_done, dem_error;

    nr_qam_demapper u_demap (
        .clk          (clk),
        .rst          (rst),
        .start        (dem_start),
        .nof_re       (dem_nof_re),
        .q_m          (dem_qm),
        .scram_en     (dem_scram),
        .c_init       (dem_cinit),
        .scram_offset (dem_off),
        .in_valid     (dem_in_valid),
        .in_ready     (dem_in_ready),
        .in_re_fp24   (dem_in_re),
        .in_im_fp24   (dem_in_im),
        .in_nvar_fp24 (dem_in_nvar),
        .in_last      (dem_in_last),
        .out_re_valid (dem_re_valid),
        .out_re_llrs  (dem_re_llrs),
        .out_re_last  (dem_re_last),
        .out_valid    (dem_out_valid),
        .out_ready    (dem_out_ready),
        .out_data     (dem_out_data),
        .out_last     (dem_out_last),
        .busy         (dem_busy),
        .done         (dem_done),
        .error        (dem_error)
    );

    // =========================================================================
    // Helper Tasks & Counters
    // =========================================================================
    int err_cnt;
    int fp24_mul_cnt, fp24_add_cnt, fp24_rcp_cnt;
    int gold_pass_cnt, mod_pass_cnt, demap_pass_cnt, e2e_pass_cnt;

    task automatic step_clk(input int n);
        for (int i = 0; i < n; i++) @(posedge clk);
    endtask

    function automatic logic bp_gen(input int mode, input int cyc);
        case (mode)
            0: return 1'b1;                                       // Always ready
            1: return ((cyc % 3) != 0);                           // 2-on / 1-off
            default: return (((cyc * 7 + 3) % 5) < 2);            // Heavy 40% ready bursts
        endcase
    endfunction

    function automatic logic in_bubble(input int mode, input int cyc);
        case (mode)
            0: return 1'b1;
            1: return ((cyc % 4) != 2);
            default: return (((cyc * 5 + 1) % 7) != 0);
        endcase
    endfunction

    // =========================================================================
    // Suite 1: FP24 Arithmetic (mul, add, rcp) + Pipeline Stall Verification
    // =========================================================================
    task automatic test_fp24();
        int fd, n, rc;
        logic [23:0] va, vb, exp_y;
        logic [23:0] pipe_exp [0:15];
        logic        pipe_v   [0:15];
        int          cyc;

        $display("[Suite 1] Testing nr_fp24_mul / nr_fp24_add / nr_fp24_rcp...");

        // --- nr_fp24_mul (2-cycle latency) ---
        fd = $fopen("fp24_mul.txt", "r");
        if (fd == 0) $fatal(1, "Cannot open fp24_mul.txt");
        rc = $fscanf(fd, "%d\n", n);
        if (rc != 1) $fatal(1, "Bad header in fp24_mul.txt");
        for (int k = 0; k < 16; k++) begin pipe_v[k] = 1'b0; pipe_exp[k] = 24'd0; end
        cyc = 0;
        for (int i = 0; i < n + 4; i++) begin
            if (i < n) begin
                rc = $fscanf(fd, "%h %h %h\n", va, vb, exp_y);
                if (rc != 3) $fatal(1, "Bad line in fp24_mul.txt");
            end else begin
                va = 24'd0; vb = 24'd0; exp_y = 24'd0;
            end
            // Periodically stall fp_en=0 for 1 cycle to verify stall hold
            if ((i > 0) && ((i % 29) == 0)) begin
                @(negedge clk);
                fp_en = 1'b0;
                mul_a = 24'h555555;
                mul_b = 24'hAAAAAA;
                @(posedge clk);
                #0.2;
                if (pipe_v[1] && (mul_y !== pipe_exp[1])) begin
                    $display("FAIL fp24_mul stall hold: got=%06h exp=%06h", mul_y, pipe_exp[1]);
                    err_cnt++;
                end
            end
            @(negedge clk);
            fp_en = 1'b1;
            mul_a = va;
            mul_b = vb;
            @(posedge clk);
            #0.2;
            // Shift expected pipeline (2-cycle latency -> compare pipe_exp[1])
            for (int k = 3; k >= 1; k--) begin
                pipe_v[k]   = pipe_v[k-1];
                pipe_exp[k] = pipe_exp[k-1];
            end
            pipe_v[0]   = (i < n);
            pipe_exp[0] = exp_y;
            if (pipe_v[1]) begin
                if (mul_y !== pipe_exp[1]) begin
                    $display("FAIL fp24_mul[%0d]: got=%06h exp=%06h", cyc, mul_y, pipe_exp[1]);
                    err_cnt++;
                end else begin
                    fp24_mul_cnt++;
                end
                cyc++;
            end
        end
        $fclose(fd);

        // --- nr_fp24_add (ADD_LAT=5-cycle latency) ---
        fd = $fopen("fp24_add.txt", "r");
        if (fd == 0) $fatal(1, "Cannot open fp24_add.txt");
        rc = $fscanf(fd, "%d\n", n);
        if (rc != 1) $fatal(1, "Bad header in fp24_add.txt");
        for (int k = 0; k < 16; k++) begin pipe_v[k] = 1'b0; pipe_exp[k] = 24'd0; end
        cyc = 0;
        for (int i = 0; i < n + ADD_LAT + 2; i++) begin
            if (i < n) begin
                rc = $fscanf(fd, "%h %h %h\n", va, vb, exp_y);
                if (rc != 3) $fatal(1, "Bad line in fp24_add.txt");
            end else begin
                va = 24'd0; vb = 24'd0; exp_y = 24'd0;
            end
            if ((i > 0) && ((i % 37) == 0)) begin
                @(negedge clk);
                fp_en = 1'b0;
                add_a = 24'h123456;
                add_b = 24'h654321;
                @(posedge clk);
                #0.2;
                if (pipe_v[ADD_LAT-1] && (add_y !== pipe_exp[ADD_LAT-1])) begin
                    $display("FAIL fp24_add stall hold: got=%06h exp=%06h", add_y, pipe_exp[ADD_LAT-1]);
                    err_cnt++;
                end
            end
            @(negedge clk);
            fp_en = 1'b1;
            add_a = va;
            add_b = vb;
            @(posedge clk);
            #0.2;
            for (int k = ADD_LAT + 1; k >= 1; k--) begin
                pipe_v[k]   = pipe_v[k-1];
                pipe_exp[k] = pipe_exp[k-1];
            end
            pipe_v[0]   = (i < n);
            pipe_exp[0] = exp_y;
            if (pipe_v[ADD_LAT-1]) begin
                if (add_y !== pipe_exp[ADD_LAT-1]) begin
                    $display("FAIL fp24_add[%0d]: got=%06h exp=%06h", cyc, add_y, pipe_exp[ADD_LAT-1]);
                    err_cnt++;
                end else begin
                    fp24_add_cnt++;
                end
                cyc++;
            end
        end
        $fclose(fd);

        // --- nr_fp24_rcp (RCP_LAT=11-cycle latency) ---
        fd = $fopen("fp24_rcp.txt", "r");
        if (fd == 0) $fatal(1, "Cannot open fp24_rcp.txt");
        rc = $fscanf(fd, "%d\n", n);
        if (rc != 1) $fatal(1, "Bad header in fp24_rcp.txt");
        for (int k = 0; k < 16; k++) begin pipe_v[k] = 1'b0; pipe_exp[k] = 24'd0; end
        cyc = 0;
        for (int i = 0; i < n + RCP_LAT + 2; i++) begin
            if (i < n) begin
                rc = $fscanf(fd, "%h %h\n", va, exp_y);
                if (rc != 2) $fatal(1, "Bad line in fp24_rcp.txt");
            end else begin
                va = 24'd0; exp_y = 24'd0;
            end
            if ((i > 0) && ((i % 41) == 0)) begin
                @(negedge clk);
                fp_en = 1'b0;
                rcp_a = 24'h3f8000;
                @(posedge clk);
                #0.2;
                if (pipe_v[RCP_LAT-1] && (rcp_y !== pipe_exp[RCP_LAT-1])) begin
                    $display("FAIL fp24_rcp stall hold: got=%06h exp=%06h", rcp_y, pipe_exp[RCP_LAT-1]);
                    err_cnt++;
                end
            end
            @(negedge clk);
            fp_en = 1'b1;
            rcp_a = va;
            @(posedge clk);
            #0.2;
            for (int k = RCP_LAT + 1; k >= 1; k--) begin
                pipe_v[k]   = pipe_v[k-1];
                pipe_exp[k] = pipe_exp[k-1];
            end
            pipe_v[0]   = (i < n);
            pipe_exp[0] = exp_y;
            if (pipe_v[RCP_LAT-1]) begin
                if (rcp_y !== pipe_exp[RCP_LAT-1]) begin
                    $display("FAIL fp24_rcp[%0d]: got=%06h exp=%06h", cyc, rcp_y, pipe_exp[RCP_LAT-1]);
                    err_cnt++;
                end else begin
                    fp24_rcp_cnt++;
                end
                cyc++;
            end
        end
        $fclose(fd);

        $display("[Suite 1] PASS: mul=%0d, add=%0d, rcp=%0d (100%% bit-exact)",
                 fp24_mul_cnt, fp24_add_cnt, fp24_rcp_cnt);
    endtask

    // =========================================================================
    // Suite 2: TS 38.211 Gold PRG (OUT_BITS=64 and OUT_BITS=8)
    // =========================================================================
    task automatic test_gold();
        int fd, n, rc;
        logic [31:0] ci_in;
        logic [23:0] off_in;
        logic [63:0] exp_w [0:3];
        logic [63:0] got_w8;

        $display("[Suite 2] Testing nr_gold_prg (OUT_BITS=64 and OUT_BITS=8)...");
        fd = $fopen("gold_vecs.txt", "r");
        if (fd == 0) $fatal(1, "Cannot open gold_vecs.txt");
        rc = $fscanf(fd, "%d\n", n);
        if (rc != 1) $fatal(1, "Bad header in gold_vecs.txt");

        for (int tc = 0; tc < n; tc++) begin
            rc = $fscanf(fd, "%h %h %h %h %h %h\n",
                         ci_in, off_in, exp_w[0], exp_w[1], exp_w[2], exp_w[3]);
            if (rc != 6) $fatal(1, "Bad line in gold_vecs.txt");

            // Initialize both OUT_BITS=64 and OUT_BITS=8 PRGs
            @(negedge clk);
            g64_init  = 1'b1; g64_cinit = ci_in[30:0]; g64_off = off_in[20:0]; g64_step = 1'b0;
            g8_init   = 1'b1; g8_cinit  = ci_in[30:0]; g8_off  = off_in[20:0]; g8_step  = 1'b0;
            @(posedge clk);
            @(negedge clk);
            g64_init  = 1'b0;
            g8_init   = 1'b0;

            while (!g64_ready || !g8_ready) @(posedge clk);

            // Check 4 x 64 bits = 256 bits on OUT_BITS=64
            for (int w = 0; w < 4; w++) begin
                #0.2;
                if (g64_bits !== exp_w[w]) begin
                    $display("FAIL gold64 tc=%0d c_init=%08h off=%0d w=%0d got=%016h exp=%016h",
                             tc, ci_in, off_in, w, g64_bits, exp_w[w]);
                    err_cnt++;
                end
                @(negedge clk);
                g64_step = 1'b1;
                @(posedge clk);
                @(negedge clk);
                g64_step = 1'b0;
            end

            // Check 32 x 8 bits = 256 bits on OUT_BITS=8
            for (int w = 0; w < 4; w++) begin
                got_w8 = 64'd0;
                for (int b = 0; b < 8; b++) begin
                    #0.2;
                    got_w8[b*8 +: 8] = g8_bits;
                    @(negedge clk);
                    g8_step = 1'b1;
                    @(posedge clk);
                    @(negedge clk);
                    g8_step = 1'b0;
                end
                if (got_w8 !== exp_w[w]) begin
                    $display("FAIL gold8 tc=%0d c_init=%08h off=%0d w=%0d got=%016h exp=%016h",
                             tc, ci_in, off_in, w, got_w8, exp_w[w]);
                    err_cnt++;
                end
            end
            gold_pass_cnt++;
        end
        $fclose(fd);
        $display("[Suite 2] PASS: %0d (c_init, offset) x 256b x {64b,8b} (100%% bit-exact)", gold_pass_cnt);
    endtask

    // =========================================================================
    // Suite 3: nr_qam_modulator (DL Scrambler + QAM ci8_t Mapper)
    // =========================================================================
    task automatic test_modulator();
        int fd, n, rc;
        int q_m_i, e_bits_i, scram_i, off_i, bp_mode, n_in, n_out;
        logic [31:0] cinit_i;
        logic [255:0] in_beats  [0:63];
        logic [255:0] exp_beats [0:63];
        int in_idx, out_idx, cyc, saw_done;

        $display("[Suite 3] Testing nr_qam_modulator (QPSK/16/64/256QAM + backpressure + errors)...");
        fd = $fopen("mod_vecs.txt", "r");
        if (fd == 0) $fatal(1, "Cannot open mod_vecs.txt");
        rc = $fscanf(fd, "%d\n", n);
        if (rc != 1) $fatal(1, "Bad header in mod_vecs.txt");

        for (int tc = 0; tc < n; tc++) begin
            rc = $fscanf(fd, "%d %d %d %h %d %d %d %d\n",
                         q_m_i, e_bits_i, scram_i, cinit_i, off_i, bp_mode, n_in, n_out);
            if (rc != 8) $fatal(1, "Bad case header in mod_vecs.txt");
            for (int i = 0; i < n_in; i++) begin
                rc = $fscanf(fd, "%h\n", in_beats[i]);
                if (rc != 1) $fatal(1, "Bad in_beat in mod_vecs.txt");
            end
            for (int i = 0; i < n_out; i++) begin
                rc = $fscanf(fd, "%h\n", exp_beats[i]);
                if (rc != 1) $fatal(1, "Bad out_beat in mod_vecs.txt");
            end

            // Launch modulator (back-to-back without reset!)
            @(negedge clk);
            mod_ebits     = e_bits_i[19:0];
            mod_qm        = q_m_i[3:0];
            mod_scram     = scram_i[0];
            mod_cinit     = cinit_i[30:0];
            mod_off       = off_i[20:0];
            mod_start     = 1'b1;
            mod_in_valid  = 1'b0;
            mod_in_data   = 256'd0;
            mod_in_last   = 1'b0;
            mod_out_ready = 1'b0;
            @(posedge clk);
            @(negedge clk);
            mod_start = 1'b0;

            in_idx   = 0;
            out_idx  = 0;
            cyc      = 0;
            saw_done = 0;

            while (!saw_done) begin
                logic h_in, h_out, h_last;
                logic [255:0] h_data;
                @(negedge clk);
                mod_out_ready = bp_gen(bp_mode, cyc);
                if ((in_idx < n_in) && in_bubble(bp_mode, cyc)) begin
                    mod_in_valid = 1'b1;
                    mod_in_data  = in_beats[in_idx];
                    mod_in_last  = (in_idx == (n_in - 1));
                end else begin
                    mod_in_valid = 1'b0;
                    mod_in_data  = 256'd0;
                    mod_in_last  = 1'b0;
                end
                #1.0; // Settle combinational ready/valid before posedge
                h_in   = mod_in_valid && mod_in_ready;
                h_out  = mod_out_valid && mod_out_ready;
                h_last = mod_out_last;
                h_data = mod_out_data;

                @(posedge clk);
                #0.2;
                if (mod_error) begin
                    $display("FAIL mod tc=%0d unexpected error!", tc);
                    err_cnt++;
                end
                if (h_in) in_idx++;
                if (h_out) begin
                    if (out_idx >= n_out) begin
                        $display("FAIL mod tc=%0d extra output beat %0d!", tc, out_idx);
                        err_cnt++;
                    end else begin
                        if (h_data !== exp_beats[out_idx]) begin
                            $display("FAIL mod tc=%0d (qm=%0d E=%0d) beat %0d:\n  got=%064h\n  exp=%064h",
                                     tc, q_m_i, e_bits_i, out_idx, h_data, exp_beats[out_idx]);
                            err_cnt++;
                        end
                        if (h_last !== (out_idx == (n_out - 1))) begin
                            $display("FAIL mod tc=%0d beat %0d out_last=%0b exp=%0b",
                                     tc, out_idx, h_last, (out_idx == (n_out - 1)));
                            err_cnt++;
                        end
                    end
                    out_idx++;
                end
                if (mod_done) saw_done = 1;
                cyc++;
                if (cyc > 20000) $fatal(1, "TIMEOUT in nr_qam_modulator tc=%0d", tc);
            end

            if (in_idx != n_in || out_idx != n_out) begin
                $display("FAIL mod tc=%0d beat count mismatch in=%0d/%0d out=%0d/%0d",
                         tc, in_idx, n_in, out_idx, n_out);
                err_cnt++;
            end else begin
                mod_pass_cnt++;
            end
            @(negedge clk);
            mod_in_valid = 1'b0;
            mod_out_ready = 1'b0;
            step_clk(1);
        end
        $fclose(fd);

        // Invalid config error rejection checks
        begin
            logic [3:0]  bad_qm [0:2] = '{4'd3, 4'd2, 4'd6};
            logic [19:0] bad_e  [0:2] = '{20'd12, 20'd0, 20'd10};
            for (int k = 0; k < 3; k++) begin
                @(negedge clk);
                mod_qm    = bad_qm[k];
                mod_ebits = bad_e[k];
                mod_scram = 1'b0;
                mod_start = 1'b1;
                @(posedge clk);
                @(negedge clk);
                mod_start = 1'b0;
                @(posedge clk);
                #0.2;
                if (!mod_error || mod_busy) begin
                    $display("FAIL mod invalid config %0d: error=%0b busy=%0b", k, mod_error, mod_busy);
                    err_cnt++;
                end
            end
        end
        $display("[Suite 3] PASS: %0d modulation vectors + 3 error checks (100%% bit-exact)", mod_pass_cnt);
    endtask

    // =========================================================================
    // Suite 4: nr_qam_demapper (UL Soft Demapper + Gold Descrambler + 256b Packer)
    // =========================================================================
    task automatic test_demapper();
        int fd, n, rc;
        int q_m_i, nof_re_i, scram_i, off_i, bp_mode, n_out;
        logic [31:0] cinit_i;
        logic [23:0] in_re_v   [0:127];
        logic [23:0] in_im_v   [0:127];
        logic [23:0] in_nv_v   [0:127];
        logic [63:0] exp_re_v  [0:127];
        logic [255:0] exp_beats [0:63];
        int in_idx, re_idx, out_idx, cyc, saw_done;

        $display("[Suite 4] Testing nr_qam_demapper (QPSK/16/64/256QAM + corners + backpressure + errors)...");
        fd = $fopen("demap_vecs.txt", "r");
        if (fd == 0) $fatal(1, "Cannot open demap_vecs.txt");
        rc = $fscanf(fd, "%d\n", n);
        if (rc != 1) $fatal(1, "Bad header in demap_vecs.txt");

        for (int tc = 0; tc < n; tc++) begin
            rc = $fscanf(fd, "%d %d %d %h %d %d %d\n",
                         q_m_i, nof_re_i, scram_i, cinit_i, off_i, bp_mode, n_out);
            if (rc != 7) $fatal(1, "Bad header in demap_vecs.txt");
            for (int i = 0; i < nof_re_i; i++) begin
                rc = $fscanf(fd, "%h %h %h %h\n", in_re_v[i], in_im_v[i], in_nv_v[i], exp_re_v[i]);
                if (rc != 4) $fatal(1, "Bad RE line in demap_vecs.txt");
            end
            for (int i = 0; i < n_out; i++) begin
                rc = $fscanf(fd, "%h\n", exp_beats[i]);
                if (rc != 1) $fatal(1, "Bad beat line in demap_vecs.txt");
            end

            @(negedge clk);
            dem_nof_re    = nof_re_i[19:0];
            dem_qm        = q_m_i[3:0];
            dem_scram     = scram_i[0];
            dem_cinit     = cinit_i[30:0];
            dem_off       = off_i[20:0];
            dem_start     = 1'b1;
            dem_in_valid  = 1'b0;
            dem_out_ready = 1'b0;
            @(posedge clk);
            @(negedge clk);
            dem_start = 1'b0;

            in_idx   = 0;
            re_idx   = 0;
            out_idx  = 0;
            cyc      = 0;
            saw_done = 0;

            while (!saw_done) begin
                logic h_in, h_re, h_re_last, h_out, h_out_last;
                logic [63:0]  h_re_llrs;
                logic [255:0] h_out_data;

                @(negedge clk);
                dem_out_ready = bp_gen(bp_mode, cyc);
                if ((in_idx < nof_re_i) && in_bubble(bp_mode, cyc)) begin
                    dem_in_valid = 1'b1;
                    dem_in_re    = in_re_v[in_idx];
                    dem_in_im    = in_im_v[in_idx];
                    dem_in_nvar  = in_nv_v[in_idx];
                    dem_in_last  = (in_idx == (nof_re_i - 1));
                end else begin
                    dem_in_valid = 1'b0;
                    dem_in_re    = 24'd0;
                    dem_in_im    = 24'd0;
                    dem_in_nvar  = 24'd0;
                    dem_in_last  = 1'b0;
                end

                #1.0; // Settle combinational signals before posedge
                h_in       = dem_in_valid && dem_in_ready;
                h_re       = dem_re_valid;
                h_re_llrs  = dem_re_llrs;
                h_re_last  = dem_re_last;
                h_out      = dem_out_valid && dem_out_ready;
                h_out_data = dem_out_data;
                h_out_last = dem_out_last;

                @(posedge clk);
                #0.2;
                if (dem_error) begin
                    $display("FAIL demap tc=%0d unexpected error!", tc);
                    err_cnt++;
                end
                if (h_in) in_idx++;
                if (h_re) begin
                    if (re_idx >= nof_re_i) begin
                        $display("FAIL demap tc=%0d extra per-RE output %0d!", tc, re_idx);
                        err_cnt++;
                    end else begin
                        if (h_re_llrs !== exp_re_v[re_idx]) begin
                            $display("FAIL demap tc=%0d (qm=%0d) RE %0d:\n  got=%016h\n  exp=%016h",
                                     tc, q_m_i, re_idx, h_re_llrs, exp_re_v[re_idx]);
                            err_cnt++;
                        end
                        if (h_re_last !== (re_idx == (nof_re_i - 1))) begin
                            $display("FAIL demap tc=%0d RE %0d last=%0b exp=%0b",
                                     tc, re_idx, h_re_last, (re_idx == (nof_re_i - 1)));
                            err_cnt++;
                        end
                    end
                    re_idx++;
                end
                if (h_out) begin
                    if (out_idx >= n_out) begin
                        $display("FAIL demap tc=%0d extra 256b beat %0d!", tc, out_idx);
                        err_cnt++;
                    end else begin
                        if (h_out_data !== exp_beats[out_idx]) begin
                            $display("FAIL demap tc=%0d (qm=%0d RE=%0d) beat %0d:\n  got=%064h\n  exp=%064h",
                                     tc, q_m_i, nof_re_i, out_idx, h_out_data, exp_beats[out_idx]);
                            err_cnt++;
                        end
                        if (h_out_last !== (out_idx == (n_out - 1))) begin
                            $display("FAIL demap tc=%0d beat %0d out_last=%0b exp=%0b",
                                     tc, out_idx, h_out_last, (out_idx == (n_out - 1)));
                            err_cnt++;
                        end
                    end
                    out_idx++;
                end
                if (dem_done) saw_done = 1;
                cyc++;
                if (cyc > 20000) $fatal(1, "TIMEOUT in nr_qam_demapper tc=%0d", tc);
            end

            if (in_idx != nof_re_i || re_idx != nof_re_i || out_idx != n_out) begin
                $display("FAIL demap tc=%0d count mismatch in=%0d/%0d re=%0d/%0d out=%0d/%0d",
                         tc, in_idx, nof_re_i, re_idx, nof_re_i, out_idx, n_out);
                err_cnt++;
            end else begin
                demap_pass_cnt++;
            end
            @(negedge clk);
            dem_in_valid  = 1'b0;
            dem_out_ready = 1'b0;
            step_clk(1);
        end
        $fclose(fd);

        // Invalid config error rejection checks
        begin
            logic [3:0]  bad_qm [0:1] = '{4'd5, 4'd4};
            logic [19:0] bad_re [0:1] = '{20'd16, 20'd0};
            for (int k = 0; k < 2; k++) begin
                @(negedge clk);
                dem_qm     = bad_qm[k];
                dem_nof_re = bad_re[k];
                dem_scram  = 1'b0;
                dem_start  = 1'b1;
                @(posedge clk);
                @(negedge clk);
                dem_start  = 1'b0;
                @(posedge clk);
                #0.2;
                if (!dem_error || dem_busy) begin
                    $display("FAIL demap invalid config %0d: error=%0b busy=%0b", k, dem_error, dem_busy);
                    err_cnt++;
                end
            end
        end
        $display("[Suite 4] PASS: %0d demapper vectors + 2 error checks (100%% bit-exact)", demap_pass_cnt);
    endtask

    // =========================================================================
    // Suite 5: End-to-End Modulator -> FP24 AWGN Channel -> Demapper
    // =========================================================================
    task automatic test_e2e();
        int fd, n, rc;
        int q_m_i, n_re_i, e_bits_i, off_i, n_in, n_out;
        logic [31:0]  cinit_i;
        logic [23:0]  scale_h, nv_h;
        logic [255:0] in_beats   [0:15];
        logic [23:0]  noise_re   [0:127];
        logic [23:0]  noise_im   [0:127];
        logic [255:0] exp_beats  [0:31];
        logic signed [7:0] tx_re [0:127];
        logic signed [7:0] tx_im [0:127];
        logic [23:0]  rx_re      [0:127];
        logic [23:0]  rx_im      [0:127];
        logic [255:0] got_beats  [0:31];
        int in_idx, sym_idx, out_idx, cyc, saw_done;

        $display("[Suite 5] Testing End-to-End nr_qam_modulator -> Channel -> nr_qam_demapper...");
        fd = $fopen("e2e_vecs.txt", "r");
        if (fd == 0) $fatal(1, "Cannot open e2e_vecs.txt");
        rc = $fscanf(fd, "%d\n", n);
        if (rc != 1) $fatal(1, "Bad header in e2e_vecs.txt");

        for (int tc = 0; tc < n; tc++) begin
            rc = $fscanf(fd, "%d %d %d %h %d %h %h %d %d\n",
                         q_m_i, n_re_i, e_bits_i, cinit_i, off_i, scale_h, nv_h, n_in, n_out);
            if (rc != 9) $fatal(1, "Bad header in e2e_vecs.txt");
            for (int i = 0; i < n_in; i++) begin
                rc = $fscanf(fd, "%h\n", in_beats[i]);
                if (rc != 1) $fatal(1, "Bad in_beat in e2e_vecs.txt");
            end
            for (int i = 0; i < n_re_i; i++) begin
                rc = $fscanf(fd, "%h %h\n", noise_re[i], noise_im[i]);
                if (rc != 2) $fatal(1, "Bad noise line in e2e_vecs.txt");
            end
            for (int i = 0; i < n_out; i++) begin
                rc = $fscanf(fd, "%h\n", exp_beats[i]);
                if (rc != 1) $fatal(1, "Bad out_beat in e2e_vecs.txt");
            end

            // Step A: Run nr_qam_modulator to produce ci8_t symbols
            @(negedge clk);
            mod_ebits = e_bits_i[19:0];
            mod_qm    = q_m_i[3:0];
            mod_scram = 1'b1;
            mod_cinit = cinit_i[30:0];
            mod_off   = off_i[20:0];
            mod_start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            mod_start = 1'b0;

            in_idx   = 0;
            sym_idx  = 0;
            cyc      = 0;
            saw_done = 0;
            while (!saw_done) begin
                logic h_in, h_out;
                logic [255:0] h_data;
                @(negedge clk);
                mod_out_ready = 1'b1;
                mod_in_valid  = (in_idx < n_in);
                mod_in_data   = (in_idx < n_in) ? in_beats[in_idx] : 256'd0;
                mod_in_last   = (in_idx == (n_in - 1));
                #1.0;
                h_in   = mod_in_valid && mod_in_ready;
                h_out  = mod_out_valid && mod_out_ready;
                h_data = mod_out_data;
                @(posedge clk);
                #0.2;
                if (h_in) in_idx++;
                if (h_out) begin
                    for (int s = 0; s < 16; s++) begin
                        if (sym_idx < n_re_i) begin
                            tx_re[sym_idx] = $signed(h_data[s*16 +: 8]);
                            tx_im[sym_idx] = $signed(h_data[s*16 + 8 +: 8]);
                            sym_idx++;
                        end
                    end
                end
                if (mod_done) saw_done = 1;
                cyc++;
                if (cyc > 20000) $fatal(1, "TIMEOUT in e2e mod tc=%0d: state=%0d rem=%0d inw=%0d gcnt=%0d grdy=%0b",
                    tc, u_mod.state, u_mod.rem_bits, u_mod.in_words, u_mod.gold_cnt_16, u_mod.gold_ready);
            end
            @(negedge clk);
            mod_in_valid  = 1'b0;
            mod_out_ready = 1'b0;

            // Step B: Pass ci8_t symbols through hardware FP24 scaling + AWGN channel
            for (int i = 0; i < n_re_i; i++) begin
                logic [23:0] sc_re, sc_im;
                @(negedge clk); fp_en = 1'b1; mul_a = s8_to_fp24(tx_re[i]); mul_b = scale_h;
                step_clk(MUL_LAT); #0.2; sc_re = mul_y;
                @(negedge clk); add_a = sc_re; add_b = noise_re[i];
                step_clk(ADD_LAT); #0.2; rx_re[i] = add_y;

                @(negedge clk); mul_a = s8_to_fp24(tx_im[i]); mul_b = scale_h;
                step_clk(MUL_LAT); #0.2; sc_im = mul_y;
                @(negedge clk); add_a = sc_im; add_b = noise_im[i];
                step_clk(ADD_LAT); #0.2; rx_im[i] = add_y;
            end

            // Step C: Run nr_qam_demapper and verify bit-exact soft LLRs + 0 hard bit errors!
            @(negedge clk);
            dem_nof_re = n_re_i[19:0];
            dem_qm     = q_m_i[3:0];
            dem_scram  = 1'b1;
            dem_cinit  = cinit_i[30:0];
            dem_off    = off_i[20:0];
            dem_start  = 1'b1;
            @(posedge clk);
            @(negedge clk);
            dem_start  = 1'b0;

            in_idx   = 0;
            out_idx  = 0;
            cyc      = 0;
            saw_done = 0;
            while (!saw_done) begin
                logic h_in, h_out;
                logic [255:0] h_data;
                @(negedge clk);
                dem_out_ready = bp_gen(1, cyc);
                dem_in_valid  = (in_idx < n_re_i);
                dem_in_re     = (in_idx < n_re_i) ? rx_re[in_idx] : 24'd0;
                dem_in_im     = (in_idx < n_re_i) ? rx_im[in_idx] : 24'd0;
                dem_in_nvar   = nv_h;
                dem_in_last   = (in_idx == (n_re_i - 1));
                #1.0;
                h_in   = dem_in_valid && dem_in_ready;
                h_out  = dem_out_valid && dem_out_ready;
                h_data = dem_out_data;
                @(posedge clk);
                #0.2;
                if (h_in) in_idx++;
                if (h_out) begin
                    got_beats[out_idx] = h_data;
                    if (h_data !== exp_beats[out_idx]) begin
                        $display("FAIL e2e tc=%0d (qm=%0d) beat %0d:\n  got=%064h\n  exp=%064h",
                                 tc, q_m_i, out_idx, h_data, exp_beats[out_idx]);
                        err_cnt++;
                    end
                    out_idx++;
                end
                if (dem_done) saw_done = 1;
                cyc++;
                if (cyc > 20000) $fatal(1, "TIMEOUT in e2e demap tc=%0d", tc);
            end
            @(negedge clk);
            dem_in_valid  = 1'b0;
            dem_out_ready = 1'b0;

            // Verify 0 hard-decision bit errors against original MSB-first coded bits!
            for (int k = 0; k < e_bits_i; k++) begin
                int in_beat_i, in_byte_i, in_bit_i;
                int out_beat_i, out_byte_i;
                logic orig_b, hard_b;
                logic signed [7:0] llr_v;
                in_beat_i  = k >> 8;
                in_byte_i  = (k >> 3) & 31;
                in_bit_i   = 7 - (k & 7);
                orig_b     = in_beats[in_beat_i][in_byte_i*8 + in_bit_i];

                out_beat_i = k >> 5;
                out_byte_i = k & 31;
                llr_v      = $signed(got_beats[out_beat_i][out_byte_i*8 +: 8]);
                hard_b     = (llr_v < 8'sd0);
                if (hard_b !== orig_b) begin
                    $display("FAIL e2e tc=%0d (qm=%0d) bit %0d: hard=%0b orig=%0b llr=%0d",
                             tc, q_m_i, k, hard_b, orig_b, llr_v);
                    err_cnt++;
                end
            end
            e2e_pass_cnt++;
        end
        $fclose(fd);
        $display("[Suite 5] PASS: %0d E2E mod->channel->demap cases (0 bit errors, 100%% bit-exact)", e2e_pass_cnt);
    endtask

    // =========================================================================
    // Main Simulation Sequence
    // =========================================================================
    initial begin
        rst          = 1'b1;
        fp_en        = 1'b1;
        mul_a        = 24'd0; mul_b = 24'd0;
        add_a        = 24'd0; add_b = 24'd0;
        rcp_a        = 24'd0;
        g64_init     = 1'b0; g64_cinit = 31'd0; g64_off = 21'd0; g64_step = 1'b0;
        g8_init      = 1'b0; g8_cinit  = 31'd0; g8_off  = 21'd0; g8_step  = 1'b0;
        mod_start    = 1'b0; mod_ebits = 20'd0; mod_qm = 4'd2; mod_scram = 1'b0;
        mod_cinit    = 31'd0; mod_off = 21'd0;
        mod_in_valid = 1'b0; mod_in_data = 256'd0; mod_in_last = 1'b0; mod_out_ready = 1'b0;
        dem_start    = 1'b0; dem_nof_re = 20'd0; dem_qm = 4'd2; dem_scram = 1'b0;
        dem_cinit    = 31'd0; dem_off = 21'd0;
        dem_in_valid = 1'b0; dem_in_re = 24'd0; dem_in_im = 24'd0; dem_in_nvar = 24'd0;
        dem_in_last  = 1'b0; dem_out_ready = 1'b0;

        err_cnt        = 0;
        fp24_mul_cnt   = 0;
        fp24_add_cnt   = 0;
        fp24_rcp_cnt   = 0;
        gold_pass_cnt  = 0;
        mod_pass_cnt   = 0;
        demap_pass_cnt = 0;
        e2e_pass_cnt   = 0;

        step_clk(5);
        @(negedge clk);
        rst = 1'b0;
        step_clk(2);

        test_fp24();
        test_gold();
        test_modulator();
        test_demapper();
        test_e2e();

        if (err_cnt == 0) begin
            $display("============================================================");
            $display("NR_PHASE5A_PASS (mul=%0d add=%0d rcp=%0d gold=%0d mod=%0d demap=%0d e2e=%0d)",
                     fp24_mul_cnt, fp24_add_cnt, fp24_rcp_cnt,
                     gold_pass_cnt, mod_pass_cnt, demap_pass_cnt, e2e_pass_cnt);
            $display("============================================================");
        end else begin
            $fatal(1, "NR_PHASE5A_FAIL: %0d errors detected!", err_cnt);
        end
        $finish;
    end
endmodule
