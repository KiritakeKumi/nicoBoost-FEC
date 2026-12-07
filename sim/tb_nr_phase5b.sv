// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps

module tb_nr_phase5b;
    import nr_fp24_pkg::*;

    logic clk;
    logic rst;

    initial clk = 1'b0;
    always #2 clk = ~clk; // 250 MHz

    // =========================================================================
    // DUT 1: nr_mimo_equalizer
    // =========================================================================
    logic                eq_start;
    logic [19:0]         eq_nof_re;
    logic [1:0]          eq_nof_layers;
    logic [2:0]          eq_nof_ports;
    logic [23:0]         eq_tx_scaling;
    logic [23:0]         eq_nvar0, eq_nvar1, eq_nvar2, eq_nvar3;
    logic                eq_in_valid, eq_in_ready, eq_in_last;
    logic [0:3][15:0]    eq_in_y_re, eq_in_y_im;
    logic [0:3][15:0]    eq_in_h0_re, eq_in_h0_im;
    logic [0:3][15:0]    eq_in_h1_re, eq_in_h1_im;
    logic                eq_out_valid, eq_out_ready, eq_out_last;
    logic [23:0]         eq_out_re, eq_out_im, eq_out_nvar;
    logic [31:0]         eq_sinr_sum_fp32, eq_sinr_valid_cnt;
    logic                eq_busy, eq_done, eq_error;

    nr_mimo_equalizer u_eq (
        .clk               (clk),
        .rst               (rst),
        .start             (eq_start),
        .nof_re            (eq_nof_re),
        .nof_layers        (eq_nof_layers),
        .nof_ports         (eq_nof_ports),
        .tx_scaling_fp24   (eq_tx_scaling),
        .nvar0_fp24        (eq_nvar0),
        .nvar1_fp24        (eq_nvar1),
        .nvar2_fp24        (eq_nvar2),
        .nvar3_fp24        (eq_nvar3),
        .in_valid          (eq_in_valid),
        .in_ready          (eq_in_ready),
        .in_y_re           (eq_in_y_re),
        .in_y_im           (eq_in_y_im),
        .in_h0_re          (eq_in_h0_re),
        .in_h0_im          (eq_in_h0_im),
        .in_h1_re          (eq_in_h1_re),
        .in_h1_im          (eq_in_h1_im),
        .in_last           (eq_in_last),
        .out_valid         (eq_out_valid),
        .out_ready         (eq_out_ready),
        .out_re_fp24       (eq_out_re),
        .out_im_fp24       (eq_out_im),
        .out_nvar_fp24     (eq_out_nvar),
        .out_last          (eq_out_last),
        .sinr_nvar_sum_fp32(eq_sinr_sum_fp32),
        .sinr_valid_cnt    (eq_sinr_valid_cnt),
        .busy              (eq_busy),
        .done              (eq_done),
        .error             (eq_error)
    );

    // =========================================================================
    // DUT 2: nr_dmrs_ch_est
    // =========================================================================
    logic        dm_start;
    logic [8:0]  dm_nof_prb;
    logic [1:0]  dm_nof_layers;
    logic [30:0] dm_c_init;
    logic [11:0] dm_pilot_offset;
    logic [23:0] dm_beta_scale;
    logic        dm_in_valid, dm_in_ready, dm_in_last;
    logic [15:0] dm_in_y_re, dm_in_y_im;
    logic        dm_out_valid, dm_out_ready, dm_out_layer, dm_out_last;
    logic [15:0] dm_out_h_re, dm_out_h_im;
    logic [31:0] dm_noise_var_fp32;
    logic        dm_busy, dm_done, dm_error;

    nr_dmrs_ch_est u_dmrs (
        .clk            (clk),
        .rst            (rst),
        .start          (dm_start),
        .nof_prb        (dm_nof_prb),
        .nof_layers     (dm_nof_layers),
        .c_init         (dm_c_init),
        .pilot_offset   (dm_pilot_offset),
        .beta_scale_fp24(dm_beta_scale),
        .in_valid       (dm_in_valid),
        .in_ready       (dm_in_ready),
        .in_y_re_bf16   (dm_in_y_re),
        .in_y_im_bf16   (dm_in_y_im),
        .in_last        (dm_in_last),
        .out_valid      (dm_out_valid),
        .out_ready      (dm_out_ready),
        .out_layer      (dm_out_layer),
        .out_h_re_bf16  (dm_out_h_re),
        .out_h_im_bf16  (dm_out_h_im),
        .out_last       (dm_out_last),
        .noise_var_fp32 (dm_noise_var_fp32),
        .busy           (dm_busy),
        .done           (dm_done),
        .error          (dm_error)
    );

    // =========================================================================
    // DUT 3: nr_pdsch_precoder
    // =========================================================================
    logic                  pr_start;
    logic [19:0]           pr_nof_re;
    logic [1:0]            pr_nof_layers;
    logic [2:0]            pr_nof_ports;
    logic [0:3][0:1][15:0] pr_w_re, pr_w_im;
    logic                  pr_in_valid, pr_in_ready, pr_in_last;
    logic signed [7:0]     pr_l0_re, pr_l0_im, pr_l1_re, pr_l1_im;
    logic                  pr_out_valid, pr_out_ready, pr_out_last;
    logic [0:3][15:0]      pr_out_re, pr_out_im;
    logic                  pr_busy, pr_done, pr_error;

    nr_pdsch_precoder u_prec (
        .clk          (clk),
        .rst          (rst),
        .start        (pr_start),
        .nof_re       (pr_nof_re),
        .nof_layers   (pr_nof_layers),
        .nof_ports    (pr_nof_ports),
        .w_re_bf16    (pr_w_re),
        .w_im_bf16    (pr_w_im),
        .in_valid     (pr_in_valid),
        .in_ready     (pr_in_ready),
        .in_l0_re     (pr_l0_re),
        .in_l0_im     (pr_l0_im),
        .in_l1_re     (pr_l1_re),
        .in_l1_im     (pr_l1_im),
        .in_last      (pr_in_last),
        .out_valid    (pr_out_valid),
        .out_ready    (pr_out_ready),
        .out_p_re_bf16(pr_out_re),
        .out_p_im_bf16(pr_out_im),
        .out_last     (pr_out_last),
        .busy         (pr_busy),
        .done         (pr_done),
        .error        (pr_error)
    );

    // =========================================================================
    // Helper Functions & Shared Buffers
    // =========================================================================
    int total_checks = 0;
    int total_errors = 0;

    function automatic shortreal bits_to_sreal(input logic [31:0] u);
        return $bitstoshortreal(u);
    endfunction

    // Equalizer test storage
    logic [15:0] eq_vec_yr  [0:255][0:3];
    logic [15:0] eq_vec_yi  [0:255][0:3];
    logic [15:0] eq_vec_h0r [0:255][0:3];
    logic [15:0] eq_vec_h0i [0:255][0:3];
    logic [15:0] eq_vec_h1r [0:255][0:3];
    logic [15:0] eq_vec_h1i [0:255][0:3];
    logic [23:0] eq_exp_re  [0:511];
    logic [23:0] eq_exp_im  [0:511];
    logic [23:0] eq_exp_nv  [0:511];

    // DMRS test storage (max 51 PRBs -> 306 pilots, 1224 outputs)
    logic [15:0] dm_vec_yr  [0:2047];
    logic [15:0] dm_vec_yi  [0:2047];
    logic        dm_exp_l   [0:8191];
    logic [15:0] dm_exp_hr  [0:8191];
    logic [15:0] dm_exp_hi  [0:8191];

    // Precoder test storage
    logic signed [7:0] pr_vec_l0r [0:255];
    logic signed [7:0] pr_vec_l0i [0:255];
    logic signed [7:0] pr_vec_l1r [0:255];
    logic signed [7:0] pr_vec_l1i [0:255];
    logic [15:0]       pr_exp_re  [0:255][0:3];
    logic [15:0]       pr_exp_im  [0:255][0:3];

    // =========================================================================
    // Test 1: nr_mimo_equalizer
    // =========================================================================
    task automatic run_equalizer_tests();
        int fd, rc, n_cases;
        string cname;
        int n_re, n_layers, n_ports, exp_sinr_cnt;
        logic [23:0] tx_h, nv0, nv1, nv2, nv3;
        logic [31:0] exp_sinr_sum_bits;
        int lfsr;

        fd = $fopen("eq_vectors.txt", "r");
        if (fd == 0) begin
            $display("FATAL: cannot open eq_vectors.txt");
            $fatal(1);
        end
        rc = $fscanf(fd, "%d\n", n_cases);
        if (rc != 1) $fatal(1);

        // First test invalid config rejection (2 layers x 1 port)
        @(posedge clk);
        eq_nof_re     <= 20'd4;
        eq_nof_layers <= 2'd2;
        eq_nof_ports  <= 3'd1;
        eq_start      <= 1'b1;
        @(posedge clk);
        eq_start      <= 1'b0;
        @(posedge clk);
        if (!eq_error || eq_busy) begin
            $display("FAIL [eq_invalid_cfg]: expected error=1 busy=0, got error=%0b busy=%0b", eq_error, eq_busy);
            total_errors++;
        end else begin
            total_checks++;
            $display("PASS [eq_invalid_cfg]: rejected invalid 2x1 config cleanly");
        end

        lfsr = 32'h1ACE_B00C;

        for (int c = 0; c < n_cases; c++) begin
            int in_idx, out_idx, exp_out_cnt, cyc, case_errs;
            bit done_seen;
            shortreal got_sum, exp_sum, diff_sum, tol_sum;

            rc = $fscanf(fd, "%s %d %d %d %h %h %h %h %h %d %h\n",
                         cname, n_re, n_layers, n_ports, tx_h,
                         nv0, nv1, nv2, nv3, exp_sinr_cnt, exp_sinr_sum_bits);
            if (rc != 11) $fatal(1);

            for (int i = 0; i < n_re; i++) begin
                for (int p = 0; p < 4; p++) begin
                    rc = $fscanf(fd, "%h %h %h %h %h %h",
                                 eq_vec_yr[i][p], eq_vec_yi[i][p],
                                 eq_vec_h0r[i][p], eq_vec_h0i[i][p],
                                 eq_vec_h1r[i][p], eq_vec_h1i[i][p]);
                    if (rc != 6) $fatal(1);
                end
            end

            exp_out_cnt = n_re * n_layers;
            for (int k = 0; k < exp_out_cnt; k++) begin
                rc = $fscanf(fd, "%h %h %h", eq_exp_re[k], eq_exp_im[k], eq_exp_nv[k]);
                if (rc != 3) $fatal(1);
            end

            // Launch DUT
            @(posedge clk);
            eq_nof_re     <= n_re[19:0];
            eq_nof_layers <= n_layers[1:0];
            eq_nof_ports  <= n_ports[2:0];
            eq_tx_scaling <= tx_h;
            eq_nvar0      <= nv0;
            eq_nvar1      <= nv1;
            eq_nvar2      <= nv2;
            eq_nvar3      <= nv3;
            eq_in_valid   <= 1'b0;
            eq_out_ready  <= 1'b0;
            eq_start      <= 1'b1;
            @(posedge clk);
            eq_start      <= 1'b0;

            in_idx    = 0;
            out_idx   = 0;
            cyc       = 0;
            case_errs = 0;
            done_seen = 1'b0;

            while (!done_seen) begin
                logic want_in, want_out;
                lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                // Aggressive random bubbles + heavy backpressure (stall ~40% of cycles)
                want_in  = (in_idx < n_re) && ((c == 0) ? 1'b1 : (lfsr[2:0] != 3'd0));
                want_out = (c == 0) ? 1'b1 : (lfsr[4:3] != 2'd0 && (lfsr[7:5] != 3'd3));

                eq_in_valid  <= want_in;
                eq_in_last   <= (in_idx == (n_re - 1));
                eq_out_ready <= want_out;
                if (in_idx < n_re) begin
                    for (int p = 0; p < 4; p++) begin
                        eq_in_y_re[p]  <= eq_vec_yr[in_idx][p];
                        eq_in_y_im[p]  <= eq_vec_yi[in_idx][p];
                        eq_in_h0_re[p] <= eq_vec_h0r[in_idx][p];
                        eq_in_h0_im[p] <= eq_vec_h0i[in_idx][p];
                        eq_in_h1_re[p] <= eq_vec_h1r[in_idx][p];
                        eq_in_h1_im[p] <= eq_vec_h1i[in_idx][p];
                    end
                end

                @(posedge clk);
                if (eq_in_valid && eq_in_ready) begin
                    in_idx++;
                end
                if (eq_out_valid && eq_out_ready) begin
                    if (out_idx >= exp_out_cnt) begin
                        $display("FAIL [%s]: extra output beat %0d", cname, out_idx);
                        case_errs++;
                    end else begin
                        if (eq_out_re !== eq_exp_re[out_idx] ||
                            eq_out_im !== eq_exp_im[out_idx] ||
                            eq_out_nvar !== eq_exp_nv[out_idx] ||
                            eq_out_last !== (out_idx == (exp_out_cnt - 1))) begin
                            if (case_errs < 8) begin
                                $display("FAIL [%s] beat %0d: got=(%06h,%06h,nv=%06h,last=%0b) exp=(%06h,%06h,nv=%06h,last=%0b)",
                                         cname, out_idx, eq_out_re, eq_out_im, eq_out_nvar, eq_out_last,
                                         eq_exp_re[out_idx], eq_exp_im[out_idx], eq_exp_nv[out_idx],
                                         (out_idx == (exp_out_cnt - 1)));
                            end
                            case_errs++;
                        end
                        total_checks++;
                    end
                    out_idx++;
                end
                if (eq_done) begin
                    done_seen = 1'b1;
                end
                cyc++;
                if (cyc > 20000) begin
                    $display("FATAL [%s]: timeout waiting for eq_done (in=%0d/%0d out=%0d/%0d)",
                             cname, in_idx, n_re, out_idx, exp_out_cnt);
                    $fatal(1);
                end
            end

            eq_in_valid  <= 1'b0;
            eq_out_ready <= 1'b0;

            if (out_idx != exp_out_cnt) begin
                $display("FAIL [%s]: output count mismatch got=%0d exp=%0d", cname, out_idx, exp_out_cnt);
                case_errs++;
            end
            if (eq_sinr_valid_cnt !== exp_sinr_cnt[31:0]) begin
                $display("FAIL [%s]: sinr_valid_cnt mismatch got=%0d exp=%0d", cname, eq_sinr_valid_cnt, exp_sinr_cnt);
                case_errs++;
            end else begin
                total_checks++;
            end

            got_sum  = bits_to_sreal(eq_sinr_sum_fp32);
            exp_sum  = bits_to_sreal(exp_sinr_sum_bits);
            diff_sum = (got_sum >= exp_sum) ? (got_sum - exp_sum) : (exp_sum - got_sum);
            tol_sum  = (exp_sum * 0.005) + 1.0e-5;
            if (exp_sinr_cnt == 0) begin
                if (eq_sinr_sum_fp32 !== 32'd0) begin
                    $display("FAIL [%s]: sinr_sum expected 0, got %08h", cname, eq_sinr_sum_fp32);
                    case_errs++;
                end else begin
                    total_checks++;
                end
            end else if (diff_sum > tol_sum) begin
                $display("FAIL [%s]: sinr_sum mismatch got=%f (%08h) exp=%f (%08h)",
                         cname, got_sum, eq_sinr_sum_fp32, exp_sum, exp_sinr_sum_bits);
                case_errs++;
            end else begin
                total_checks++;
            end

            total_errors += case_errs;
            if (case_errs == 0) begin
                $display("PASS [%s]: %0d beats BIT-EXACT, sinr_cnt=%0d, sinr_sum=%0.5f (%0d cyc)",
                         cname, exp_out_cnt, eq_sinr_valid_cnt, got_sum, cyc);
            end
        end
        $fclose(fd);
    endtask

    // =========================================================================
    // Test 2: nr_dmrs_ch_est
    // =========================================================================
    task automatic run_dmrs_tests();
        int fd, rc, n_cases;
        string cname;
        int nof_prb, nof_layers, pil_off;
        logic [31:0] c_init_u, exp_nv_bits;
        logic [23:0] beta_h;
        int lfsr;

        fd = $fopen("dmrs_vectors.txt", "r");
        if (fd == 0) begin
            $display("FATAL: cannot open dmrs_vectors.txt");
            $fatal(1);
        end
        rc = $fscanf(fd, "%d\n", n_cases);
        if (rc != 1) $fatal(1);

        // Invalid config check (nof_prb=0)
        @(posedge clk);
        dm_nof_prb    <= 9'd0;
        dm_nof_layers <= 2'd1;
        dm_start      <= 1'b1;
        @(posedge clk);
        dm_start      <= 1'b0;
        @(posedge clk);
        if (!dm_error || dm_busy) begin
            $display("FAIL [dmrs_invalid_cfg]: expected error=1 busy=0");
            total_errors++;
        end else begin
            total_checks++;
            $display("PASS [dmrs_invalid_cfg]: rejected invalid nof_prb=0 cleanly");
        end

        lfsr = 32'h5EED_CAFE;

        for (int c = 0; c < n_cases; c++) begin
            int n_pil, exp_out_cnt, in_idx, out_idx, cyc, case_errs;
            bit done_seen;

            rc = $fscanf(fd, "%s %d %d %h %d %h %h\n",
                         cname, nof_prb, nof_layers, c_init_u, pil_off, beta_h, exp_nv_bits);
            if (rc != 7) $fatal(1);

            n_pil       = 6 * nof_prb;
            exp_out_cnt = 12 * nof_prb * nof_layers;

            for (int m = 0; m < n_pil; m++) begin
                rc = $fscanf(fd, "%h %h", dm_vec_yr[m], dm_vec_yi[m]);
                if (rc != 2) $fatal(1);
            end
            for (int k = 0; k < exp_out_cnt; k++) begin
                int l_i;
                rc = $fscanf(fd, "%d %h %h", l_i, dm_exp_hr[k], dm_exp_hi[k]);
                if (rc != 3) $fatal(1);
                dm_exp_l[k] = l_i[0];
            end

            @(posedge clk);
            dm_nof_prb      <= nof_prb[8:0];
            dm_nof_layers   <= nof_layers[1:0];
            dm_c_init       <= c_init_u[30:0];
            dm_pilot_offset <= pil_off[11:0];
            dm_beta_scale   <= beta_h;
            dm_in_valid     <= 1'b0;
            dm_out_ready    <= 1'b0;
            dm_start        <= 1'b1;
            @(posedge clk);
            dm_start        <= 1'b0;

            in_idx    = 0;
            out_idx   = 0;
            cyc       = 0;
            case_errs = 0;
            done_seen = 1'b0;

            while (!done_seen) begin
                logic want_in, want_out;
                lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                want_in  = (in_idx < n_pil) && ((c == 0) ? 1'b1 : (lfsr[1:0] != 2'd0));
                want_out = (c == 0) ? 1'b1 : (lfsr[3:2] != 2'd0);

                dm_in_valid  <= want_in;
                dm_in_last   <= (in_idx == (n_pil - 1));
                dm_out_ready <= want_out;
                if (in_idx < n_pil) begin
                    dm_in_y_re <= dm_vec_yr[in_idx];
                    dm_in_y_im <= dm_vec_yi[in_idx];
                end

                @(posedge clk);
                if (dm_in_valid && dm_in_ready) begin
                    in_idx++;
                end
                if (dm_out_valid && dm_out_ready) begin
                    if (out_idx >= exp_out_cnt) begin
                        $display("FAIL [%s]: extra output beat %0d", cname, out_idx);
                        case_errs++;
                    end else begin
                        if (dm_out_layer !== dm_exp_l[out_idx] ||
                            dm_out_h_re  !== dm_exp_hr[out_idx] ||
                            dm_out_h_im  !== dm_exp_hi[out_idx] ||
                            dm_out_last  !== (out_idx == (exp_out_cnt - 1))) begin
                            if (case_errs < 8) begin
                                $display("FAIL [%s] beat %0d: got=(L%0b,%04h,%04h,last=%0b) exp=(L%0b,%04h,%04h,last=%0b)",
                                         cname, out_idx, dm_out_layer, dm_out_h_re, dm_out_h_im, dm_out_last,
                                         dm_exp_l[out_idx], dm_exp_hr[out_idx], dm_exp_hi[out_idx],
                                         (out_idx == (exp_out_cnt - 1)));
                            end
                            case_errs++;
                        end
                        total_checks++;
                    end
                    out_idx++;
                end
                if (dm_done) begin
                    done_seen = 1'b1;
                end
                cyc++;
                if (cyc > 80000) begin
                    $display("FATAL [%s]: timeout waiting for dm_done (in=%0d/%0d out=%0d/%0d)",
                             cname, in_idx, n_pil, out_idx, exp_out_cnt);
                    $fatal(1);
                end
            end

            dm_in_valid  <= 1'b0;
            dm_out_ready <= 1'b0;

            if (out_idx != exp_out_cnt) begin
                $display("FAIL [%s]: output count mismatch got=%0d exp=%0d", cname, out_idx, exp_out_cnt);
                case_errs++;
            end
            if (dm_noise_var_fp32 !== exp_nv_bits) begin
                $display("FAIL [%s]: noise_var_fp32 mismatch got=%08h (%f) exp=%08h (%f)",
                         cname, dm_noise_var_fp32, bits_to_sreal(dm_noise_var_fp32),
                         exp_nv_bits, bits_to_sreal(exp_nv_bits));
                case_errs++;
            end else begin
                total_checks++;
            end

            total_errors += case_errs;
            if (case_errs == 0) begin
                $display("PASS [%s]: %0d SCs + noise_var=%08h (%0.6f) 100%% BIT-EXACT (%0d cyc)",
                         cname, exp_out_cnt, dm_noise_var_fp32, bits_to_sreal(dm_noise_var_fp32), cyc);
            end
        end
        $fclose(fd);
    endtask

    // =========================================================================
    // Test 3: nr_pdsch_precoder
    // =========================================================================
    task automatic run_precoder_tests();
        int fd, rc, n_cases;
        string cname;
        int n_re, n_layers, n_ports;
        int lfsr;

        fd = $fopen("prec_vectors.txt", "r");
        if (fd == 0) begin
            $display("FATAL: cannot open prec_vectors.txt");
            $fatal(1);
        end
        rc = $fscanf(fd, "%d\n", n_cases);
        if (rc != 1) $fatal(1);

        // Invalid config check (nof_ports=3)
        @(posedge clk);
        pr_nof_re     <= 20'd8;
        pr_nof_layers <= 2'd1;
        pr_nof_ports  <= 3'd3;
        pr_start      <= 1'b1;
        @(posedge clk);
        pr_start      <= 1'b0;
        @(posedge clk);
        if (!pr_error || pr_busy) begin
            $display("FAIL [prec_invalid_cfg]: expected error=1 busy=0");
            total_errors++;
        end else begin
            total_checks++;
            $display("PASS [prec_invalid_cfg]: rejected invalid nof_ports=3 cleanly");
        end

        lfsr = 32'hDEAD_BEEF;

        for (int c = 0; c < n_cases; c++) begin
            int in_idx, out_idx, cyc, case_errs;
            bit done_seen;
            logic [15:0] wr_tmp, wi_tmp;

            rc = $fscanf(fd, "%s %d %d %d", cname, n_re, n_layers, n_ports);
            if (rc != 4) $fatal(1);
            for (int p = 0; p < 4; p++) begin
                for (int l = 0; l < 2; l++) begin
                    rc = $fscanf(fd, "%h %h", wr_tmp, wi_tmp);
                    if (rc != 2) $fatal(1);
                    pr_w_re[p][l] <= wr_tmp;
                    pr_w_im[p][l] <= wi_tmp;
                end
            end

            for (int i = 0; i < n_re; i++) begin
                logic [7:0] b0, b1, b2, b3;
                rc = $fscanf(fd, "%h %h %h %h", b0, b1, b2, b3);
                if (rc != 4) $fatal(1);
                pr_vec_l0r[i] = signed'(b0);
                pr_vec_l0i[i] = signed'(b1);
                pr_vec_l1r[i] = signed'(b2);
                pr_vec_l1i[i] = signed'(b3);
                for (int p = 0; p < 4; p++) begin
                    rc = $fscanf(fd, "%h %h", pr_exp_re[i][p], pr_exp_im[i][p]);
                    if (rc != 2) $fatal(1);
                end
            end

            @(posedge clk);
            pr_nof_re     <= n_re[19:0];
            pr_nof_layers <= n_layers[1:0];
            pr_nof_ports  <= n_ports[2:0];
            pr_in_valid   <= 1'b0;
            pr_out_ready  <= 1'b0;
            pr_start      <= 1'b1;
            @(posedge clk);
            pr_start      <= 1'b0;

            in_idx    = 0;
            out_idx   = 0;
            cyc       = 0;
            case_errs = 0;
            done_seen = 1'b0;

            while (!done_seen) begin
                logic want_in, want_out;
                lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                want_in  = (in_idx < n_re) && ((c == 0) ? 1'b1 : (lfsr[1:0] != 2'd0));
                want_out = (c == 0) ? 1'b1 : (lfsr[4:3] != 2'd0);

                pr_in_valid  <= want_in;
                pr_in_last   <= (in_idx == (n_re - 1));
                pr_out_ready <= want_out;
                if (in_idx < n_re) begin
                    pr_l0_re <= pr_vec_l0r[in_idx];
                    pr_l0_im <= pr_vec_l0i[in_idx];
                    pr_l1_re <= pr_vec_l1r[in_idx];
                    pr_l1_im <= pr_vec_l1i[in_idx];
                end

                @(posedge clk);
                if (pr_in_valid && pr_in_ready) begin
                    in_idx++;
                end
                if (pr_out_valid && pr_out_ready) begin
                    if (out_idx >= n_re) begin
                        $display("FAIL [%s]: extra output beat %0d", cname, out_idx);
                        case_errs++;
                    end else begin
                        bit beat_err;
                        beat_err = (pr_out_last !== (out_idx == (n_re - 1)));
                        for (int p = 0; p < 4; p++) begin
                            if (pr_out_re[p] !== pr_exp_re[out_idx][p] ||
                                pr_out_im[p] !== pr_exp_im[out_idx][p]) begin
                                beat_err = 1'b1;
                            end
                        end
                        if (beat_err) begin
                            if (case_errs < 8) begin
                                $display("FAIL [%s] beat %0d: p0 got=(%04h,%04h) exp=(%04h,%04h) last=%0b",
                                         cname, out_idx, pr_out_re[0], pr_out_im[0],
                                         pr_exp_re[out_idx][0], pr_exp_im[out_idx][0], pr_out_last);
                            end
                            case_errs++;
                        end
                        total_checks++;
                    end
                    out_idx++;
                end
                if (pr_done) begin
                    done_seen = 1'b1;
                end
                cyc++;
                if (cyc > 10000) begin
                    $display("FATAL [%s]: timeout waiting for pr_done", cname);
                    $fatal(1);
                end
            end

            pr_in_valid  <= 1'b0;
            pr_out_ready <= 1'b0;

            if (out_idx != n_re) begin
                $display("FAIL [%s]: output count mismatch got=%0d exp=%0d", cname, out_idx, n_re);
                case_errs++;
            end

            total_errors += case_errs;
            if (case_errs == 0) begin
                $display("PASS [%s]: %0d REs x %0d ports 100%% BIT-EXACT (%0d cyc)",
                         cname, n_re, n_ports, cyc);
            end
        end
        $fclose(fd);
    endtask

    // =========================================================================
    // Main Entry
    // =========================================================================
    initial begin
        rst             = 1'b1;
        eq_start        = 1'b0;
        eq_nof_re       = 20'd0;
        eq_nof_layers   = 2'd1;
        eq_nof_ports    = 3'd1;
        eq_tx_scaling   = FP24_ONE;
        eq_nvar0        = FP24_ZERO;
        eq_nvar1        = FP24_ZERO;
        eq_nvar2        = FP24_ZERO;
        eq_nvar3        = FP24_ZERO;
        eq_in_valid     = 1'b0;
        eq_in_last      = 1'b0;
        eq_in_y_re      = '0;
        eq_in_y_im      = '0;
        eq_in_h0_re     = '0;
        eq_in_h0_im     = '0;
        eq_in_h1_re     = '0;
        eq_in_h1_im     = '0;
        eq_out_ready    = 1'b0;

        dm_start        = 1'b0;
        dm_nof_prb      = 9'd1;
        dm_nof_layers   = 2'd1;
        dm_c_init       = 31'd0;
        dm_pilot_offset = 12'd0;
        dm_beta_scale   = FP24_ONE;
        dm_in_valid     = 1'b0;
        dm_in_last      = 1'b0;
        dm_in_y_re      = 16'd0;
        dm_in_y_im      = 16'd0;
        dm_out_ready    = 1'b0;

        pr_start        = 1'b0;
        pr_nof_re       = 20'd0;
        pr_nof_layers   = 2'd1;
        pr_nof_ports    = 3'd1;
        pr_w_re         = '0;
        pr_w_im         = '0;
        pr_in_valid     = 1'b0;
        pr_in_last      = 1'b0;
        pr_l0_re        = 8'sd0;
        pr_l0_im        = 8'sd0;
        pr_l1_re        = 8'sd0;
        pr_l1_im        = 8'sd0;
        pr_out_ready    = 1'b0;

        repeat (5) @(posedge clk);
        rst = 1'b0;
        repeat (2) @(posedge clk);

        $display("=== Phase 5B-1: nr_mimo_equalizer ===");
        run_equalizer_tests();

        $display("=== Phase 5B-2: nr_dmrs_ch_est ===");
        run_dmrs_tests();

        $display("=== Phase 5B-3: nr_pdsch_precoder ===");
        run_precoder_tests();

        $display("=== Phase 5B Summary: checks=%0d errors=%0d ===", total_checks, total_errors);
        if (total_errors == 0) begin
            $display("NR_PHASE5B_PASS");
        end else begin
            $display("NR_PHASE5B_FAIL");
            $fatal(1);
        end
        $finish;
    end
endmodule
