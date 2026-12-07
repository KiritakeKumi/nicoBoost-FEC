// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// Self-Checking Verification Testbench for Track B2:
//   - nr_ldpc_decoder_full (BG1 & BG2, Z=2,15,64,352,384, frozen 8/10/8 NMS 0.75)
//   - nr_rate_dematcher    (TS 38.212 5.4.2 deinterleave + circular wrap + HARQ IR)
//   - End-to-End Chained HARQ IR (RV0 fail -> RV0+RV2 combine -> LDPC pass)
//   - Invalid-parameter deterministic error rejection & post-error recovery
//   - Exact cycle counts & projected 250 MHz throughput telemetry
// ============================================================================
module tb_nr_ldpc_decoder_full;
    localparam int DW = 256;

    logic clk;
    logic rst;

    initial clk = 1'b0;
    always #2 clk = ~clk; // 250 MHz (4.0 ns period)

    // ------------------------------------------------------------------------
    // DUT 1: nr_ldpc_decoder_full
    // ------------------------------------------------------------------------
    logic          dec_start;
    logic          dec_bg;
    logic [8:0]    dec_z;
    logic [14:0]   dec_n_cb;
    logic [13:0]   dec_n_filler;
    logic [5:0]    dec_iter_limit;
    logic          dec_early_stop;
    logic          dec_force_full;
    logic [1:0]    dec_crc_mode;
    logic          dec_in_valid;
    logic          dec_in_ready;
    logic [DW-1:0] dec_in_data;
    logic          dec_out_valid;
    logic          dec_out_ready;
    logic [DW-1:0] dec_out_data;
    logic          dec_out_last;
    logic          dec_busy;
    logic          dec_done;
    logic          dec_error;
    logic          dec_converged;
    logic          dec_crc_pass;
    logic [5:0]    dec_actual_iters;
    logic [14:0]   dec_syn_weight;
    logic [5:0]    dec_active_rows;

    nr_ldpc_decoder_full #(
        .P                     (64),
        .W_CH                  (8),
        .W_V                   (10),
        .W_C                   (8),
        .IN_DATA_WIDTH         (DW),
        .OUT_DATA_WIDTH        (DW),
        .BIT_ORDER_MSB_IN_BYTE (1'b0)
    ) dut_dec (
        .clk             (clk),
        .rst             (rst),
        .start           (dec_start),
        .basegraph       (dec_bg),
        .z               (dec_z),
        .n_cb            (dec_n_cb),
        .n_filler        (dec_n_filler),
        .iteration_limit (dec_iter_limit),
        .early_stop      (dec_early_stop),
        .force_full_rows (dec_force_full),
        .crc_mode        (dec_crc_mode),
        .in_valid        (dec_in_valid),
        .in_ready        (dec_in_ready),
        .in_data         (dec_in_data),
        .out_valid       (dec_out_valid),
        .out_ready       (dec_out_ready),
        .out_data        (dec_out_data),
        .out_last        (dec_out_last),
        .busy            (dec_busy),
        .done            (dec_done),
        .error           (dec_error),
        .converged       (dec_converged),
        .crc_pass        (dec_crc_pass),
        .actual_iters    (dec_actual_iters),
        .syndrome_weight (dec_syn_weight),
        .active_rows     (dec_active_rows)
    );

    // ------------------------------------------------------------------------
    // DUT 2: nr_rate_dematcher
    // ------------------------------------------------------------------------
    logic          dm_start;
    logic          dm_bg;
    logic [8:0]    dm_z;
    logic [1:0]    dm_rv;
    logic [3:0]    dm_qm;
    logic [16:0]   dm_e_len;
    logic [14:0]   dm_n_cb;
    logic [13:0]   dm_n_filler;
    logic          dm_harq_in_en;
    logic          dm_harq_out_en;
    logic          dm_in_valid;
    logic          dm_in_ready;
    logic [DW-1:0] dm_in_data;
    logic          dm_harq_in_valid;
    logic          dm_harq_in_ready;
    logic [DW-1:0] dm_harq_in_data;
    logic          dm_out_valid;
    logic          dm_out_ready;
    logic [DW-1:0] dm_out_data;
    logic          dm_out_last;
    logic          dm_harq_out_valid;
    logic          dm_harq_out_ready;
    logic [DW-1:0] dm_harq_out_data;
    logic          dm_harq_out_last;
    logic          dm_busy;
    logic          dm_done;
    logic          dm_error;

    nr_rate_dematcher #(
        .DATA_WIDTH (DW),
        .MAX_E      (65536),
        .MAX_NCB    (32768)
    ) dut_dm (
        .clk              (clk),
        .rst              (rst),
        .start            (dm_start),
        .basegraph        (dm_bg),
        .z                (dm_z),
        .rv               (dm_rv),
        .q_m              (dm_qm),
        .e_len            (dm_e_len),
        .n_cb             (dm_n_cb),
        .n_filler         (dm_n_filler),
        .harq_combine_in  (dm_harq_in_en),
        .harq_combine_out (dm_harq_out_en),
        .in_valid         (dm_in_valid),
        .in_ready         (dm_in_ready),
        .in_data          (dm_in_data),
        .harq_in_valid    (dm_harq_in_valid),
        .harq_in_ready    (dm_harq_in_ready),
        .harq_in_data     (dm_harq_in_data),
        .out_valid        (dm_out_valid),
        .out_ready        (dm_out_ready),
        .out_data         (dm_out_data),
        .out_last         (dm_out_last),
        .harq_out_valid   (dm_harq_out_valid),
        .harq_out_ready   (dm_harq_out_ready),
        .harq_out_data    (dm_harq_out_data),
        .harq_out_last    (dm_harq_out_last),
        .busy             (dm_busy),
        .done             (dm_done),
        .error            (dm_error)
    );

    // Scratch vector storage
    logic [DW-1:0] vec_in   [0:2047];
    logic [DW-1:0] vec_harq [0:1023];
    logic [DW-1:0] vec_exp  [0:1023];
    logic [DW-1:0] vec_got  [0:1023];
    logic [DW-1:0] e2e_cb02 [0:1023];

    int total_errors;
    int dec_cases_passed;
    int dm_cases_passed;

    task automatic apply_reset();
        rst               = 1'b1;
        dec_start         = 1'b0;
        dec_bg            = 1'b1;
        dec_z             = 9'd0;
        dec_n_cb          = 15'd0;
        dec_n_filler      = 14'd0;
        dec_iter_limit    = 6'd0;
        dec_early_stop    = 1'b1;
        dec_force_full    = 1'b0;
        dec_crc_mode      = 2'd0;
        dec_in_valid      = 1'b0;
        dec_in_data       = '0;
        dec_out_ready     = 1'b1;
        dm_start          = 1'b0;
        dm_bg             = 1'b1;
        dm_z              = 9'd0;
        dm_rv             = 2'd0;
        dm_qm             = 4'd2;
        dm_e_len          = 17'd0;
        dm_n_cb           = 15'd0;
        dm_n_filler       = 14'd0;
        dm_harq_in_en     = 1'b0;
        dm_harq_out_en    = 1'b0;
        dm_in_valid       = 1'b0;
        dm_in_data        = '0;
        dm_harq_in_valid  = 1'b0;
        dm_harq_in_data   = '0;
        dm_out_ready      = 1'b1;
        dm_harq_out_ready = 1'b1;
        repeat (5) @(posedge clk);
        rst = 1'b0;
        repeat (2) @(posedge clk);
    endtask

    // ------------------------------------------------------------------------
    // Run one nr_ldpc_decoder_full test case
    // ------------------------------------------------------------------------
    task automatic run_decoder_case(
        input int case_idx,
        input int bg_flag,
        input int z_v,
        input int n_cb_v,
        input int n_filler_v,
        input int max_iter_v,
        input int early_stop_v,
        input int force_full_v,
        input int crc_mode_v,
        input int in_beats,
        input int out_beats,
        input int exp_conv,
        input int exp_crc_pass,
        input int exp_iters,
        input int exp_syn_w,
        input int exp_active_m,
        input bit throttle_io
    );
        int send_idx;
        int recv_idx;
        int cyc;
        int load_done_cyc;
        int core_done_cyc;
        int core_cyc;
        int mismatch;
        bit done_seen;
        real cyc_per_iter;
        real tput_mbps;
        int k_bits_case;
        int bg_num;

        bg_num      = bg_flag ? 1 : 2;
        k_bits_case = (bg_flag ? 22 : 10) * z_v - n_filler_v;

        @(negedge clk);
        dec_bg         = bg_flag[0];
        dec_z          = z_v[8:0];
        dec_n_cb       = n_cb_v[14:0];
        dec_n_filler   = n_filler_v[13:0];
        dec_iter_limit = max_iter_v[5:0];
        dec_early_stop = early_stop_v[0];
        dec_force_full = force_full_v[0];
        dec_crc_mode   = crc_mode_v[1:0];
        dec_start      = 1'b1;
        @(posedge clk);
        @(negedge clk);
        dec_start      = 1'b0;

        send_idx      = 0;
        recv_idx      = 0;
        cyc           = 0;
        load_done_cyc = 0;
        core_done_cyc = 0;
        done_seen     = 1'b0;
        mismatch      = 0;

        while (!done_seen) begin
            @(negedge clk);
            if (send_idx < in_beats) begin
                if (throttle_io && ((cyc % 5) == 0)) begin
                    dec_in_valid = 1'b0;
                end else begin
                    dec_in_valid = 1'b1;
                    dec_in_data  = vec_in[send_idx];
                end
            end else begin
                dec_in_valid = 1'b0;
                dec_in_data  = '0;
            end

            if (throttle_io && ((cyc % 4) == 0)) begin
                dec_out_ready = 1'b0;
            end else begin
                dec_out_ready = 1'b1;
            end

            @(posedge clk);
            cyc = cyc + 1;

            if (dec_error) begin
                $display("FAIL [DEC #%0d]: unexpected dec_error!", case_idx);
                total_errors++;
                return;
            end

            if (dec_in_valid && dec_in_ready) begin
                send_idx = send_idx + 1;
                if (send_idx == in_beats) begin
                    load_done_cyc = cyc;
                end
            end

            if (dec_out_valid && dec_out_ready) begin
                if (recv_idx == 0) begin
                    core_done_cyc = cyc;
                end
                if (recv_idx < out_beats) begin
                    if (dec_out_data !== vec_exp[recv_idx]) begin
                        if (mismatch < 4) begin
                            $display("FAIL [DEC #%0d] beat %0d mismatch: got=%064x exp=%064x",
                                     case_idx, recv_idx, dec_out_data, vec_exp[recv_idx]);
                        end
                        mismatch++;
                    end
                end else begin
                    $display("FAIL [DEC #%0d]: extra output beat %0d!", case_idx, recv_idx);
                    mismatch++;
                end
                if ((recv_idx + 1 == out_beats) && !dec_out_last) begin
                    $display("FAIL [DEC #%0d]: missing out_last on final beat!", case_idx);
                    mismatch++;
                end
                if ((recv_idx + 1 < out_beats) && dec_out_last) begin
                    $display("FAIL [DEC #%0d]: premature out_last on beat %0d!", case_idx, recv_idx);
                    mismatch++;
                end
                recv_idx = recv_idx + 1;
            end

            if (dec_done) begin
                done_seen = 1'b1;
            end

            if (cyc > 200000) begin
                $display("FAIL [DEC #%0d]: TIMEOUT after %0d cycles!", case_idx, cyc);
                total_errors++;
                return;
            end
        end

        @(negedge clk);
        dec_in_valid  = 1'b0;
        dec_out_ready = 1'b1;

        if (recv_idx != out_beats) begin
            $display("FAIL [DEC #%0d]: beat count got=%0d exp=%0d", case_idx, recv_idx, out_beats);
            mismatch++;
        end
        if (dec_converged !== exp_conv[0]) begin
            $display("FAIL [DEC #%0d]: converged got=%0d exp=%0d", case_idx, dec_converged, exp_conv);
            mismatch++;
        end
        if (dec_crc_pass !== exp_crc_pass[0]) begin
            $display("FAIL [DEC #%0d]: crc_pass got=%0d exp=%0d", case_idx, dec_crc_pass, exp_crc_pass);
            mismatch++;
        end
        if (dec_actual_iters !== exp_iters[5:0]) begin
            $display("FAIL [DEC #%0d]: actual_iters got=%0d exp=%0d", case_idx, dec_actual_iters, exp_iters);
            mismatch++;
        end
        if (dec_syn_weight !== exp_syn_w[14:0]) begin
            $display("FAIL [DEC #%0d]: syndrome_weight got=%0d exp=%0d", case_idx, dec_syn_weight, exp_syn_w);
            mismatch++;
        end
        if (dec_active_rows !== exp_active_m[5:0]) begin
            $display("FAIL [DEC #%0d]: active_rows got=%0d exp=%0d", case_idx, dec_active_rows, exp_active_m);
            mismatch++;
        end

        core_cyc = (core_done_cyc > load_done_cyc) ? (core_done_cyc - load_done_cyc) : cyc;
        if (exp_iters > 0) begin
            cyc_per_iter = real'(core_cyc) / real'(exp_iters);
            tput_mbps    = (real'(k_bits_case) * 250.0) / real'(core_cyc);
        end else begin
            cyc_per_iter = 0.0;
            tput_mbps    = 0.0;
        end

        if (mismatch == 0) begin
            dec_cases_passed++;
            $display("PASS [DEC #%02d] BG%0d Z=%3d Ncb=%5d fill=%2d act_m=%2d crc=%0d/%0d conv=%0d it=%0d/%0d syn=%3d | core_cyc=%5d (%.1f cyc/it) @250MHz=%.1f Mbps",
                     case_idx, bg_num, z_v, n_cb_v, n_filler_v, dec_active_rows,
                     crc_mode_v, dec_crc_pass, dec_converged, dec_actual_iters, max_iter_v,
                     dec_syn_weight, core_cyc, cyc_per_iter, tput_mbps);
        end else begin
            total_errors += mismatch;
        end

        repeat (2) @(posedge clk);
    endtask

    // ------------------------------------------------------------------------
    // Run one nr_rate_dematcher (+ optional HARQ combine) test case
    // ------------------------------------------------------------------------
    task automatic run_dematcher_case(
        input int case_idx,
        input int bg_flag,
        input int z_v,
        input int rv_v,
        input int qm_v,
        input int e_v,
        input int n_cb_v,
        input int n_filler_v,
        input int harq_in_en_v,
        input int in_beats,
        input int harq_beats,
        input int out_beats,
        input bit throttle_io,
        input bit save_to_e2e
    );
        int send_idx;
        int harq_idx;
        int recv_idx;
        int cyc;
        int mismatch;
        bit done_seen;
        int bg_num;

        bg_num = bg_flag ? 1 : 2;

        @(negedge clk);
        dm_bg          = bg_flag[0];
        dm_z           = z_v[8:0];
        dm_rv          = rv_v[1:0];
        dm_qm          = qm_v[3:0];
        dm_e_len       = e_v[16:0];
        dm_n_cb        = n_cb_v[14:0];
        dm_n_filler    = n_filler_v[13:0];
        dm_harq_in_en  = harq_in_en_v[0];
        dm_harq_out_en = 1'b1; // Exercise combine-out mirror simultaneously
        dm_start       = 1'b1;
        @(posedge clk);
        @(negedge clk);
        dm_start       = 1'b0;

        send_idx  = 0;
        harq_idx  = 0;
        recv_idx  = 0;
        cyc       = 0;
        done_seen = 1'b0;
        mismatch  = 0;

        while (!done_seen) begin
            @(negedge clk);
            if (send_idx < in_beats) begin
                if (throttle_io && ((cyc % 5) == 1)) begin
                    dm_in_valid = 1'b0;
                end else begin
                    dm_in_valid = 1'b1;
                    dm_in_data  = vec_in[send_idx];
                end
            end else begin
                dm_in_valid = 1'b0;
                dm_in_data  = '0;
            end

            if (harq_in_en_v && (harq_idx < harq_beats)) begin
                if (throttle_io && ((cyc % 4) == 2)) begin
                    dm_harq_in_valid = 1'b0;
                end else begin
                    dm_harq_in_valid = 1'b1;
                    dm_harq_in_data  = vec_harq[harq_idx];
                end
            end else begin
                dm_harq_in_valid = 1'b0;
                dm_harq_in_data  = '0;
            end

            if (throttle_io && ((cyc % 3) == 0)) begin
                dm_out_ready      = 1'b0;
                dm_harq_out_ready = 1'b1;
            end else if (throttle_io && ((cyc % 7) == 0)) begin
                dm_out_ready      = 1'b1;
                dm_harq_out_ready = 1'b0;
            end else begin
                dm_out_ready      = 1'b1;
                dm_harq_out_ready = 1'b1;
            end

            @(posedge clk);
            cyc = cyc + 1;

            if (dm_error) begin
                $display("FAIL [DM  #%0d]: unexpected dm_error!", case_idx);
                total_errors++;
                return;
            end

            if (dm_in_valid && dm_in_ready) begin
                send_idx = send_idx + 1;
            end
            if (dm_harq_in_valid && dm_harq_in_ready) begin
                harq_idx = harq_idx + 1;
            end
            if (dm_out_valid && dm_out_ready && dm_harq_out_valid && dm_harq_out_ready) begin
                if (dm_harq_out_data !== dm_out_data || dm_harq_out_last !== dm_out_last) begin
                    $display("FAIL [DM  #%0d]: harq_out mirror mismatch on beat %0d!", case_idx, recv_idx);
                    mismatch++;
                end
                if (recv_idx < out_beats) begin
                    vec_got[recv_idx] = dm_out_data;
                    if (save_to_e2e) e2e_cb02[recv_idx] = dm_out_data;
                    if (dm_out_data !== vec_exp[recv_idx]) begin
                        if (mismatch < 4) begin
                            $display("FAIL [DM  #%0d] beat %0d mismatch: got=%064x exp=%064x",
                                     case_idx, recv_idx, dm_out_data, vec_exp[recv_idx]);
                        end
                        mismatch++;
                    end
                end else begin
                    $display("FAIL [DM  #%0d]: extra output beat %0d!", case_idx, recv_idx);
                    mismatch++;
                end
                if ((recv_idx + 1 == out_beats) && !dm_out_last) begin
                    $display("FAIL [DM  #%0d]: missing out_last!", case_idx);
                    mismatch++;
                end
                if ((recv_idx + 1 < out_beats) && dm_out_last) begin
                    $display("FAIL [DM  #%0d]: premature out_last!", case_idx);
                    mismatch++;
                end
                recv_idx = recv_idx + 1;
            end

            if (dm_done) begin
                done_seen = 1'b1;
            end

            if (cyc > 200000) begin
                $display("FAIL [DM  #%0d]: TIMEOUT after %0d cycles!", case_idx, cyc);
                total_errors++;
                return;
            end
        end

        @(negedge clk);
        dm_in_valid       = 1'b0;
        dm_harq_in_valid  = 1'b0;
        dm_out_ready      = 1'b1;
        dm_harq_out_ready = 1'b1;

        if (recv_idx != out_beats) begin
            $display("FAIL [DM  #%0d]: output beat count got=%0d exp=%0d", case_idx, recv_idx, out_beats);
            mismatch++;
        end

        if (mismatch == 0) begin
            dm_cases_passed++;
            $display("PASS [DM  #%02d] BG%0d Z=%3d RV=%0d qm=%0d E=%5d Ncb=%5d fill=%2d harq_in=%0d | cyc=%5d",
                     case_idx, bg_num, z_v, rv_v, qm_v, e_v, n_cb_v, n_filler_v, harq_in_en_v, cyc);
        end else begin
            total_errors += mismatch;
        end

        repeat (2) @(posedge clk);
    endtask

    // ------------------------------------------------------------------------
    // Invalid parameter rejection & post-error recovery checks
    // ------------------------------------------------------------------------
    task automatic test_invalid_rejections();
        int bad_z [0:3] = '{0, 1, 17, 385};
        $display("--- Testing deterministic invalid-parameter rejection & recovery ---");
        // Decoder invalid Z tests
        for (int i = 0; i < 4; i++) begin
            @(negedge clk);
            dec_bg         = 1'b1;
            dec_z          = bad_z[i][8:0];
            dec_n_cb       = 15'd0;
            dec_n_filler   = 14'd0;
            dec_iter_limit = 6'd10;
            dec_early_stop = 1'b1;
            dec_force_full = 1'b0;
            dec_crc_mode   = 2'd0;
            dec_start      = 1'b1;
            @(posedge clk);
            @(negedge clk);
            dec_start      = 1'b0;
            @(posedge clk);
            if (!dec_error || dec_busy) begin
                $display("FAIL [DEC ERR] bad Z=%0d: error=%0d busy=%0d", bad_z[i], dec_error, dec_busy);
                total_errors++;
            end else begin
                $display("PASS [DEC ERR] bad Z=%0d cleanly rejected (error=1, busy=0)", bad_z[i]);
            end
        end

        // Rate dematcher invalid Z, invalid q_m, and E % 6 != 0 tests
        // 1) Invalid Z=17
        @(negedge clk);
        dm_bg = 1'b1; dm_z = 9'd17; dm_rv = 2'd0; dm_qm = 4'd2;
        dm_e_len = 17'd64; dm_n_cb = 15'd0; dm_n_filler = 14'd0;
        dm_harq_in_en = 1'b0; dm_harq_out_en = 1'b0; dm_start = 1'b1;
        @(posedge clk); @(negedge clk); dm_start = 1'b0; @(posedge clk);
        if (!dm_error || dm_busy) begin
            $display("FAIL [DM  ERR] bad Z=17: error=%0d busy=%0d", dm_error, dm_busy);
            total_errors++;
        end else begin
            $display("PASS [DM  ERR] bad Z=17 cleanly rejected (error=1, busy=0)");
        end

        // 2) Invalid q_m=3
        @(negedge clk);
        dm_bg = 1'b1; dm_z = 9'd16; dm_rv = 2'd0; dm_qm = 4'd3;
        dm_e_len = 17'd60; dm_n_cb = 15'd0; dm_n_filler = 14'd0; dm_start = 1'b1;
        @(posedge clk); @(negedge clk); dm_start = 1'b0; @(posedge clk);
        if (!dm_error || dm_busy) begin
            $display("FAIL [DM  ERR] bad q_m=3: error=%0d busy=%0d", dm_error, dm_busy);
            total_errors++;
        end else begin
            $display("PASS [DM  ERR] bad q_m=3 cleanly rejected (error=1, busy=0)");
        end

        // 3) Invalid E=62 with q_m=6 (even, but not divisible by 3 -> caught in ST_PREP_DIV3)
        @(negedge clk);
        dm_bg = 1'b1; dm_z = 9'd16; dm_rv = 2'd0; dm_qm = 4'd6;
        dm_e_len = 17'd62; dm_n_cb = 15'd0; dm_n_filler = 14'd0; dm_start = 1'b1;
        @(posedge clk); @(negedge clk); dm_start = 1'b0;
        repeat (40) @(posedge clk);
        if (!dm_error || dm_busy) begin
            $display("FAIL [DM  ERR] bad E=62 q_m=6: error=%0d busy=%0d", dm_error, dm_busy);
            total_errors++;
        end else begin
            $display("PASS [DM  ERR] bad E=62 q_m=6 cleanly rejected (error=1, busy=0)");
        end
    endtask

    // ------------------------------------------------------------------------
    // Main Verification Sequence
    // ------------------------------------------------------------------------
    initial begin
        int fd;
        int rc;
        int n_cases;
        int bg_f, z_v, n_cb_v, n_fill_v, max_it_v, es_v, ff_v, crc_m_v;
        int in_b, out_b, exp_c, exp_crc, exp_it, exp_syn, exp_act;
        int rv_v, qm_v, e_v, hin_en, harq_b;
        int e2e_out_b, e2e_exp_it, e2e_exp_syn;

        total_errors     = 0;
        dec_cases_passed = 0;
        dm_cases_passed  = 0;

        apply_reset();

        // 1. Test invalid-parameter rejections FIRST, proving clean post-error recovery on real vectors!
        test_invalid_rejections();

        // 2. Run all golden nr_ldpc_decoder_full vectors
        $display("--- Running nr_ldpc_decoder_full golden verification suite ---");
        fd = $fopen("dec_vectors.mem", "r");
        if (fd == 0) begin
            $display("FATAL: cannot open dec_vectors.mem");
            $finish(1);
        end
        rc = $fscanf(fd, "%d\n", n_cases);
        if (rc != 1) begin
            $display("FATAL: bad header in dec_vectors.mem");
            $finish(1);
        end

        for (int c = 0; c < n_cases; c++) begin
            rc = $fscanf(fd, "%d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n",
                         bg_f, z_v, n_cb_v, n_fill_v, max_it_v, es_v, ff_v, crc_m_v,
                         in_b, out_b, exp_c, exp_crc, exp_it, exp_syn, exp_act);
            if (rc != 15) begin
                $display("FATAL: malformed decoder vector header at case %0d", c);
                $finish(1);
            end
            for (int i = 0; i < in_b; i++) begin
                rc = $fscanf(fd, "%h\n", vec_in[i]);
                if (rc != 1) $finish(1);
            end
            for (int i = 0; i < out_b; i++) begin
                rc = $fscanf(fd, "%h\n", vec_exp[i]);
                if (rc != 1) $finish(1);
            end
            // Exercise throttled I/O on small/medium cases, full speed on Z=384 for clean cycle measurement!
            run_decoder_case(
                c, bg_f, z_v, n_cb_v, n_fill_v, max_it_v, es_v, ff_v, crc_m_v,
                in_b, out_b, exp_c, exp_crc, exp_it, exp_syn, exp_act,
                (z_v < 352) && ((c % 2) == 1)
            );
        end
        $fclose(fd);

        // 3. Run all golden nr_rate_dematcher + HARQ IR vectors
        $display("--- Running nr_rate_dematcher + HARQ IR golden verification suite ---");
        fd = $fopen("dm_vectors.mem", "r");
        if (fd == 0) begin
            $display("FATAL: cannot open dm_vectors.mem");
            $finish(1);
        end
        rc = $fscanf(fd, "%d\n", n_cases);
        if (rc != 1) begin
            $display("FATAL: bad header in dm_vectors.mem");
            $finish(1);
        end

        for (int c = 0; c < n_cases; c++) begin
            rc = $fscanf(fd, "%d %d %d %d %d %d %d %d %d %d %d\n",
                         bg_f, z_v, rv_v, qm_v, e_v, n_cb_v, n_fill_v, hin_en,
                         in_b, harq_b, out_b);
            if (rc != 11) begin
                $display("FATAL: malformed dematcher vector header at case %0d", c);
                $finish(1);
            end
            for (int i = 0; i < in_b; i++) begin
                rc = $fscanf(fd, "%h\n", vec_in[i]);
                if (rc != 1) $finish(1);
            end
            for (int i = 0; i < harq_b; i++) begin
                rc = $fscanf(fd, "%h\n", vec_harq[i]);
                if (rc != 1) $finish(1);
            end
            for (int i = 0; i < out_b; i++) begin
                rc = $fscanf(fd, "%h\n", vec_exp[i]);
                if (rc != 1) $finish(1);
            end
            run_dematcher_case(
                c, bg_f, z_v, rv_v, qm_v, e_v, n_cb_v, n_fill_v, hin_en,
                in_b, harq_b, out_b,
                ((c % 2) == 1),
                (c == (n_cases - 1))
            );
        end

        // 4. End-to-End Chained HARQ IR -> Decoder test (feed RTL-produced RV0+RV2 CB into RTL decoder!)
        rc = $fscanf(fd, "%d %d %d\n", e2e_out_b, e2e_exp_it, e2e_exp_syn);
        if (rc != 3) $finish(1);
        for (int i = 0; i < e2e_out_b; i++) begin
            rc = $fscanf(fd, "%h\n", vec_exp[i]);
            if (rc != 1) $finish(1);
        end
        $fclose(fd);

        $display("--- Running End-to-End RTL Dematcher(RV0+RV2 HARQ) -> RTL Decoder chain ---");
        for (int i = 0; i < out_b; i++) begin
            vec_in[i] = e2e_cb02[i];
        end
        run_decoder_case(
            99, 1, 64, 4224, 32, 10, 1, 0, 0,
            out_b, e2e_out_b, 1, 0, e2e_exp_it, e2e_exp_syn, 46, 1'b0
        );

        // Final Summary
        $display("===================================================================");
        $display("Decoder cases passed   : %0d", dec_cases_passed);
        $display("Dematcher cases passed : %0d", dm_cases_passed);
        $display("Total errors           : %0d", total_errors);
        $display("===================================================================");
        if (total_errors == 0) begin
            $display("NR_LDPC_FULL_DECODER_PASS");
            $finish(0);
        end else begin
            $display("NR_LDPC_FULL_DECODER_FAIL");
            $finish(1);
        end
    end
endmodule
