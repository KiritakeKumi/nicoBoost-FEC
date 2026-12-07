// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// Self-Checking Dual-Channel DDR4-2133 HARQ Context Manager Testbench
// ============================================================================
// Verifies:
//   1. Post-reset 8.2 us validity bitmap scrub & zero-read RV0 fast path
//   2. Full 25,344-byte (BG1 Z=384) EVEN (TOP/ch0) & ODD (BOT/ch1) dual-channel
//      striping, 4 KiB burst alignment, 64'hFFFF_FFFF_FFFF_FFFF byte-enables
//   3. Odd stream-beat count & tail zero-padding (n_llrs = 990)
//   4. Live RTL nr_rate_dematcher <-> harq_ddr4_mgr multi-RV HARQ IR round-trip
//      (RV0 fast path -> combine-out -> RV2 combine-in/out -> RV3 combine-in)
//   5. Cross-owner (harq_id) isolation, CLEAR_SLOT, flags_clear_ctx, SCRUB_ALL,
//      and invalid-parameter deterministic job_err + recovery
//   6. Heavy backpressure throttling on EMIF waitrequest & 256-bit streams
// ============================================================================

// Realistic Behavioral 512-bit Avalon-MM DDR4-2133 EMIF Slave Model
module ddr4_emif_bfm #(
    parameter int CH_ID       = 0,
    parameter int ADDR_W      = 25,
    parameter int DATA_W      = 512,
    parameter int MIN_RD_LAT  = 12,
    parameter int MAX_RD_LAT  = 24
) (
    input  logic                 clk,
    input  logic                 rst,
    input  logic                 enable_backpressure,
    input  logic                 amm_read,
    input  logic                 amm_write,
    input  logic [ADDR_W-1:0]    amm_address,
    input  logic [6:0]           amm_burstcount,
    input  logic [DATA_W-1:0]    amm_writedata,
    input  logic [DATA_W/8-1:0]  amm_byteenable,
    output logic                 amm_waitrequest,
    output logic [DATA_W-1:0]    amm_readdata,
    output logic                 amm_readdatavalid,
    output int                   proto_errors,
    output int                   total_rd_beats,
    output int                   total_wr_beats
);
    // Sparse backing store covering full 2 GiB word address space
    logic [DATA_W-1:0] mem [logic [ADDR_W-1:0]];

    typedef struct {
        logic [ADDR_W-1:0] addr;
        int                due_cyc;
    } rd_item_t;

    rd_item_t rd_q [$];

    int          cyc;
    logic [31:0] lfsr;
    logic        wr_in_burst;
    logic [ADDR_W-1:0] wr_cur_addr;
    logic [6:0]  wr_rem;
    logic        prev_wait_rd;
    logic        prev_wait_wr;
    logic [ADDR_W-1:0] prev_addr;
    logic [6:0]  prev_burst;

    always_comb begin
        if (rst) begin
            amm_waitrequest = 1'b1;
        end else if (enable_backpressure) begin
            amm_waitrequest = (lfsr[2:0] == 3'd0) || (lfsr[5:4] == 2'd3);
        end else begin
            amm_waitrequest = 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            cyc               <= 0;
            lfsr              <= 32'hACE1_0001 ^ (CH_ID * 32'h1357_9BDF);
            wr_in_burst       <= 1'b0;
            wr_cur_addr       <= '0;
            wr_rem            <= 7'd0;
            prev_wait_rd      <= 1'b0;
            prev_wait_wr      <= 1'b0;
            prev_addr         <= '0;
            prev_burst        <= 7'd0;
            amm_readdata      <= '0;
            amm_readdatavalid <= 1'b0;
            proto_errors      <= 0;
            total_rd_beats    <= 0;
            total_wr_beats    <= 0;
            rd_q.delete();
        end else begin
            cyc  <= cyc + 1;
            lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
            amm_readdatavalid <= 1'b0;

            // Protocol check: never assert read & write simultaneously
            if (amm_read && amm_write) begin
                $display("PROTO ERR [CH%0d]: simultaneous amm_read and amm_write!", CH_ID);
                proto_errors <= proto_errors + 1;
            end

            // Protocol check: command stability during waitrequest
            if (prev_wait_rd && (!amm_read || amm_address !== prev_addr || amm_burstcount !== prev_burst)) begin
                $display("PROTO ERR [CH%0d]: read command changed during waitrequest!", CH_ID);
                proto_errors <= proto_errors + 1;
            end
            if (prev_wait_wr && (!amm_write || amm_address !== prev_addr || amm_burstcount !== prev_burst)) begin
                $display("PROTO ERR [CH%0d]: write command changed during waitrequest!", CH_ID);
                proto_errors <= proto_errors + 1;
            end

            prev_wait_rd <= amm_read  && amm_waitrequest;
            prev_wait_wr <= amm_write && amm_waitrequest;
            prev_addr    <= amm_address;
            prev_burst   <= amm_burstcount;

            // Handle accepted read burst command
            if (amm_read && !amm_waitrequest) begin
                int lat;
                int last_due;
                if (amm_burstcount == 7'd0 || amm_burstcount > 7'd64) begin
                    $display("PROTO ERR [CH%0d]: illegal read burstcount=%0d", CH_ID, amm_burstcount);
                    proto_errors <= proto_errors + 1;
                end
                if (({1'b0, amm_address[6:0]} + {1'b0, amm_burstcount}) > 8'd128) begin
                    $display("PROTO ERR [CH%0d]: read burst crosses 8KiB row boundary addr=%07x bc=%0d",
                             CH_ID, amm_address, amm_burstcount);
                    proto_errors <= proto_errors + 1;
                end
                lat = MIN_RD_LAT + (int'(lfsr[7:0]) % (MAX_RD_LAT - MIN_RD_LAT + 1));
                last_due = (rd_q.size() > 0) ? rd_q[$].due_cyc : (cyc + lat);
                if (cyc + lat > last_due) last_due = cyc + lat;
                for (int i = 0; i < int'(amm_burstcount); i++) begin
                    rd_item_t item;
                    item.addr    = amm_address + i[ADDR_W-1:0];
                    item.due_cyc = last_due + i;
                    rd_q.push_back(item);
                end
            end

            // Emit queued read data beats in order
            if (rd_q.size() > 0 && cyc >= rd_q[0].due_cyc) begin
                rd_item_t item;
                item = rd_q.pop_front();
                amm_readdatavalid <= 1'b1;
                if (mem.exists(item.addr)) begin
                    amm_readdata <= mem[item.addr];
                end else begin
                    amm_readdata <= {DATA_W{1'b0}};
                end
                total_rd_beats <= total_rd_beats + 1;
            end

            // Handle accepted write beat
            if (amm_write && !amm_waitrequest) begin
                logic [ADDR_W-1:0] waddr;
                if (amm_byteenable !== { (DATA_W/8){1'b1} }) begin
                    $display("PROTO ERR [CH%0d]: partial amm_byteenable=%016x (violates ECC RMW rule!)",
                             CH_ID, amm_byteenable);
                    proto_errors <= proto_errors + 1;
                end
                if (!wr_in_burst) begin
                    if (amm_burstcount == 7'd0 || amm_burstcount > 7'd64) begin
                        $display("PROTO ERR [CH%0d]: illegal write burstcount=%0d", CH_ID, amm_burstcount);
                        proto_errors <= proto_errors + 1;
                    end
                    if (({1'b0, amm_address[6:0]} + {1'b0, amm_burstcount}) > 8'd128) begin
                        $display("PROTO ERR [CH%0d]: write burst crosses 8KiB row boundary addr=%07x bc=%0d",
                                 CH_ID, amm_address, amm_burstcount);
                        proto_errors <= proto_errors + 1;
                    end
                    waddr = amm_address;
                    mem[waddr] = amm_writedata;
                    if (amm_burstcount > 7'd1) begin
                        wr_in_burst <= 1'b1;
                        wr_cur_addr <= amm_address + {{(ADDR_W-1){1'b0}}, 1'b1};
                        wr_rem      <= amm_burstcount - 7'd1;
                    end
                end else begin
                    waddr = wr_cur_addr;
                    mem[waddr] = amm_writedata;
                    if (wr_rem == 7'd1) begin
                        wr_in_burst <= 1'b0;
                        wr_rem      <= 7'd0;
                    end else begin
                        wr_cur_addr <= wr_cur_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                        wr_rem      <= wr_rem - 7'd1;
                    end
                end
                total_wr_beats <= total_wr_beats + 1;
            end
        end
    end
endmodule

// ============================================================================
// Top-Level Self-Checking Testbench
// ============================================================================
module tb_harq_ddr4_mgr;
    localparam int SLOT_W = 17;
    localparam int DW     = 256;
    localparam int EMIF_W = 512;
    localparam int ADDR_W = 25;

    localparam logic [1:0] OP_READ_COMBINE_IN   = 2'd0;
    localparam logic [1:0] OP_WRITE_COMBINE_OUT = 2'd1;
    localparam logic [1:0] OP_CLEAR_SLOT        = 2'd2;
    localparam logic [1:0] OP_SCRUB_ALL         = 2'd3;

    logic clk;
    logic rst;
    initial clk = 1'b0;
    always #2 clk = ~clk; // 250 MHz

    // DUT: harq_ddr4_mgr (Full 131,072-slot 4 GiB dual-channel configuration!)
    logic              job_valid;
    logic              job_ready;
    logic [1:0]        job_op;
    logic [SLOT_W-1:0] job_cb_id;
    logic [15:0]       job_harq_id;
    logic [15:0]       job_n_llrs;
    logic              job_comb_in;
    logic              job_clear_ctx;
    logic              job_done;
    logic              job_err;
    logic              slot_was_valid;
    logic              scrub_busy;

    logic              harq_rd_valid;
    logic              harq_rd_ready;
    logic [DW-1:0]     harq_rd_data;
    logic              harq_rd_last;

    logic              harq_wr_valid;
    logic              harq_wr_ready;
    logic [DW-1:0]     harq_wr_data;
    logic              harq_wr_last;

    logic              ch0_read, ch0_write, ch0_wait, ch0_rdv;
    logic [ADDR_W-1:0] ch0_addr;
    logic [6:0]        ch0_bc;
    logic [EMIF_W-1:0] ch0_wdata, ch0_rdata;
    logic [63:0]       ch0_be;

    logic              ch1_read, ch1_write, ch1_wait, ch1_rdv;
    logic [ADDR_W-1:0] ch1_addr;
    logic [6:0]        ch1_bc;
    logic [EMIF_W-1:0] ch1_wdata, ch1_rdata;
    logic [63:0]       ch1_be;

    logic [31:0]       rd_beats, wr_beats;
    logic [31:0]       ch0_rd_beats, ch1_rd_beats;
    logic [31:0]       ch0_wr_beats, ch1_wr_beats;
    logic [31:0]       fast_path_hits, combine_hits, isolation_clears;

    harq_ddr4_mgr #(
        .SLOT_ADDR_W (SLOT_W),
        .TAG_W       (8),
        .STREAM_W    (DW),
        .EMIF_W      (EMIF_W),
        .EMIF_ADDR_W (ADDR_W),
        .MAX_BURST   (64),
        .MAX_N_LLRS  (32768)
    ) dut (
        .clk                   (clk),
        .rst                   (rst),
        .job_valid             (job_valid),
        .job_ready             (job_ready),
        .job_op                (job_op),
        .absolute_cb_id        (job_cb_id),
        .harq_id               (job_harq_id),
        .n_llrs                (job_n_llrs),
        .flags_combine_in      (job_comb_in),
        .flags_clear_ctx       (job_clear_ctx),
        .job_done              (job_done),
        .job_err               (job_err),
        .slot_was_valid        (slot_was_valid),
        .scrub_busy            (scrub_busy),
        .harq_rd_valid         (harq_rd_valid),
        .harq_rd_ready         (harq_rd_ready),
        .harq_rd_data          (harq_rd_data),
        .harq_rd_last          (harq_rd_last),
        .harq_wr_valid         (harq_wr_valid),
        .harq_wr_ready         (harq_wr_ready),
        .harq_wr_data          (harq_wr_data),
        .harq_wr_last          (harq_wr_last),
        .ch0_amm_read          (ch0_read),
        .ch0_amm_write         (ch0_write),
        .ch0_amm_address       (ch0_addr),
        .ch0_amm_burstcount    (ch0_bc),
        .ch0_amm_writedata     (ch0_wdata),
        .ch0_amm_byteenable    (ch0_be),
        .ch0_amm_waitrequest   (ch0_wait),
        .ch0_amm_readdata      (ch0_rdata),
        .ch0_amm_readdatavalid (ch0_rdv),
        .ch1_amm_read          (ch1_read),
        .ch1_amm_write         (ch1_write),
        .ch1_amm_address       (ch1_addr),
        .ch1_amm_burstcount    (ch1_bc),
        .ch1_amm_writedata     (ch1_wdata),
        .ch1_amm_byteenable    (ch1_be),
        .ch1_amm_waitrequest   (ch1_wait),
        .ch1_amm_readdata      (ch1_rdata),
        .ch1_amm_readdatavalid (ch1_rdv),
        .rd_beats              (rd_beats),
        .wr_beats              (wr_beats),
        .ch0_rd_beats          (ch0_rd_beats),
        .ch1_rd_beats          (ch1_rd_beats),
        .ch0_wr_beats          (ch0_wr_beats),
        .ch1_wr_beats          (ch1_wr_beats),
        .fast_path_hits        (fast_path_hits),
        .combine_hits          (combine_hits),
        .isolation_clears      (isolation_clears)
    );

    // Dual DDR4-2133 EMIF Behavioral Models (TOP = ch0, BOT = ch1)
    logic emif_bp_en;
    int   ch0_proto_err, ch1_proto_err;
    int   ch0_bfm_rd, ch0_bfm_wr, ch1_bfm_rd, ch1_bfm_wr;

    ddr4_emif_bfm #(.CH_ID(0), .MIN_RD_LAT(12), .MAX_RD_LAT(22)) u_emif_top (
        .clk                 (clk),
        .rst                 (rst),
        .enable_backpressure (emif_bp_en),
        .amm_read            (ch0_read),
        .amm_write           (ch0_write),
        .amm_address         (ch0_addr),
        .amm_burstcount      (ch0_bc),
        .amm_writedata       (ch0_wdata),
        .amm_byteenable      (ch0_be),
        .amm_waitrequest     (ch0_wait),
        .amm_readdata        (ch0_rdata),
        .amm_readdatavalid   (ch0_rdv),
        .proto_errors        (ch0_proto_err),
        .total_rd_beats      (ch0_bfm_rd),
        .total_wr_beats      (ch0_bfm_wr)
    );

    ddr4_emif_bfm #(.CH_ID(1), .MIN_RD_LAT(14), .MAX_RD_LAT(25)) u_emif_bot (
        .clk                 (clk),
        .rst                 (rst),
        .enable_backpressure (emif_bp_en),
        .amm_read            (ch1_read),
        .amm_write           (ch1_write),
        .amm_address         (ch1_addr),
        .amm_burstcount      (ch1_bc),
        .amm_writedata       (ch1_wdata),
        .amm_byteenable      (ch1_be),
        .amm_waitrequest     (ch1_wait),
        .amm_readdata        (ch1_rdata),
        .amm_readdatavalid   (ch1_rdv),
        .proto_errors        (ch1_proto_err),
        .total_rd_beats      (ch1_bfm_rd),
        .total_wr_beats      (ch1_bfm_wr)
    );

    // ------------------------------------------------------------------------
    // Companion RTL nr_rate_dematcher for live HARQ IR combine round-trip test
    // ------------------------------------------------------------------------
    logic          dm_mode; // 0 = direct TB stream drive, 1 = live nr_rate_dematcher coupled
    logic          tb_rd_ready;
    logic          tb_wr_valid;
    logic [DW-1:0] tb_wr_data;
    logic          tb_wr_last;

    logic          dm_start, dm_bg, dm_comb_in, dm_comb_out;
    logic [8:0]    dm_z;
    logic [1:0]    dm_rv;
    logic [3:0]    dm_qm;
    logic [16:0]   dm_e_len;
    logic [14:0]   dm_n_cb;
    logic [13:0]   dm_n_filler;
    logic          dm_in_valid, dm_in_ready;
    logic [DW-1:0] dm_in_data;
    logic          dm_harq_in_ready;
    logic          dm_out_valid, dm_out_ready, dm_out_last;
    logic [DW-1:0] dm_out_data;
    logic          dm_harq_out_valid, dm_harq_out_last;
    logic [DW-1:0] dm_harq_out_data;
    logic          dm_busy, dm_done, dm_error;

    nr_rate_dematcher #(
        .DATA_WIDTH (DW),
        .MAX_E      (8192),
        .MAX_NCB    (4096)
    ) u_dm (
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
        .harq_combine_in  (dm_comb_in),
        .harq_combine_out (dm_comb_out),
        .in_valid         (dm_in_valid),
        .in_ready         (dm_in_ready),
        .in_data          (dm_in_data),
        .harq_in_valid    (dm_mode ? harq_rd_valid : 1'b0),
        .harq_in_ready    (dm_harq_in_ready),
        .harq_in_data     (harq_rd_data),
        .out_valid        (dm_out_valid),
        .out_ready        (dm_out_ready),
        .out_data         (dm_out_data),
        .out_last         (dm_out_last),
        .harq_out_valid   (dm_harq_out_valid),
        .harq_out_ready   (dm_mode ? harq_wr_ready : 1'b1),
        .harq_out_data    (dm_harq_out_data),
        .harq_out_last    (dm_harq_out_last),
        .busy             (dm_busy),
        .done             (dm_done),
        .error            (dm_error)
    );

    // Mux between direct TB driving and live nr_rate_dematcher coupling
    assign harq_rd_ready = dm_mode ? dm_harq_in_ready : tb_rd_ready;
    assign harq_wr_valid = dm_mode ? dm_harq_out_valid : tb_wr_valid;
    assign harq_wr_data  = dm_mode ? dm_harq_out_data  : tb_wr_data;
    assign harq_wr_last  = dm_mode ? dm_harq_out_last  : tb_wr_last;

    // Scratch buffers
    logic [DW-1:0] tx_buf  [0:1023];
    logic [DW-1:0] rx_buf  [0:1023];
    logic [DW-1:0] cb_buf0 [0:1023];
    logic [DW-1:0] cb_buf1 [0:1023];
    logic [DW-1:0] cb_buf2 [0:1023];
    logic [DW-1:0] dm_rx_llrs [0:255];

    int errors;

    function automatic logic signed [7:0] sat_add8(input logic signed [7:0] a, input logic signed [7:0] b);
        logic signed [8:0] s;
        s = {a[7], a} + {b[7], b};
        if (s > 9'sd127) return 8'sd127;
        else if (s < -9'sd127) return -8'sd127;
        else return s[7:0];
    endfunction

    task automatic do_reset();
        rst           = 1'b1;
        dm_mode       = 1'b0;
        emif_bp_en    = 1'b0;
        job_valid     = 1'b0;
        job_op        = OP_READ_COMBINE_IN;
        job_cb_id     = '0;
        job_harq_id   = 16'd0;
        job_n_llrs    = 16'd0;
        job_comb_in   = 1'b0;
        job_clear_ctx = 1'b0;
        tb_rd_ready   = 1'b1;
        tb_wr_valid   = 1'b0;
        tb_wr_data    = '0;
        tb_wr_last    = 1'b0;
        dm_start      = 1'b0;
        dm_bg         = 1'b1;
        dm_z          = 9'd16;
        dm_rv         = 2'd0;
        dm_qm         = 4'd2;
        dm_e_len      = 17'd0;
        dm_n_cb       = 15'd0;
        dm_n_filler   = 14'd0;
        dm_comb_in    = 1'b0;
        dm_comb_out   = 1'b0;
        dm_in_valid   = 1'b0;
        dm_in_data    = '0;
        dm_out_ready  = 1'b1;
        repeat (5) @(posedge clk);
        rst = 1'b0;
    endtask

    task automatic wait_scrub_done(output int cyc_taken);
        cyc_taken = 0;
        while (scrub_busy || !job_ready) begin
            @(posedge clk);
            cyc_taken++;
            if (cyc_taken > 10000) begin
                $display("FAIL: scrub timeout!");
                errors++;
                return;
            end
        end
    endtask

    // Issue a non-streaming control job (fast-path read, clear, scrub, error check)
    task automatic run_ctrl_job(
        input  logic [1:0]        op,
        input  logic [SLOT_W-1:0] cb_id,
        input  logic [15:0]       hid,
        input  logic [15:0]       n_bytes,
        input  logic              c_in,
        input  logic              c_clr,
        output logic              out_valid_flag,
        output logic              out_err_flag
    );
        int cyc;
        @(negedge clk);
        job_op        = op;
        job_cb_id     = cb_id;
        job_harq_id   = hid;
        job_n_llrs    = n_bytes;
        job_comb_in   = c_in;
        job_clear_ctx = c_clr;
        job_valid     = 1'b1;
        @(posedge clk);
        while (!job_ready) @(posedge clk);
        @(negedge clk);
        job_valid     = 1'b0;

        cyc = 0;
        while (!job_done) begin
            @(posedge clk);
            cyc++;
            if (cyc > 10000) begin
                $display("FAIL: ctrl job op=%0d cb=%0d timeout!", op, cb_id);
                errors++;
                return;
            end
        end
        out_valid_flag = slot_was_valid;
        out_err_flag   = job_err;
        @(posedge clk);
    endtask

    // Issue OP_WRITE_COMBINE_OUT streaming tx_buf[0..n_beats-1] -> DDR4
    task automatic run_write_job(
        input logic [SLOT_W-1:0] cb_id,
        input logic [15:0]       hid,
        input int                n_bytes,
        input bit                throttle_stream
    );
        int n_beats;
        int sent;
        int cyc;
        n_beats = (n_bytes + 31) / 32;

        @(negedge clk);
        job_op        = OP_WRITE_COMBINE_OUT;
        job_cb_id     = cb_id;
        job_harq_id   = hid;
        job_n_llrs    = n_bytes[15:0];
        job_comb_in   = 1'b0;
        job_clear_ctx = 1'b0;
        job_valid     = 1'b1;
        @(posedge clk);
        while (!job_ready) @(posedge clk);
        @(negedge clk);
        job_valid     = 1'b0;

        sent = 0;
        cyc  = 0;
        while (!job_done) begin
            @(negedge clk);
            if (sent < n_beats) begin
                if (throttle_stream && ((cyc % 3) == 1)) begin
                    tb_wr_valid = 1'b0;
                    tb_wr_last  = 1'b0;
                end else begin
                    tb_wr_valid = 1'b1;
                    tb_wr_data  = tx_buf[sent];
                    tb_wr_last  = (sent + 1 == n_beats);
                end
            end else begin
                tb_wr_valid = 1'b0;
                tb_wr_last  = 1'b0;
            end
            @(posedge clk);
            cyc++;
            if (tb_wr_valid && harq_wr_ready) begin
                sent++;
            end
            if (job_err) begin
                $display("FAIL: unexpected job_err during write cb=%0d!", cb_id);
                errors++;
                return;
            end
            if (cyc > 50000) begin
                $display("FAIL: write job cb=%0d timeout! sent=%0d/%0d", cb_id, sent, n_beats);
                errors++;
                return;
            end
        end
        @(negedge clk);
        tb_wr_valid = 1'b0;
        tb_wr_last  = 1'b0;
        if (sent != n_beats) begin
            $display("FAIL: write job cb=%0d beat mismatch sent=%0d exp=%0d", cb_id, sent, n_beats);
            errors++;
        end
        @(posedge clk);
    endtask

    // Issue OP_READ_COMBINE_IN streaming DDR4 -> rx_buf[0..n_beats-1]
    task automatic run_read_job(
        input  logic [SLOT_W-1:0] cb_id,
        input  logic [15:0]       hid,
        input  int                n_bytes,
        input  bit                throttle_stream,
        output logic              got_valid_flag
    );
        int n_beats;
        int rcvd;
        int cyc;
        n_beats = (n_bytes + 31) / 32;

        @(negedge clk);
        job_op        = OP_READ_COMBINE_IN;
        job_cb_id     = cb_id;
        job_harq_id   = hid;
        job_n_llrs    = n_bytes[15:0];
        job_comb_in   = 1'b1;
        job_clear_ctx = 1'b0;
        job_valid     = 1'b1;
        @(posedge clk);
        while (!job_ready) @(posedge clk);
        @(negedge clk);
        job_valid     = 1'b0;

        rcvd = 0;
        cyc  = 0;
        while (!job_done) begin
            @(negedge clk);
            if (throttle_stream && ((cyc % 3) == 0)) begin
                tb_rd_ready = 1'b0;
            end else begin
                tb_rd_ready = 1'b1;
            end
            @(posedge clk);
            cyc++;
            if (harq_rd_valid && tb_rd_ready) begin
                rx_buf[rcvd] = harq_rd_data;
                if ((rcvd + 1 == n_beats) && !harq_rd_last) begin
                    $display("FAIL: missing harq_rd_last on beat %0d!", rcvd);
                    errors++;
                end
                if ((rcvd + 1 < n_beats) && harq_rd_last) begin
                    $display("FAIL: premature harq_rd_last on beat %0d!", rcvd);
                    errors++;
                end
                rcvd++;
            end
            if (job_err) begin
                $display("FAIL: unexpected job_err during read cb=%0d!", cb_id);
                errors++;
                return;
            end
            if (cyc > 50000) begin
                $display("FAIL: read job cb=%0d timeout! rcvd=%0d/%0d", cb_id, rcvd, n_beats);
                errors++;
                return;
            end
        end
        got_valid_flag = slot_was_valid;
        @(negedge clk);
        tb_rd_ready = 1'b1;
        if (got_valid_flag && rcvd != n_beats) begin
            $display("FAIL: read job cb=%0d beat mismatch rcvd=%0d exp=%0d", cb_id, rcvd, n_beats);
            errors++;
        end
        @(posedge clk);
    endtask

    // Helper: run standalone nr_rate_dematcher (harq_combine_in=0) to get golden single-RV CB
    task automatic run_dm_standalone(
        input int rv_v,
        input int e_v,
        input int n_cb_v,
        input int n_fill_v,
        input int seed_v,
        output logic [DW-1:0] out_cb [0:1023]
    );
        int in_b, out_b, si, ri, cyc;
        in_b  = (e_v + 31) / 32;
        out_b = (n_cb_v + 31) / 32;
        for (int b = 0; b < in_b; b++) begin
            for (int k = 0; k < 32; k++) begin
                int idx = b*32 + k;
                int val = ((idx * 17 + seed_v * 31) % 121) - 60; // [-60, +60]
                dm_rx_llrs[b][k*8 +: 8] = val[7:0];
            end
        end

        dm_mode = 1'b0;
        @(negedge clk);
        dm_bg       = 1'b1;
        dm_z        = 9'd16;
        dm_rv       = rv_v[1:0];
        dm_qm       = 4'd2;
        dm_e_len    = e_v[16:0];
        dm_n_cb     = n_cb_v[14:0];
        dm_n_filler = n_fill_v[13:0];
        dm_comb_in  = 1'b0;
        dm_comb_out = 1'b0;
        dm_start    = 1'b1;
        @(posedge clk);
        @(negedge clk);
        dm_start    = 1'b0;

        si = 0; ri = 0; cyc = 0;
        while (!dm_done) begin
            @(negedge clk);
            dm_in_valid  = (si < in_b);
            dm_in_data   = (si < in_b) ? dm_rx_llrs[si] : '0;
            dm_out_ready = 1'b1;
            @(posedge clk);
            cyc++;
            if (dm_in_valid && dm_in_ready) si++;
            if (dm_out_valid && dm_out_ready) begin
                out_cb[ri] = dm_out_data;
                ri++;
            end
            if (cyc > 20000) begin
                $display("FAIL: standalone DM timeout!");
                errors++;
                return;
            end
        end
        @(negedge clk);
        dm_in_valid = 1'b0;
        @(posedge clk);
    endtask

    // Helper: run coupled nr_rate_dematcher <-> harq_ddr4_mgr (Read Combine-In -> Dematch Combine -> Write Combine-Out)
    task automatic run_live_harq_rv(
        input logic [SLOT_W-1:0] cb_id,
        input logic [15:0]       hid,
        input int                rv_v,
        input int                e_v,
        input int                n_cb_v,
        input int                n_fill_v,
        input int                seed_v,
        input logic              exp_slot_valid,
        output logic [DW-1:0]    captured_out [0:1023]
    );
        int in_b, out_b, si, ri, cyc;
        logic read_done_seen, dm_done_seen;
        logic [DW-1:0] local_out [0:1023];

        in_b  = (e_v + 31) / 32;
        out_b = (n_cb_v + 31) / 32;
        for (int b = 0; b < in_b; b++) begin
            for (int k = 0; k < 32; k++) begin
                int idx = b*32 + k;
                int val = ((idx * 17 + seed_v * 31) % 121) - 60;
                dm_rx_llrs[b][k*8 +: 8] = val[7:0];
            end
        end

        // Phase A: Probe / Read Combine-In from harq_ddr4_mgr
        dm_mode = 1'b1;
        @(negedge clk);
        job_op        = OP_READ_COMBINE_IN;
        job_cb_id     = cb_id;
        job_harq_id   = hid;
        job_n_llrs    = n_cb_v[15:0];
        job_comb_in   = 1'b1;
        job_clear_ctx = 1'b0;
        job_valid     = 1'b1;
        @(posedge clk);
        while (!job_ready) @(posedge clk);
        @(negedge clk);
        job_valid     = 1'b0;
        // Wait 5 cycles for ST_LOOKUP_ADDR -> ST_LOOKUP_RD -> ST_LOOKUP_CHK -> ST_LOOKUP_EVAL
        @(posedge clk);
        @(posedge clk);
        @(posedge clk);
        @(posedge clk);
        @(posedge clk);

        if (slot_was_valid !== exp_slot_valid) begin
            $display("FAIL [LIVE HARQ RV%0d]: slot_was_valid got=%0d exp=%0d", rv_v, slot_was_valid, exp_slot_valid);
            errors++;
        end

        // Launch nr_rate_dematcher with harq_combine_in = slot_was_valid!
        // Note: if slot_was_valid==0 (RV0 fast path), harq_ddr4_mgr already finished read, so we can immediately
        // start OP_WRITE_COMBINE_OUT in parallel with nr_rate_dematcher; if slot_was_valid==1, we first stream
        // harq_rd into nr_rate_dematcher (capturing combined output), then write combined output to DDR4!
        if (!slot_was_valid) begin
            // Zero-read RV0 fast path: start OP_WRITE_COMBINE_OUT immediately in parallel with DM!
            while (!job_ready) @(posedge clk);
            @(negedge clk);
            job_op        = OP_WRITE_COMBINE_OUT;
            job_cb_id     = cb_id;
            job_harq_id   = hid;
            job_n_llrs    = n_cb_v[15:0];
            job_comb_in   = 1'b0;
            job_clear_ctx = 1'b0;
            job_valid     = 1'b1;
            dm_bg         = 1'b1;
            dm_z          = 9'd16;
            dm_rv         = rv_v[1:0];
            dm_qm         = 4'd2;
            dm_e_len      = e_v[16:0];
            dm_n_cb       = n_cb_v[14:0];
            dm_n_filler   = n_fill_v[13:0];
            dm_comb_in    = 1'b0;
            dm_comb_out   = 1'b1;
            dm_start      = 1'b1;
            @(posedge clk);
            @(negedge clk);
            job_valid     = 1'b0;
            dm_start      = 1'b0;

            si = 0; ri = 0; cyc = 0;
            dm_done_seen   = 1'b0;
            read_done_seen = 1'b0;
            while (!dm_done_seen || !read_done_seen) begin
                @(negedge clk);
                dm_in_valid  = (si < in_b);
                dm_in_data   = (si < in_b) ? dm_rx_llrs[si] : '0;
                dm_out_ready = 1'b1;
                @(posedge clk);
                cyc++;
                if (dm_in_valid && dm_in_ready) si++;
                if (dm_out_valid && dm_out_ready && dm_harq_out_valid && harq_wr_ready) begin
                    captured_out[ri] = dm_out_data;
                    ri++;
                end
                if (dm_done) dm_done_seen = 1'b1;
                if (job_done) read_done_seen = 1'b1;
                if (cyc > 30000) begin
                    $display("FAIL [LIVE HARQ RV0]: timeout!");
                    errors++;
                    return;
                end
            end
        end else begin
            // Combine-In hit: stream harq_rd directly from harq_ddr4_mgr -> nr_rate_dematcher.harq_in!
            @(negedge clk);
            dm_bg       = 1'b1;
            dm_z        = 9'd16;
            dm_rv       = rv_v[1:0];
            dm_qm       = 4'd2;
            dm_e_len    = e_v[16:0];
            dm_n_cb     = n_cb_v[14:0];
            dm_n_filler = n_fill_v[13:0];
            dm_comb_in  = 1'b1;
            dm_comb_out = 1'b0; // Capture combined output, then commit via OP_WRITE_COMBINE_OUT
            dm_start    = 1'b1;
            @(posedge clk);
            @(negedge clk);
            dm_start    = 1'b0;

            si = 0; ri = 0; cyc = 0;
            dm_done_seen   = 1'b0;
            read_done_seen = 1'b0;
            while (!dm_done_seen || !read_done_seen) begin
                @(negedge clk);
                dm_in_valid  = (si < in_b);
                dm_in_data   = (si < in_b) ? dm_rx_llrs[si] : '0;
                dm_out_ready = 1'b1;
                @(posedge clk);
                cyc++;
                if (dm_in_valid && dm_in_ready) si++;
                if (dm_out_valid && dm_out_ready) begin
                    local_out[ri]    = dm_out_data;
                    captured_out[ri] = dm_out_data;
                    ri++;
                end
                if (dm_done) dm_done_seen = 1'b1;
                if (job_done) read_done_seen = 1'b1;
                if (cyc > 30000) begin
                    $display("FAIL [LIVE HARQ RV%0d RD]: timeout!", rv_v);
                    errors++;
                    return;
                end
            end

            // Phase B: Write combined soft buffer back to DDR4 (combine-out)
            dm_mode = 1'b0;
            for (int i = 0; i < out_b; i++) tx_buf[i] = local_out[i];
            run_write_job(cb_id, hid, n_cb_v, 1'b0);
        end
        dm_mode = 1'b0;
        @(negedge clk);
        dm_in_valid = 1'b0;
        @(posedge clk);
    endtask

    // ------------------------------------------------------------------------
    // Main Verification Sequence
    // ------------------------------------------------------------------------
    initial begin
        int scrub_cycs;
        logic vflag, eflag;
        logic [31:0] rd_before, wr_before;
        int n_beats_384;
        int mismatches;
        logic [DW-1:0] dm_only_0 [0:1023];
        logic [DW-1:0] dm_only_2 [0:1023];
        logic [DW-1:0] dm_only_3 [0:1023];
        logic [DW-1:0] exp_comb  [0:1023];

        errors = 0;
        do_reset();

        // ====================================================================
        // TEST 1: Hardware Reset Scrub & Zero-Read RV0 Fast Path
        // ====================================================================
        $display("--- TEST 1: Post-Reset Validity Scrub & Zero-Read RV0 Fast Path ---");
        wait_scrub_done(scrub_cycs);
        $display("PASS [T1] Full 131,072-slot reset scrub completed in %0d cycles (%.2f us @ 250 MHz)",
                 scrub_cycs, real'(scrub_cycs) * 0.004);

        run_ctrl_job(OP_READ_COMBINE_IN, 17'h00000, 16'h0011, 16'd25344, 1'b1, 1'b0, vflag, eflag);
        if (vflag !== 1'b0 || eflag !== 1'b0 || rd_beats !== 32'd0) begin
            $display("FAIL [T1] fresh slot 0: vflag=%0d err=%0d rd_beats=%0d", vflag, eflag, rd_beats);
            errors++;
        end
        run_ctrl_job(OP_READ_COMBINE_IN, 17'h1FFFF, 16'h0022, 16'd25344, 1'b1, 1'b0, vflag, eflag);
        if (vflag !== 1'b0 || eflag !== 1'b0 || rd_beats !== 32'd0 || fast_path_hits !== 32'd2) begin
            $display("FAIL [T1] fresh max slot 131071: vflag=%0d err=%0d rd_beats=%0d fp=%0d",
                     vflag, eflag, rd_beats, fast_path_hits);
            errors++;
        end else begin
            $display("PASS [T1] Zero-read RV0 fast path verified (rd_beats=0, fast_path_hits=%0d)", fast_path_hits);
        end

        // ====================================================================
        // TEST 2: Full 25,344-Byte (BG1 Z=384) Dual-Channel Striping (EVEN/ODD)
        // ====================================================================
        $display("--- TEST 2: Full 25,344-Byte (BG1 Z=384) Dual-Channel Striping (ch0 TOP & ch1 BOT) ---");
        n_beats_384 = 25344 / 32; // 792 stream beats = 396 EMIF beats (6x64 + 12)

        // Pattern A -> EVEN slot 17'h00024 (ch0 TOP, local_slot = 16'h0012, harq_id = 0x00A5)
        for (int b = 0; b < n_beats_384; b++) begin
            for (int k = 0; k < 32; k++) begin
                automatic int idx = b*32 + k;
                automatic int v   = ((idx * 13 + 7) % 255) - 127;
                tx_buf[b][k*8 +: 8] = v[7:0];
                cb_buf0[b][k*8 +: 8] = v[7:0];
            end
        end
        run_write_job(17'h00024, 16'h00A5, 25344, 1'b0);

        // Pattern B -> ODD slot 17'h1FFFD (ch1 BOT, local_slot = 16'hFFFE, harq_id = 0x005A)
        for (int b = 0; b < n_beats_384; b++) begin
            for (int k = 0; k < 32; k++) begin
                automatic int idx = b*32 + k;
                automatic int v   = ((idx * 29 + 19) % 255) - 127;
                tx_buf[b][k*8 +: 8] = v[7:0];
                cb_buf1[b][k*8 +: 8] = v[7:0];
            end
        end
        run_write_job(17'h1FFFD, 16'h005A, 25344, 1'b0);

        if (ch0_wr_beats !== 32'd396 || ch1_wr_beats !== 32'd396) begin
            $display("FAIL [T2] channel striping wr_beats ch0=%0d ch1=%0d (exp 396/396)", ch0_wr_beats, ch1_wr_beats);
            errors++;
        end

        // Readback EVEN slot (ch0 TOP)
        run_read_job(17'h00024, 16'h00A5, 25344, 1'b0, vflag);
        mismatches = 0;
        for (int b = 0; b < n_beats_384; b++) begin
            if (rx_buf[b] !== cb_buf0[b]) mismatches++;
        end
        if (!vflag || mismatches != 0 || ch0_rd_beats !== 32'd396 || ch1_rd_beats !== 32'd0) begin
            $display("FAIL [T2] ch0 TOP readback vflag=%0d mis=%0d ch0_rd=%0d ch1_rd=%0d",
                     vflag, mismatches, ch0_rd_beats, ch1_rd_beats);
            errors++;
        end

        // Readback ODD slot (ch1 BOT)
        run_read_job(17'h1FFFD, 16'h005A, 25344, 1'b0, vflag);
        mismatches = 0;
        for (int b = 0; b < n_beats_384; b++) begin
            if (rx_buf[b] !== cb_buf1[b]) mismatches++;
        end
        if (!vflag || mismatches != 0 || ch1_rd_beats !== 32'd396) begin
            $display("FAIL [T2] ch1 BOT readback vflag=%0d mis=%0d ch1_rd=%0d", vflag, mismatches, ch1_rd_beats);
            errors++;
        end else begin
            $display("PASS [T2] 25,344B BG1 Z=384 EVEN(ch0 TOP) & ODD(ch1 BOT) 100%% bit-exact (396/396 EMIF beats each)");
        end

        // ====================================================================
        // TEST 3: Odd Stream-Beat Count & Tail Zero-Padding (n_llrs = 990)
        // ====================================================================
        $display("--- TEST 3: Odd Stream-Beat Count & Tail Zero-Padding (n_llrs = 990) ---");
        for (int b = 0; b < 31; b++) begin
            for (int k = 0; k < 32; k++) begin
                automatic int idx = b*32 + k;
                // Deliberately put 0xAA garbage in tail bytes 990, 991 to verify hardware zero-masking!
                tx_buf[b][k*8 +: 8] = (idx < 990) ? ((idx * 7 + 3) & 8'h7F) : 8'hAA;
            end
        end
        run_write_job(17'h00101, 16'h0033, 990, 1'b0); // ODD slot -> ch1 BOT, local_slot = 0x0080
        // Verify DDR4 backing memory word 15 has zeros in bytes 30..63!
        begin
            logic [24:0] tail_addr;
            logic [511:0] tail_word;
            tail_addr = {16'h0080, 9'd15};
            tail_word = u_emif_bot.mem[tail_addr];
            if (tail_word[511:240] !== 272'd0) begin
                $display("FAIL [T3] DDR4 tail word upper bytes not zero-padded: %068x", tail_word[511:240]);
                errors++;
            end
        end
        run_read_job(17'h00101, 16'h0033, 990, 1'b0, vflag);
        mismatches = 0;
        for (int b = 0; b < 31; b++) begin
            logic [DW-1:0] exp_w;
            exp_w = tx_buf[b];
            if (b == 30) exp_w[255:240] = 16'd0; // Tail bytes 990, 991 must be 0
            if (rx_buf[b] !== exp_w) mismatches++;
        end
        if (!vflag || mismatches != 0) begin
            $display("FAIL [T3] 990B odd-beat readback vflag=%0d mis=%0d", vflag, mismatches);
            errors++;
        end else begin
            $display("PASS [T3] 990B odd-beat (31 stream / 16 EMIF) & tail zero-padding 100%% bit-exact");
        end

        // ====================================================================
        // TEST 4: Live RTL nr_rate_dematcher <-> harq_ddr4_mgr Multi-RV IR Combine
        // ====================================================================
        $display("--- TEST 4: Live RTL nr_rate_dematcher <-> harq_ddr4_mgr Multi-RV IR (RV0 -> RV2 -> RV3) ---");
        // Compute golden standalone dematch for RV0, RV2, RV3 (BG1 Z=16, N_cb=1056, filler=16, E=704)
        run_dm_standalone(0, 704, 1056, 16, 1, dm_only_0);
        run_dm_standalone(2, 704, 1056, 16, 2, dm_only_2);
        run_dm_standalone(3, 704, 1056, 16, 3, dm_only_3);

        // Step 4a: Live RV0 on fresh slot 17'h00080 (ch0 TOP) -> RV0 fast path (slot_was_valid=0) + write DDR4
        rd_before = rd_beats;
        run_live_harq_rv(17'h00080, 16'h0077, 0, 704, 1056, 16, 1, 1'b0, cb_buf0);
        mismatches = 0;
        for (int b = 0; b < (1056/32); b++) if (cb_buf0[b] !== dm_only_0[b]) mismatches++;
        if (rd_beats !== rd_before || mismatches != 0) begin
            $display("FAIL [T4a] RV0 live fast path rd_delta=%0d mis=%0d", rd_beats - rd_before, mismatches);
            errors++;
        end

        // Step 4b: Live RV2 on same slot 17'h00080 -> DDR4 combine-in (slot_was_valid=1) + combine-out
        run_live_harq_rv(17'h00080, 16'h0077, 2, 704, 1056, 16, 2, 1'b1, cb_buf1);
        mismatches = 0;
        for (int b = 0; b < (1056/32); b++) begin
            for (int k = 0; k < 32; k++) begin
                automatic int idx = b*32 + k;
                automatic logic signed [7:0] exp_b;
                // filler region for BG1 Z=16 n_filler=16: [20*16 - 16 .. 20*16 - 1] = [304..319]
                if (idx >= 304 && idx < 320) exp_b = 8'sd127;
                else exp_b = sat_add8(dm_only_0[b][k*8 +: 8], dm_only_2[b][k*8 +: 8]);
                exp_comb[b][k*8 +: 8] = exp_b;
            end
            if (cb_buf1[b] !== exp_comb[b]) mismatches++;
        end
        if (mismatches != 0) begin
            $display("FAIL [T4b] RV0+RV2 live HARQ combine mismatch=%0d", mismatches);
            errors++;
        end

        // Step 4c: Live RV3 on same slot 17'h00080 -> DDR4 combine-in (RV0+RV2+RV3)
        run_live_harq_rv(17'h00080, 16'h0077, 3, 704, 1056, 16, 3, 1'b1, cb_buf2);
        mismatches = 0;
        for (int b = 0; b < (1056/32); b++) begin
            for (int k = 0; k < 32; k++) begin
                automatic int idx = b*32 + k;
                automatic logic signed [7:0] exp_b;
                if (idx >= 304 && idx < 320) exp_b = 8'sd127;
                else exp_b = sat_add8(exp_comb[b][k*8 +: 8], dm_only_3[b][k*8 +: 8]);
                if (cb_buf2[b][k*8 +: 8] !== exp_b) mismatches++;
            end
        end
        if (mismatches != 0) begin
            $display("FAIL [T4c] RV0+RV2+RV3 live HARQ combine mismatch=%0d", mismatches);
            errors++;
        end else begin
            $display("PASS [T4] Live nr_rate_dematcher <-> harq_ddr4_mgr RV0->RV2->RV3 IR combine 100%% bit-exact!");
        end

        // ====================================================================
        // TEST 5: Cross-Owner (harq_id) Isolation, CLEAR_SLOT, flags_clear_ctx, SCRUB_ALL, job_err
        // ====================================================================
        $display("--- TEST 5: Cross-Owner Isolation, CLEAR_SLOT, flags_clear_ctx, SCRUB_ALL, Error Handling ---");
        // 5a: Cross-owner read on valid slot 17'h00024 (owned by 0x00A5) using WRONG harq_id 0x00EE
        rd_before = rd_beats;
        run_ctrl_job(OP_READ_COMBINE_IN, 17'h00024, 16'h00EE, 16'd25344, 1'b1, 1'b0, vflag, eflag);
        if (vflag !== 1'b0 || eflag !== 1'b0 || rd_beats !== rd_before) begin
            $display("FAIL [T5a] cross-owner leaked data! vflag=%0d err=%0d rd_delta=%0d",
                     vflag, eflag, rd_beats - rd_before);
            errors++;
        end
        // Verify slot 17'h00024 is now cleared even for original owner 0x00A5
        run_ctrl_job(OP_READ_COMBINE_IN, 17'h00024, 16'h00A5, 16'd25344, 1'b1, 1'b0, vflag, eflag);
        if (vflag !== 1'b0) begin
            $display("FAIL [T5a] slot 0x00024 not invalidated after cross-owner isolation!");
            errors++;
        end

        // 5b: CLEAR_SLOT on valid slot 17'h1FFFD without touching DDR4
        rd_before = rd_beats; wr_before = wr_beats;
        run_ctrl_job(OP_CLEAR_SLOT, 17'h1FFFD, 16'h005A, 16'd0, 1'b0, 1'b0, vflag, eflag);
        if (vflag !== 1'b1 || rd_beats !== rd_before || wr_beats !== wr_before) begin
            $display("FAIL [T5b] CLEAR_SLOT prev_valid=%0d rd_d=%0d wr_d=%0d",
                     vflag, rd_beats - rd_before, wr_beats - wr_before);
            errors++;
        end
        run_ctrl_job(OP_READ_COMBINE_IN, 17'h1FFFD, 16'h005A, 16'd25344, 1'b1, 1'b0, vflag, eflag);
        if (vflag !== 1'b0) begin
            $display("FAIL [T5b] slot 0x1FFFD still valid after CLEAR_SLOT!");
            errors++;
        end

        // 5c: OP_WRITE_COMBINE_OUT with flags_clear_ctx=1 clears valid slot 17'h00101 without DDR4 write
        wr_before = wr_beats;
        run_ctrl_job(OP_WRITE_COMBINE_OUT, 17'h00101, 16'h0033, 16'd990, 1'b0, 1'b1, vflag, eflag);
        if (wr_beats !== wr_before) begin
            $display("FAIL [T5c] flags_clear_ctx write touched DDR4!");
            errors++;
        end
        run_ctrl_job(OP_READ_COMBINE_IN, 17'h00101, 16'h0033, 16'd990, 1'b1, 1'b0, vflag, eflag);
        if (vflag !== 1'b0) begin
            $display("FAIL [T5c] slot 0x00101 still valid after flags_clear_ctx!");
            errors++;
        end

        // 5d: OP_SCRUB_ALL clears remaining valid slot 17'h00080
        run_ctrl_job(OP_SCRUB_ALL, 17'd0, 16'd0, 16'd0, 1'b0, 1'b0, vflag, eflag);
        run_ctrl_job(OP_READ_COMBINE_IN, 17'h00080, 16'h0077, 16'd1056, 1'b1, 1'b0, vflag, eflag);
        if (vflag !== 1'b0) begin
            $display("FAIL [T5d] slot 0x00080 still valid after OP_SCRUB_ALL!");
            errors++;
        end

        // 5e: Invalid n_llrs = 0 and n_llrs = 32769 deterministic job_err
        run_ctrl_job(OP_WRITE_COMBINE_OUT, 17'h00010, 16'h0001, 16'd0, 1'b0, 1'b0, vflag, eflag);
        if (!eflag) begin $display("FAIL [T5e] n_llrs=0 not rejected!"); errors++; end
        run_ctrl_job(OP_READ_COMBINE_IN, 17'h00010, 16'h0001, 16'd32769, 1'b1, 1'b0, vflag, eflag);
        if (!eflag) begin $display("FAIL [T5e] n_llrs=32769 not rejected!"); errors++; end

        $display("PASS [T5] Cross-owner isolation, CLEAR_SLOT, flags_clear_ctx, SCRUB_ALL, job_err verified (iso_clears=%0d)",
                 isolation_clears);

        // ====================================================================
        // TEST 6: Heavy Backpressure Stress (EMIF waitrequest + Stream Throttling)
        // ====================================================================
        $display("--- TEST 6: Heavy Backpressure Stress (EMIF waitrequest + 256-bit Stream Throttling) ---");
        emif_bp_en = 1'b1;

        for (int b = 0; b < n_beats_384; b++) begin
            for (int k = 0; k < 32; k++) begin
                automatic int idx = b*32 + k;
                automatic int v   = ((idx * 37 + 11) % 255) - 127;
                tx_buf[b][k*8 +: 8]  = v[7:0];
                cb_buf0[b][k*8 +: 8] = v[7:0];
            end
        end
        run_write_job(17'h01234, 16'h00CC, 25344, 1'b1); // ch0 TOP + heavy throttling
        run_write_job(17'h01235, 16'h00DD, 25344, 1'b1); // ch1 BOT + heavy throttling

        run_read_job(17'h01234, 16'h00CC, 25344, 1'b1, vflag);
        mismatches = 0;
        for (int b = 0; b < n_beats_384; b++) if (rx_buf[b] !== cb_buf0[b]) mismatches++;
        if (!vflag || mismatches != 0) begin
            $display("FAIL [T6] ch0 TOP backpressure stress vflag=%0d mis=%0d", vflag, mismatches);
            errors++;
        end

        run_read_job(17'h01235, 16'h00DD, 25344, 1'b1, vflag);
        mismatches = 0;
        for (int b = 0; b < n_beats_384; b++) if (rx_buf[b] !== cb_buf0[b]) mismatches++;
        if (!vflag || mismatches != 0) begin
            $display("FAIL [T6] ch1 BOT backpressure stress vflag=%0d mis=%0d", vflag, mismatches);
            errors++;
        end else begin
            $display("PASS [T6] Heavy backpressure stress (both ch0 TOP & ch1 BOT 25,344B) 100%% bit-exact!");
        end

        // Final Protocol & Counter Sanity Check
        if (ch0_proto_err != 0 || ch1_proto_err != 0) begin
            $display("FAIL: Avalon-MM protocol errors ch0=%0d ch1=%0d", ch0_proto_err, ch1_proto_err);
            errors += ch0_proto_err + ch1_proto_err;
        end
        if (ch0_rd_beats != ch0_bfm_rd || ch1_rd_beats != ch1_bfm_rd ||
            ch0_wr_beats != ch0_bfm_wr || ch1_wr_beats != ch1_bfm_wr ||
            rd_beats != (ch0_rd_beats + ch1_rd_beats) ||
            wr_beats != (ch0_wr_beats + ch1_wr_beats)) begin
            $display("FAIL: Telemetry counter mismatch! rd=%0d/%0d+%0d wr=%0d/%0d+%0d",
                     rd_beats, ch0_bfm_rd, ch1_bfm_rd, wr_beats, ch0_bfm_wr, ch1_bfm_wr);
            errors++;
        end

        $display("===================================================================");
        $display("Telemetry: rd_beats=%0d (ch0=%0d, ch1=%0d) | wr_beats=%0d (ch0=%0d, ch1=%0d)",
                 rd_beats, ch0_rd_beats, ch1_rd_beats, wr_beats, ch0_wr_beats, ch1_wr_beats);
        $display("Counters : fast_path_hits=%0d | combine_hits=%0d | isolation_clears=%0d",
                 fast_path_hits, combine_hits, isolation_clears);
        $display("ProtoErr : ch0=%0d | ch1=%0d | Total errors=%0d", ch0_proto_err, ch1_proto_err, errors);
        $display("===================================================================");
        if (errors == 0) begin
            $display("HARQ_DDR4_MGR_PASS");
            $finish(0);
        end else begin
            $display("HARQ_DDR4_MGR_FAIL");
            $finish(1);
        end
    end
endmodule
