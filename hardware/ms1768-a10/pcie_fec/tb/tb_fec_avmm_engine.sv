// SPDX-License-Identifier: GPL-3.0-only
// Self-checking testbench for fec_avmm_engine + fec_unified_worker (1x Enc + 4x Dec + Dual DDR4 HARQ).
// Exercises:
//   - 128 KiB 256-bit dual-port staging RAM model (periodic waitrequest + 2-cycle read latency)
//   - Dual 512-bit burst DDR4-2133 EMIF behavioral models (ch0 TOP + ch1 BOT, strict ECC & 8 KiB page checks)
//   - BAR2 32-bit CSRs including 0x3C HARQ_DDR4_STATUS, 0x40..0x4C HARQ telemetry, CTRL[3] HARQ_SCRUB
//   - Loopback mode (CTRL[2]=1): mixed 6-job batch
//   - Real 3GPP TS 38.212 11-CB Encode Golden Batch (7 raw + 4 full-chain)
//   - Real 3GPP TS 38.212 5-CB AWGN Decode Golden Batch (8/10/8 NMS 0.75)
//   - 4x Parallel Decode Speedup Verification (1x vs 4x dec_bg1_z384_r067_crc)
//   - End-to-End Dual-Channel DDR4 HARQ IR Recovery (BOTH EVEN cb_id=42 ch0 TOP & ODD cb_id=43 ch1 BOT):
//       RV0 (DECODE_FAILED -> DDR4 write) -> RV2 (DDR4 read + combine -> FEC_STATUS_OK bit-exact)
//       + same-batch same-cb_id HARQ hazard serialization + HARQ_CONTEXT_CLEAR + CSR HARQ_SCRUB
//   - Worker rejection paths (q_m=3, Z=17 enc/dec) + mixed decode->encode recovery + mid-decode SOFT_RESET
`timescale 1ns/1ps

`include "fec_protocol.svh"

// Behavioral 512-bit Avalon-MM Burst DDR4-2133 EMIF Slave Model (strict ECC BE & 8 KiB page checks)
module tb_ddr4_emif_model #(
    parameter int CH_ID = 0
) (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         amm_read,
    input  logic         amm_write,
    input  logic [24:0]  amm_address,
    input  logic [6:0]   amm_burstcount,
    input  logic [511:0] amm_writedata,
    input  logic [63:0]  amm_byteenable,
    output logic         amm_waitrequest,
    output logic [511:0] amm_readdata,
    output logic         amm_readdatavalid,
    output int           proto_errors
);
    logic [511:0] mem [logic [24:0]];

    // Simple burst read queue + 4-cycle latency shift register
    logic [24:0]  rd_q_addr [0:255];
    logic [7:0]   rd_q_wptr, rd_q_rptr;
    logic [8:0]   rd_q_cnt;
    logic         rd_pipe_v [0:3];
    logic [511:0] rd_pipe_d [0:3];

    // Write burst state
    logic         wr_active;
    logic [24:0]  wr_addr;
    logic [6:0]   wr_rem;
    logic [3:0]   stall_cnt;

    assign amm_waitrequest = (stall_cnt == 4'd5) || (rd_q_cnt >= 9'd180);

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            stall_cnt         <= CH_ID[3:0];
            wr_active         <= 1'b0;
            wr_addr           <= 25'd0;
            wr_rem            <= 7'd0;
            rd_q_wptr         <= 8'd0;
            rd_q_rptr         <= 8'd0;
            rd_q_cnt          <= 9'd0;
            amm_readdata      <= 512'd0;
            amm_readdatavalid <= 1'b0;
            proto_errors      <= 0;
            for (int k = 0; k < 4; k++) begin
                rd_pipe_v[k] <= 1'b0;
                rd_pipe_d[k] <= 512'd0;
            end
        end else begin
            stall_cnt <= (stall_cnt == 4'd6) ? 4'd0 : (stall_cnt + 4'd1);

            // Handle write burst
            if (amm_write && !amm_waitrequest) begin
                if (amm_byteenable !== 64'hFFFF_FFFF_FFFF_FFFF) begin
                    $display("[FAIL][DDR4 ch%0d] Non-full ECC byteenable 0x%016x!", CH_ID, amm_byteenable);
                    proto_errors <= proto_errors + 1;
                end
                if (!wr_active) begin
                    if (({1'b0, amm_address[6:0]} + {1'b0, amm_burstcount}) > 8'd128) begin
                        $display("[FAIL][DDR4 ch%0d] Write burst crosses 8 KiB page! addr=0x%07x bc=%0d", CH_ID, amm_address, amm_burstcount);
                        proto_errors <= proto_errors + 1;
                    end
                    mem[amm_address] = amm_writedata;
                    if (amm_burstcount > 7'd1) begin
                        wr_active <= 1'b1;
                        wr_addr   <= amm_address + 25'd1;
                        wr_rem    <= amm_burstcount - 7'd1;
                    end
                end else begin
                    mem[wr_addr] = amm_writedata;
                    if (wr_rem == 7'd1) begin
                        wr_active <= 1'b0;
                        wr_rem    <= 7'd0;
                    end else begin
                        wr_addr <= wr_addr + 25'd1;
                        wr_rem  <= wr_rem - 7'd1;
                    end
                end
            end

            // Handle read burst enqueue + dequeue
            begin
                logic [8:0] add_cnt;
                logic       pop_one;
                add_cnt = 9'd0;
                if (amm_read && !amm_waitrequest) begin
                    if (({1'b0, amm_address[6:0]} + {1'b0, amm_burstcount}) > 8'd128) begin
                        $display("[FAIL][DDR4 ch%0d] Read burst crosses 8 KiB page! addr=0x%07x bc=%0d", CH_ID, amm_address, amm_burstcount);
                        proto_errors <= proto_errors + 1;
                    end
                    for (int b = 0; b < int'(amm_burstcount); b++) begin
                        rd_q_addr[(rd_q_wptr + b[7:0]) & 8'hFF] <= amm_address + b[24:0];
                    end
                    rd_q_wptr <= rd_q_wptr + {1'b0, amm_burstcount};
                    add_cnt    = {2'd0, amm_burstcount};
                end

                pop_one = (rd_q_cnt != 9'd0);
                if (pop_one) begin
                    logic [24:0] ra;
                    ra = rd_q_addr[rd_q_rptr];
                    rd_pipe_v[0] <= 1'b1;
                    rd_pipe_d[0] <= mem.exists(ra) ? mem[ra] : 512'd0;
                    rd_q_rptr    <= rd_q_rptr + 8'd1;
                end else begin
                    rd_pipe_v[0] <= 1'b0;
                end
                rd_q_cnt <= rd_q_cnt + add_cnt - {8'd0, pop_one};
            end

            for (int k = 1; k < 4; k++) begin
                rd_pipe_v[k] <= rd_pipe_v[k - 1];
                rd_pipe_d[k] <= rd_pipe_d[k - 1];
            end
            amm_readdatavalid <= rd_pipe_v[3];
            amm_readdata      <= rd_pipe_d[3];
        end
    end
endmodule

module tb_fec_avmm_engine;

    `include "../tb/phase5_golden_params.svh"

    localparam int STAGING_BYTES = 262144;
    localparam int RAM_ADDR_W    = $clog2(STAGING_BYTES);
    localparam int NUM_DEC_CORES = 4;

    // CSR byte offsets (BAR2 0x100 + offset)
    localparam logic [7:0] CSR_MAGIC          = 8'h00;
    localparam logic [7:0] CSR_CAPABILITIES   = 8'h04;
    localparam logic [7:0] CSR_CTRL           = 8'h08;
    localparam logic [7:0] CSR_STATUS         = 8'h0C;
    localparam logic [7:0] CSR_DESC_BASE_OFF  = 8'h10;
    localparam logic [7:0] CSR_COMP_BASE_OFF  = 8'h14;
    localparam logic [7:0] CSR_BATCH_COUNT    = 8'h18;
    localparam logic [7:0] CSR_COMPLETED_CNT  = 8'h1C;
    localparam logic [7:0] CSR_TOTAL_OPS_LO   = 8'h20;
    localparam logic [7:0] CSR_TOTAL_OPS_HI   = 8'h24;
    localparam logic [7:0] CSR_LAST_CYCLES    = 8'h28;
    localparam logic [7:0] CSR_ERR_CODE       = 8'h2C;
    localparam logic [7:0] CSR_INVALID_CNT    = 8'h30;
    localparam logic [7:0] CSR_ABI_VER        = 8'h34;
    localparam logic [7:0] CSR_STAGING_BYTES  = 8'h38;
    localparam logic [7:0] CSR_HARQ_STATUS    = 8'h3C;
    localparam logic [7:0] CSR_HARQ_FAST_HITS = 8'h40;
    localparam logic [7:0] CSR_HARQ_CH0_BEATS = 8'h44;
    localparam logic [7:0] CSR_HARQ_CH1_BEATS = 8'h48;
    localparam logic [7:0] CSR_HARQ_ISO_CLRS  = 8'h4C;

    logic clk = 1'b0;
    logic rst_n = 1'b0;
    always #2 clk = ~clk; // 250 MHz (4 ns period)

    // CSR signals
    logic [7:0]  csr_address;
    logic        csr_read;
    logic        csr_write;
    logic [3:0]  csr_byteenable;
    logic [31:0] csr_writedata;
    logic [31:0] csr_readdata;
    logic        csr_readdatavalid;
    logic        csr_waitrequest;

    // 256-bit Staging RAM Avalon-MM signals
    logic [RAM_ADDR_W-1:0] ram_address;
    logic                  ram_read;
    logic                  ram_write;
    logic [31:0]           ram_byteenable;
    logic [255:0]          ram_writedata;
    logic                  ram_burstcount;
    logic                  ram_waitrequest;
    logic [255:0]          ram_readdata;
    logic                  ram_readdatavalid;

    // Engine <-> Worker interconnect
    logic                  wrk_soft_reset;
    logic                  harq_scrub_req;
    logic                  wrk_valid;
    logic                  wrk_ready;
    logic [15:0]           wrk_job_idx;
    logic [63:0]           wrk_cookie;
    logic [7:0]            wrk_op_type;
    logic [7:0]            wrk_flags;
    logic [7:0]            wrk_bg;
    logic [15:0]           wrk_z;
    logic [7:0]            wrk_rv;
    logic [31:0]           wrk_e;
    logic [31:0]           wrk_ncb;
    logic [15:0]           wrk_n_filler;
    logic [7:0]            wrk_q_m;
    logic [7:0]            wrk_cb_mode;
    logic [15:0]           wrk_cb_index;
    logic [7:0]            wrk_crc_req;
    logic [15:0]           wrk_iter_limit;
    logic                  wrk_early_stop;
    logic [RAM_ADDR_W-1:0] wrk_src_addr;
    logic [RAM_ADDR_W-1:0] wrk_dst_addr;
    logic [31:0]           wrk_src_len;
    logic [31:0]           wrk_dst_len;
    logic [63:0]           wrk_abs_cb_id;
    logic [63:0]           wrk_harq_id;
    logic [255:0]          wrk_ext_words;
    logic                  wrk_done;
    logic                  wrk_done_ready;
    logic [15:0]           wrk_done_job_idx;
    logic [63:0]           wrk_done_cookie;
    logic [7:0]            wrk_status;
    logic [31:0]           wrk_output_len;
    logic [7:0]            wrk_crc_result;
    logic [15:0]           wrk_actual_iters;
    logic [15:0]           wrk_err_code;
    logic [127:0]          wrk_comp_meta;
    logic [RAM_ADDR_W-1:0] wrk_ram_address;
    logic                  wrk_ram_read;
    logic                  wrk_ram_write;
    logic [31:0]           wrk_ram_byteenable;
    logic [255:0]          wrk_ram_writedata;
    logic                  wrk_ram_waitrequest;
    logic [255:0]          wrk_ram_readdata;
    logic                  wrk_ram_readdatavalid;

    // Dual-Channel 512-bit DDR4 HARQ interconnect
    logic         ch0_amm_read, ch0_amm_write, ch0_amm_waitrequest, ch0_amm_readdatavalid;
    logic [24:0]  ch0_amm_address;
    logic [6:0]   ch0_amm_burstcount;
    logic [511:0] ch0_amm_writedata, ch0_amm_readdata;
    logic [63:0]  ch0_amm_byteenable;
    int           ch0_proto_errs;

    logic         ch1_amm_read, ch1_amm_write, ch1_amm_waitrequest, ch1_amm_readdatavalid;
    logic [24:0]  ch1_amm_address;
    logic [6:0]   ch1_amm_burstcount;
    logic [511:0] ch1_amm_writedata, ch1_amm_readdata;
    logic [63:0]  ch1_amm_byteenable;
    int           ch1_proto_errs;

    logic         harq_scrub_busy;
    logic [31:0]  harq_rd_beats, harq_wr_beats;
    logic [31:0]  harq_ch0_rd_beats, harq_ch1_rd_beats;
    logic [31:0]  harq_ch0_wr_beats, harq_ch1_wr_beats;
    logic [31:0]  harq_fast_path_hits, harq_combine_hits, harq_isolation_clears;

    logic fec_busy;
    logic fec_err;

    fec_avmm_engine #(
        .STAGING_BYTES   (STAGING_BYTES),
        .RAM_ADDR_W      (RAM_ADDR_W),
        .MAX_BATCH       (256),
        .HAS_EXT_WORKER  (1'b1),
        .HAS_EXT_DECODER (1'b1),
        .HAS_DDR4_HARQ   (1'b1),
        .HAS_PHASE5A     (1'b1),
        .HAS_PHASE5B     (1'b1),
        .NUM_DEC_CORES   (NUM_DEC_CORES)
    ) dut (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .csr_address           (csr_address),
        .csr_read              (csr_read),
        .csr_write             (csr_write),
        .csr_byteenable        (csr_byteenable),
        .csr_writedata         (csr_writedata),
        .csr_readdata          (csr_readdata),
        .csr_readdatavalid     (csr_readdatavalid),
        .csr_waitrequest       (csr_waitrequest),
        .ram_address           (ram_address),
        .ram_read              (ram_read),
        .ram_write             (ram_write),
        .ram_byteenable        (ram_byteenable),
        .ram_writedata         (ram_writedata),
        .ram_burstcount        (ram_burstcount),
        .ram_waitrequest       (ram_waitrequest),
        .ram_readdata          (ram_readdata),
        .ram_readdatavalid     (ram_readdatavalid),
        .wrk_soft_reset        (wrk_soft_reset),
        .harq_scrub_req        (harq_scrub_req),
        .wrk_valid             (wrk_valid),
        .wrk_ready             (wrk_ready),
        .wrk_job_idx           (wrk_job_idx),
        .wrk_cookie            (wrk_cookie),
        .wrk_op_type           (wrk_op_type),
        .wrk_flags             (wrk_flags),
        .wrk_bg                (wrk_bg),
        .wrk_z                 (wrk_z),
        .wrk_rv                (wrk_rv),
        .wrk_e                 (wrk_e),
        .wrk_ncb               (wrk_ncb),
        .wrk_n_filler          (wrk_n_filler),
        .wrk_q_m               (wrk_q_m),
        .wrk_cb_mode           (wrk_cb_mode),
        .wrk_cb_index          (wrk_cb_index),
        .wrk_crc_req           (wrk_crc_req),
        .wrk_iter_limit        (wrk_iter_limit),
        .wrk_early_stop        (wrk_early_stop),
        .wrk_src_addr          (wrk_src_addr),
        .wrk_dst_addr          (wrk_dst_addr),
        .wrk_src_len           (wrk_src_len),
        .wrk_dst_len           (wrk_dst_len),
        .wrk_abs_cb_id         (wrk_abs_cb_id),
        .wrk_harq_id           (wrk_harq_id),
        .wrk_ext_words         (wrk_ext_words),
        .wrk_done              (wrk_done),
        .wrk_done_ready        (wrk_done_ready),
        .wrk_done_job_idx      (wrk_done_job_idx),
        .wrk_done_cookie       (wrk_done_cookie),
        .wrk_status            (wrk_status),
        .wrk_output_len        (wrk_output_len),
        .wrk_crc_result        (wrk_crc_result),
        .wrk_actual_iters      (wrk_actual_iters),
        .wrk_err_code          (wrk_err_code),
        .wrk_comp_meta         (wrk_comp_meta),
        .wrk_ram_address       (wrk_ram_address),
        .wrk_ram_read          (wrk_ram_read),
        .wrk_ram_write         (wrk_ram_write),
        .wrk_ram_byteenable    (wrk_ram_byteenable),
        .wrk_ram_writedata     (wrk_ram_writedata),
        .wrk_ram_waitrequest   (wrk_ram_waitrequest),
        .wrk_ram_readdata      (wrk_ram_readdata),
        .wrk_ram_readdatavalid (wrk_ram_readdatavalid),
        .ddr4_top_cal_ok       (1'b1),
        .ddr4_top_cal_fail     (1'b0),
        .ddr4_bot_cal_ok       (1'b1),
        .ddr4_bot_cal_fail     (1'b0),
        .ddr4_top_ecc_irq      (1'b0),
        .ddr4_bot_ecc_irq      (1'b0),
        .harq_scrub_busy       (harq_scrub_busy),
        .harq_combine_hits     (harq_combine_hits),
        .harq_fast_path_hits   (harq_fast_path_hits),
        .harq_ch0_rd_beats     (harq_ch0_rd_beats),
        .harq_ch1_rd_beats     (harq_ch1_rd_beats),
        .harq_ch0_wr_beats     (harq_ch0_wr_beats),
        .harq_ch1_wr_beats     (harq_ch1_wr_beats),
        .harq_isolation_clears (harq_isolation_clears),
        .fec_busy              (fec_busy),
        .fec_err               (fec_err)
    );

    fec_unified_worker #(
        .RAM_ADDR_W    (RAM_ADDR_W),
        .NUM_DEC_CORES (NUM_DEC_CORES),
        .HAS_DDR4_HARQ (1'b1)
    ) u_wrk (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .soft_reset            (wrk_soft_reset),
        .harq_scrub_req        (harq_scrub_req),
        .wrk_valid             (wrk_valid),
        .wrk_ready             (wrk_ready),
        .wrk_job_idx           (wrk_job_idx),
        .wrk_cookie            (wrk_cookie),
        .wrk_op_type           (wrk_op_type),
        .wrk_flags             (wrk_flags),
        .wrk_bg                (wrk_bg),
        .wrk_z                 (wrk_z),
        .wrk_rv                (wrk_rv),
        .wrk_e                 (wrk_e),
        .wrk_ncb               (wrk_ncb),
        .wrk_n_filler          (wrk_n_filler),
        .wrk_q_m               (wrk_q_m),
        .wrk_cb_mode           (wrk_cb_mode),
        .wrk_cb_index          (wrk_cb_index),
        .wrk_crc_req           (wrk_crc_req),
        .wrk_iter_limit        (wrk_iter_limit),
        .wrk_early_stop        (wrk_early_stop),
        .wrk_src_addr          (wrk_src_addr),
        .wrk_dst_addr          (wrk_dst_addr),
        .wrk_src_len           (wrk_src_len),
        .wrk_dst_len           (wrk_dst_len),
        .wrk_abs_cb_id         (wrk_abs_cb_id),
        .wrk_harq_id           (wrk_harq_id),
        .wrk_ext_words         (wrk_ext_words),
        .wrk_done              (wrk_done),
        .wrk_done_ready        (wrk_done_ready),
        .wrk_done_job_idx      (wrk_done_job_idx),
        .wrk_done_cookie       (wrk_done_cookie),
        .wrk_status            (wrk_status),
        .wrk_output_len        (wrk_output_len),
        .wrk_crc_result        (wrk_crc_result),
        .wrk_actual_iters      (wrk_actual_iters),
        .wrk_err_code          (wrk_err_code),
        .wrk_comp_meta         (wrk_comp_meta),
        .wrk_ram_address       (wrk_ram_address),
        .wrk_ram_read          (wrk_ram_read),
        .wrk_ram_write         (wrk_ram_write),
        .wrk_ram_byteenable    (wrk_ram_byteenable),
        .wrk_ram_writedata     (wrk_ram_writedata),
        .wrk_ram_waitrequest   (wrk_ram_waitrequest),
        .wrk_ram_readdata      (wrk_ram_readdata),
        .wrk_ram_readdatavalid (wrk_ram_readdatavalid),
        .ch0_amm_read          (ch0_amm_read),
        .ch0_amm_write         (ch0_amm_write),
        .ch0_amm_address       (ch0_amm_address),
        .ch0_amm_burstcount    (ch0_amm_burstcount),
        .ch0_amm_writedata     (ch0_amm_writedata),
        .ch0_amm_byteenable    (ch0_amm_byteenable),
        .ch0_amm_waitrequest   (ch0_amm_waitrequest),
        .ch0_amm_readdata      (ch0_amm_readdata),
        .ch0_amm_readdatavalid (ch0_amm_readdatavalid),
        .ch1_amm_read          (ch1_amm_read),
        .ch1_amm_write         (ch1_amm_write),
        .ch1_amm_address       (ch1_amm_address),
        .ch1_amm_burstcount    (ch1_amm_burstcount),
        .ch1_amm_writedata     (ch1_amm_writedata),
        .ch1_amm_byteenable    (ch1_amm_byteenable),
        .ch1_amm_waitrequest   (ch1_amm_waitrequest),
        .ch1_amm_readdata      (ch1_amm_readdata),
        .ch1_amm_readdatavalid (ch1_amm_readdatavalid),
        .harq_scrub_busy       (harq_scrub_busy),
        .harq_rd_beats         (harq_rd_beats),
        .harq_wr_beats         (harq_wr_beats),
        .harq_ch0_rd_beats     (harq_ch0_rd_beats),
        .harq_ch1_rd_beats     (harq_ch1_rd_beats),
        .harq_ch0_wr_beats     (harq_ch0_wr_beats),
        .harq_ch1_wr_beats     (harq_ch1_wr_beats),
        .harq_fast_path_hits   (harq_fast_path_hits),
        .harq_combine_hits     (harq_combine_hits),
        .harq_isolation_clears (harq_isolation_clears)
    );

    tb_ddr4_emif_model #(.CH_ID(0)) u_ddr4_ch0 (
        .clk               (clk),
        .rst_n             (rst_n),
        .amm_read          (ch0_amm_read),
        .amm_write         (ch0_amm_write),
        .amm_address       (ch0_amm_address),
        .amm_burstcount    (ch0_amm_burstcount),
        .amm_writedata     (ch0_amm_writedata),
        .amm_byteenable    (ch0_amm_byteenable),
        .amm_waitrequest   (ch0_amm_waitrequest),
        .amm_readdata      (ch0_amm_readdata),
        .amm_readdatavalid (ch0_amm_readdatavalid),
        .proto_errors      (ch0_proto_errs)
    );

    tb_ddr4_emif_model #(.CH_ID(1)) u_ddr4_ch1 (
        .clk               (clk),
        .rst_n             (rst_n),
        .amm_read          (ch1_amm_read),
        .amm_write         (ch1_amm_write),
        .amm_address       (ch1_amm_address),
        .amm_burstcount    (ch1_amm_burstcount),
        .amm_writedata     (ch1_amm_writedata),
        .amm_byteenable    (ch1_amm_byteenable),
        .amm_waitrequest   (ch1_amm_waitrequest),
        .amm_readdata      (ch1_amm_readdata),
        .amm_readdatavalid (ch1_amm_readdatavalid),
        .proto_errors      (ch1_proto_errs)
    );

    // =========================================================================
    // 256-bit Dual-Port Staging RAM Model (periodic waitrequest & 2-cycle read latency)
    // =========================================================================
    logic [7:0]   mem [0:STAGING_BYTES-1];
    logic [3:0]   stall_cnt;
    logic         rd_p0_v, rd_p1_v;
    logic [255:0] rd_p0_d, rd_p1_d;

    assign ram_waitrequest = (stall_cnt == 4'd4);

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            stall_cnt         <= 4'd0;
            rd_p0_v           <= 1'b0;
            rd_p1_v           <= 1'b0;
            rd_p0_d           <= 256'd0;
            rd_p1_d           <= 256'd0;
            ram_readdata      <= 256'd0;
            ram_readdatavalid <= 1'b0;
        end else begin
            stall_cnt <= (stall_cnt == 4'd4) ? 4'd0 : (stall_cnt + 4'd1);

            rd_p0_v <= 1'b0;
            if (ram_read && !ram_waitrequest) begin
                int base_addr;
                base_addr = {ram_address[RAM_ADDR_W-1:5], 5'd0};
                rd_p0_v <= 1'b1;
                for (int b = 0; b < 32; b++) begin
                    rd_p0_d[b*8 +: 8] <= mem[base_addr + b];
                end
            end

            rd_p1_v           <= rd_p0_v;
            rd_p1_d           <= rd_p0_d;
            ram_readdatavalid <= rd_p1_v;
            ram_readdata      <= rd_p1_d;

            if (ram_write && !ram_waitrequest) begin
                int base_addr;
                base_addr = {ram_address[RAM_ADDR_W-1:5], 5'd0};
                for (int b = 0; b < 32; b++) begin
                    if (ram_byteenable[b]) begin
                        mem[base_addr + b] <= ram_writedata[b*8 +: 8];
                    end
                end
            end
        end
    end

    // =========================================================================
    // Test Helpers
    // =========================================================================
    int errors = 0;

    task automatic check_eq32(input string name, input logic [31:0] got, input logic [31:0] exp);
        if (got !== exp) begin
            $display("[FAIL] %s: got=0x%08x exp=0x%08x", name, got, exp);
            errors++;
        end
    endtask

    task automatic check_eq64(input string name, input logic [63:0] got, input logic [63:0] exp);
        if (got !== exp) begin
            $display("[FAIL] %s: got=0x%016x exp=0x%016x", name, got, exp);
            errors++;
        end
    endtask

    task automatic csr_wr(input logic [7:0] addr, input logic [31:0] data);
        @(posedge clk);
        csr_address    <= addr;
        csr_write      <= 1'b1;
        csr_read       <= 1'b0;
        csr_byteenable <= 4'hF;
        csr_writedata  <= data;
        @(posedge clk);
        while (csr_waitrequest) @(posedge clk);
        csr_write <= 1'b0;
    endtask

    task automatic csr_rd(input logic [7:0] addr, output logic [31:0] data);
        @(posedge clk);
        csr_address    <= addr;
        csr_read       <= 1'b1;
        csr_write      <= 1'b0;
        csr_byteenable <= 4'hF;
        @(posedge clk);
        while (csr_waitrequest) @(posedge clk);
        csr_read <= 1'b0;
        while (!csr_readdatavalid) @(posedge clk);
        data = csr_readdata;
    endtask

    task automatic mem_wr16(input int off, input logic [15:0] v);
        mem[off + 0] = v[7:0];
        mem[off + 1] = v[15:8];
    endtask

    task automatic mem_wr32(input int off, input logic [31:0] v);
        mem[off + 0] = v[7:0];
        mem[off + 1] = v[15:8];
        mem[off + 2] = v[23:16];
        mem[off + 3] = v[31:24];
    endtask

    task automatic mem_wr64(input int off, input logic [63:0] v);
        mem_wr32(off + 0, v[31:0]);
        mem_wr32(off + 4, v[63:32]);
    endtask

    function automatic logic [15:0] mem_rd16(input int off);
        mem_rd16 = {mem[off + 1], mem[off + 0]};
    endfunction

    function automatic logic [31:0] mem_rd32(input int off);
        mem_rd32 = {mem[off + 3], mem[off + 2], mem[off + 1], mem[off + 0]};
    endfunction

    function automatic logic [63:0] mem_rd64(input int off);
        mem_rd64 = {mem_rd32(off + 4), mem_rd32(off + 0)};
    endfunction

    task automatic write_desc(
        input int          base,
        input logic [31:0] magic,
        input logic [15:0] version,
        input logic [7:0]  op_type,
        input logic [7:0]  flags,
        input logic [63:0] cookie,
        input logic [63:0] src_addr,
        input logic [63:0] dst_addr,
        input logic [31:0] src_len,
        input logic [31:0] dst_len,
        input logic [7:0]  bg,
        input logic [15:0] z,
        input logic [7:0]  rv,
        input logic [31:0] e,
        input logic [31:0] ncb,
        input logic [15:0] n_filler,
        input logic [7:0]  q_m,
        input logic [7:0]  cb_mode,
        input logic [15:0] cb_index,
        input logic [7:0]  crc_req,
        input logic [15:0] iter_limit,
        input logic [7:0]  early_stop,
        input logic [63:0] abs_cb_id,
        input logic [63:0] harq_id
    );
        for (int i = 0; i < 128; i++) mem[base + i] = 8'h00;
        mem_wr32(base + `FEC_DESC_MAGIC_OFFSET,          magic);
        mem_wr16(base + `FEC_DESC_VERSION_OFFSET,        version);
        mem[base + `FEC_DESC_OP_TYPE_OFFSET]           = op_type;
        mem[base + `FEC_DESC_FLAGS_OFFSET]             = flags;
        mem_wr64(base + `FEC_DESC_COOKIE_OFFSET,         cookie);
        mem_wr64(base + `FEC_DESC_SRC_ADDR_OFFSET,       src_addr);
        mem_wr64(base + `FEC_DESC_DST_ADDR_OFFSET,       dst_addr);
        mem_wr32(base + `FEC_DESC_SRC_LENGTH_OFFSET,     src_len);
        mem_wr32(base + `FEC_DESC_DST_LENGTH_OFFSET,     dst_len);
        mem[base + `FEC_DESC_BG_OFFSET]                = bg;
        mem_wr16(base + `FEC_DESC_Z_OFFSET,              z);
        mem[base + `FEC_DESC_RV_OFFSET]                = rv;
        mem_wr32(base + `FEC_DESC_E_OFFSET,              e);
        mem_wr32(base + `FEC_DESC_NCB_OFFSET,            ncb);
        mem_wr16(base + `FEC_DESC_N_FILLER_OFFSET,       n_filler);
        mem[base + `FEC_DESC_QM_OFFSET]                = q_m;
        mem[base + `FEC_DESC_CB_MODE_OFFSET]           = cb_mode;
        mem_wr16(base + `FEC_DESC_CB_INDEX_OFFSET,       cb_index);
        mem[base + `FEC_DESC_CRC_OFFSET]               = crc_req;
        mem_wr16(base + `FEC_DESC_ITER_LIMIT_OFFSET,     iter_limit);
        mem[base + `FEC_DESC_EARLY_STOP_OFFSET]        = early_stop;
        mem_wr64(base + `FEC_DESC_ABSOLUTE_CB_ID_OFFSET, abs_cb_id);
        mem_wr64(base + `FEC_DESC_HARQ_ID_OFFSET,        harq_id);
    endtask

    task automatic write_desc_ext(
        input int          base,
        input logic [31:0] w0,
        input logic [31:0] w1,
        input logic [31:0] w2,
        input logic [31:0] w3,
        input logic [31:0] w4,
        input logic [31:0] w5,
        input logic [31:0] w6,
        input logic [31:0] w7
    );
        mem_wr32(base + 80,  w0);
        mem_wr32(base + 84,  w1);
        mem_wr32(base + 88,  w2);
        mem_wr32(base + 92,  w3);
        mem_wr32(base + 96,  w4);
        mem_wr32(base + 100, w5);
        mem_wr32(base + 104, w6);
        mem_wr32(base + 108, w7);
    endtask

    task automatic check_fp32_close(input string name, input logic [31:0] got_u32, input logic [31:0] exp_u32);
        shortreal got_f, exp_f, diff_f, tol_f;
        got_f  = $bitstoshortreal(got_u32);
        exp_f  = $bitstoshortreal(exp_u32);
        diff_f = (got_f >= exp_f) ? (got_f - exp_f) : (exp_f - got_f);
        tol_f  = ((exp_f >= 0.0) ? exp_f : -exp_f) * 1.0e-3 + 1.0e-5;
        if (diff_f > tol_f) begin
            $display("[FAIL] %s: got=0x%08x (%f) exp=0x%08x (%f)", name, got_u32, got_f, exp_u32, exp_f);
            errors++;
        end
    endtask

    task automatic wait_batch_done(input int max_polls, output logic [31:0] st);
        int p;
        st = 32'd0;
        for (p = 0; p < max_polls; p++) begin
            csr_rd(CSR_STATUS, st);
            if (!st[0] && (st[1] || st[2])) return;
        end
        $display("[FAIL] Timeout waiting for batch done, STATUS=0x%08x", st);
        errors++;
    endtask

    task automatic check_completion(
        input string       tag,
        input int          comp_off,
        input logic [63:0] exp_cookie,
        input logic [7:0]  exp_status,
        input logic [31:0] exp_out_len,
        input logic [15:0] exp_err_code
    );
        check_eq32({tag, ".magic"},      mem_rd32(comp_off + `FEC_COMP_MAGIC_OFFSET), `FEC_DESCRIPTOR_MAGIC);
        check_eq32({tag, ".version"},    {16'd0, mem_rd16(comp_off + `FEC_COMP_VERSION_OFFSET)}, {16'd0, `FEC_PROTOCOL_VERSION});
        check_eq32({tag, ".status"},     {24'd0, mem[comp_off + `FEC_COMP_STATUS_OFFSET]}, {24'd0, exp_status});
        check_eq32({tag, ".resv7"},      {24'd0, mem[comp_off + 7]}, 32'd0);
        check_eq64({tag, ".cookie"},     mem_rd64(comp_off + `FEC_COMP_COOKIE_OFFSET), exp_cookie);
        check_eq32({tag, ".output_len"}, mem_rd32(comp_off + `FEC_COMP_OUTPUT_LENGTH_OFFSET), exp_out_len);
        check_eq32({tag, ".err_code"},   {16'd0, mem_rd16(comp_off + `FEC_COMP_ERROR_CODE_OFFSET)}, {16'd0, exp_err_code});
        for (int b = 57; b < 64; b++) begin
            if (mem[comp_off + b] !== 8'h00) begin
                $display("[FAIL] %s.resv[%0d] = 0x%02x (expected 0)", tag, b, mem[comp_off + b]);
                errors++;
            end
        end
    endtask

    // 11 Golden vectors loaded from tb/vectors/*.hex (generated by software/nr_ldpc.py)
    localparam int NUM_GC = 11;
    logic [7:0]  g_in  [0:NUM_GC-1][0:1087];
    logic [7:0]  g_out [0:NUM_GC-1][0:3199];
    string       g_name[0:NUM_GC-1];
    logic [7:0]  g_bg  [0:NUM_GC-1];
    logic [15:0] g_z   [0:NUM_GC-1];
    logic [7:0]  g_rv  [0:NUM_GC-1];
    logic [7:0]  g_qm  [0:NUM_GC-1];
    logic [15:0] g_fill[0:NUM_GC-1];
    logic [7:0]  g_crc [0:NUM_GC-1];
    int          g_src [0:NUM_GC-1];
    int          g_dst [0:NUM_GC-1];
    int          g_e   [0:NUM_GC-1];
    int          g_ncb [0:NUM_GC-1];

    task automatic load_golden_vectors();
        // 7 raw shortened-encoder cases (RM bypass)
        g_name[0]  = "bg1_z2";                    g_bg[0]  = 8'd1; g_z[0]  = 16'd2;   g_rv[0]  = 8'd0; g_qm[0]  = 8'd1; g_fill[0]  = 16'd0;   g_crc[0]  = 8'd0; g_src[0]  = 6;    g_dst[0]  = 17;   g_e[0]  = 132;   g_ncb[0]  = 132;
        g_name[1]  = "bg2_z2";                    g_bg[1]  = 8'd2; g_z[1]  = 16'd2;   g_rv[1]  = 8'd0; g_qm[1]  = 8'd1; g_fill[1]  = 16'd0;   g_crc[1]  = 8'd0; g_src[1]  = 3;    g_dst[1]  = 13;   g_e[1]  = 100;   g_ncb[1]  = 100;
        g_name[2]  = "bg1_z15";                   g_bg[2]  = 8'd1; g_z[2]  = 16'd15;  g_rv[2]  = 8'd0; g_qm[2]  = 8'd1; g_fill[2]  = 16'd0;   g_crc[2]  = 8'd0; g_src[2]  = 42;   g_dst[2]  = 124;  g_e[2]  = 990;   g_ncb[2]  = 990;
        g_name[3]  = "bg2_z15";                   g_bg[3]  = 8'd2; g_z[3]  = 16'd15;  g_rv[3]  = 8'd0; g_qm[3]  = 8'd1; g_fill[3]  = 16'd0;   g_crc[3]  = 8'd0; g_src[3]  = 19;   g_dst[3]  = 94;   g_e[3]  = 750;   g_ncb[3]  = 750;
        g_name[4]  = "bg1_z352";                  g_bg[4]  = 8'd1; g_z[4]  = 16'd352; g_rv[4]  = 8'd0; g_qm[4]  = 8'd1; g_fill[4]  = 16'd0;   g_crc[4]  = 8'd0; g_src[4]  = 968;  g_dst[4]  = 2904; g_e[4]  = 23232; g_ncb[4]  = 23232;
        g_name[5]  = "bg1_z384";                  g_bg[5]  = 8'd1; g_z[5]  = 16'd384; g_rv[5]  = 8'd0; g_qm[5]  = 8'd1; g_fill[5]  = 16'd0;   g_crc[5]  = 8'd0; g_src[5]  = 1056; g_dst[5]  = 3168; g_e[5]  = 25344; g_ncb[5]  = 25344;
        g_name[6]  = "bg2_z384";                  g_bg[6]  = 8'd2; g_z[6]  = 16'd384; g_rv[6]  = 8'd0; g_qm[6]  = 8'd1; g_fill[6]  = 16'd0;   g_crc[6]  = 8'd0; g_src[6]  = 480;  g_dst[6]  = 2400; g_e[6]  = 19200; g_ncb[6]  = 19200;
        // 4 full-chain 3GPP TS 38.212 cases (CRC-24B + filler + LDPC + RateMatch + Interleave)
        g_name[7]  = "bg1_z384_rv0_qm6_crc";      g_bg[7]  = 8'd1; g_z[7]  = 16'd384; g_rv[7]  = 8'd0; g_qm[7]  = 8'd6; g_fill[7]  = 16'd0;   g_crc[7]  = 8'd1; g_src[7]  = 1053; g_dst[7]  = 3168; g_e[7]  = 25344; g_ncb[7]  = 25344;
        g_name[8]  = "bg1_z384_rv3_qm8_fill_crc"; g_bg[8]  = 8'd1; g_z[8]  = 16'd384; g_rv[8]  = 8'd3; g_qm[8]  = 8'd8; g_fill[8]  = 16'd100; g_crc[8]  = 8'd1; g_src[8]  = 1041; g_dst[8]  = 3168; g_e[8]  = 25344; g_ncb[8]  = 25344;
        g_name[9]  = "bg1_z352_rv2_qm6_fill_crc"; g_bg[9]  = 8'd1; g_z[9]  = 16'd352; g_rv[9]  = 8'd2; g_qm[9]  = 8'd6; g_fill[9]  = 16'd120; g_crc[9]  = 8'd1; g_src[9]  = 950;  g_dst[9]  = 2250; g_e[9]  = 18000; g_ncb[9]  = 23232;
        g_name[10] = "bg2_z384_rv1_qm4_fill_crc"; g_bg[10] = 8'd2; g_z[10] = 16'd384; g_rv[10] = 8'd1; g_qm[10] = 8'd4; g_fill[10] = 16'd80;  g_crc[10] = 8'd1; g_src[10] = 467;  g_dst[10] = 2400; g_e[10] = 19200; g_ncb[10] = 19200;

        $readmemh("../tb/vectors/bg1_z2_in.hex",                    g_in[0],  0, 5);
        $readmemh("../tb/vectors/bg1_z2_out.hex",                   g_out[0], 0, 16);
        $readmemh("../tb/vectors/bg2_z2_in.hex",                    g_in[1],  0, 2);
        $readmemh("../tb/vectors/bg2_z2_out.hex",                   g_out[1], 0, 12);
        $readmemh("../tb/vectors/bg1_z15_in.hex",                   g_in[2],  0, 41);
        $readmemh("../tb/vectors/bg1_z15_out.hex",                  g_out[2], 0, 123);
        $readmemh("../tb/vectors/bg2_z15_in.hex",                   g_in[3],  0, 18);
        $readmemh("../tb/vectors/bg2_z15_out.hex",                  g_out[3], 0, 93);
        $readmemh("../tb/vectors/bg1_z352_in.hex",                  g_in[4],  0, 967);
        $readmemh("../tb/vectors/bg1_z352_out.hex",                 g_out[4], 0, 2903);
        $readmemh("../tb/vectors/bg1_z384_in.hex",                  g_in[5],  0, 1055);
        $readmemh("../tb/vectors/bg1_z384_out.hex",                 g_out[5], 0, 3167);
        $readmemh("../tb/vectors/bg2_z384_in.hex",                  g_in[6],  0, 479);
        $readmemh("../tb/vectors/bg2_z384_out.hex",                 g_out[6], 0, 2399);
        $readmemh("../tb/vectors/bg1_z384_rv0_qm6_crc_in.hex",      g_in[7],  0, 1052);
        $readmemh("../tb/vectors/bg1_z384_rv0_qm6_crc_out.hex",     g_out[7], 0, 3167);
        $readmemh("../tb/vectors/bg1_z384_rv3_qm8_fill_crc_in.hex", g_in[8],  0, 1040);
        $readmemh("../tb/vectors/bg1_z384_rv3_qm8_fill_crc_out.hex",g_out[8], 0, 3167);
        $readmemh("../tb/vectors/bg1_z352_rv2_qm6_fill_crc_in.hex", g_in[9],  0, 949);
        $readmemh("../tb/vectors/bg1_z352_rv2_qm6_fill_crc_out.hex",g_out[9], 0, 2249);
        $readmemh("../tb/vectors/bg2_z384_rv1_qm4_fill_crc_in.hex", g_in[10], 0, 466);
        $readmemh("../tb/vectors/bg2_z384_rv1_qm4_fill_crc_out.hex",g_out[10],0, 2399);
    endtask

    // 5 AWGN Decode Golden vectors loaded from tb/vectors/*.hex (generated by software/bler_sim.py)
    localparam int NUM_DC = 5;
    logic [7:0]  d_in     [0:NUM_DC-1][0:25343];
    logic [7:0]  d_out    [0:NUM_DC-1][0:1087];
    string       d_name   [0:NUM_DC-1];
    logic [7:0]  d_bg     [0:NUM_DC-1];
    logic [15:0] d_z      [0:NUM_DC-1];
    logic [7:0]  d_rv     [0:NUM_DC-1];
    logic [7:0]  d_qm     [0:NUM_DC-1];
    logic [15:0] d_fill   [0:NUM_DC-1];
    logic [7:0]  d_crc    [0:NUM_DC-1];
    int          d_src    [0:NUM_DC-1];
    int          d_dst    [0:NUM_DC-1];
    int          d_e      [0:NUM_DC-1];
    int          d_ncb    [0:NUM_DC-1];
    logic [15:0] d_iterl  [0:NUM_DC-1];
    logic [7:0]  d_estop  [0:NUM_DC-1];
    logic [7:0]  d_estat  [0:NUM_DC-1];
    int          d_eolen  [0:NUM_DC-1];
    logic [7:0]  d_ecrc   [0:NUM_DC-1];
    logic [15:0] d_eiter  [0:NUM_DC-1];
    int          d_soff   [0:NUM_DC-1];
    int          d_doff   [0:NUM_DC-1];

    task automatic load_dec_golden_vectors();
        d_name[0] = "dec_bg1_z64_r050_crc";   d_bg[0] = 8'd1; d_z[0] = 16'd64;  d_rv[0] = 8'd0; d_qm[0] = 8'd2; d_fill[0] = 16'd0;  d_crc[0] = `FEC_CRC_CHECK_24B; d_src[0] = 2816;  d_dst[0] = 176;  d_e[0] = 2816;  d_ncb[0] = 4224;  d_iterl[0] = 16'd12; d_estop[0] = 8'd1; d_estat[0] = `FEC_STATUS_OK;            d_eolen[0] = 176;  d_ecrc[0] = 8'd1; d_eiter[0] = 16'd5;
        d_name[1] = "dec_bg1_z384_r067_crc";  d_bg[1] = 8'd1; d_z[1] = 16'd384; d_rv[1] = 8'd0; d_qm[1] = 8'd4; d_fill[1] = 16'd0;  d_crc[1] = `FEC_CRC_CHECK_24B; d_src[1] = 12672; d_dst[1] = 1056; d_e[1] = 12672; d_ncb[1] = 25344; d_iterl[1] = 16'd12; d_estop[1] = 8'd1; d_estat[1] = `FEC_STATUS_OK;            d_eolen[1] = 1056; d_ecrc[1] = 8'd1; d_eiter[1] = 16'd7;
        d_name[2] = "dec_bg1_z384_r033_full"; d_bg[2] = 8'd1; d_z[2] = 16'd384; d_rv[2] = 8'd0; d_qm[2] = 8'd2; d_fill[2] = 16'd0;  d_crc[2] = `FEC_CRC_NONE;      d_src[2] = 25344; d_dst[2] = 1056; d_e[2] = 25344; d_ncb[2] = 25344; d_iterl[2] = 16'd12; d_estop[2] = 8'd1; d_estat[2] = `FEC_STATUS_OK;            d_eolen[2] = 1056; d_ecrc[2] = 8'd0; d_eiter[2] = 16'd9;
        d_name[3] = "dec_bg2_z384_r020_crc";  d_bg[3] = 8'd2; d_z[3] = 16'd384; d_rv[3] = 8'd0; d_qm[3] = 8'd2; d_fill[3] = 16'd64; d_crc[3] = `FEC_CRC_DROP_24B;  d_src[3] = 19200; d_dst[3] = 469;  d_e[3] = 19200; d_ncb[3] = 19200; d_iterl[3] = 16'd12; d_estop[3] = 8'd1; d_estat[3] = `FEC_STATUS_OK;            d_eolen[3] = 469;  d_ecrc[3] = 8'd1; d_eiter[3] = 16'd8;
        d_name[4] = "dec_bg1_z64_fail";       d_bg[4] = 8'd1; d_z[4] = 16'd64;  d_rv[4] = 8'd0; d_qm[4] = 8'd2; d_fill[4] = 16'd0;  d_crc[4] = `FEC_CRC_CHECK_24B; d_src[4] = 2816;  d_dst[4] = 176;  d_e[4] = 2816;  d_ncb[4] = 4224;  d_iterl[4] = 16'd6;  d_estop[4] = 8'd1; d_estat[4] = `FEC_STATUS_DECODE_FAILED; d_eolen[4] = 0;    d_ecrc[4] = 8'd2; d_eiter[4] = 16'd6;

        // 64B-aligned non-overlapping offsets inside 128 KiB staging RAM
        d_soff[0] = 32'h01000; d_doff[0] = 32'h12000;
        d_soff[1] = 32'h01C00; d_doff[1] = 32'h12200;
        d_soff[2] = 32'h04E00; d_doff[2] = 32'h12700;
        d_soff[3] = 32'h0B200; d_doff[3] = 32'h12C00;
        d_soff[4] = 32'h0FE00; d_doff[4] = 32'h12F00;

        $readmemh("../tb/vectors/dec_bg1_z64_r050_crc_in.hex",   d_in[0],  0, 2815);
        $readmemh("../tb/vectors/dec_bg1_z64_r050_crc_out.hex",  d_out[0], 0, 175);
        $readmemh("../tb/vectors/dec_bg1_z384_r067_crc_in.hex",  d_in[1],  0, 12671);
        $readmemh("../tb/vectors/dec_bg1_z384_r067_crc_out.hex", d_out[1], 0, 1055);
        $readmemh("../tb/vectors/dec_bg1_z384_r033_full_in.hex", d_in[2],  0, 25343);
        $readmemh("../tb/vectors/dec_bg1_z384_r033_full_out.hex",d_out[2], 0, 1055);
        $readmemh("../tb/vectors/dec_bg2_z384_r020_crc_in.hex",  d_in[3],  0, 19199);
        $readmemh("../tb/vectors/dec_bg2_z384_r020_crc_out.hex", d_out[3], 0, 468);
        $readmemh("../tb/vectors/dec_bg1_z64_fail_in.hex",       d_in[4],  0, 2815);
        $readmemh("../tb/vectors/dec_bg1_z64_fail_out.hex",      d_out[4], 0, 175);
    endtask

    // AWGN HARQ IR RV0(FAIL)->DDR4->RV2(PASS) golden vector (BG1 Z=64, E=2816, Ncb=4224, CRC-24B CHECK)
    logic [7:0] h_rv0 [0:2815];
    logic [7:0] h_rv2 [0:2815];
    logic [7:0] h_out [0:175];

    task automatic load_harq_golden_vectors();
        $readmemh("../tb/vectors/harq_bg1_z64_ir_rv0.hex", h_rv0, 0, 2815);
        $readmemh("../tb/vectors/harq_bg1_z64_ir_rv2.hex", h_rv2, 0, 2815);
        $readmemh("../tb/vectors/harq_bg1_z64_ir_out.hex", h_out, 0, 175);
    endtask

    // Phase 5 (5A + 5B) Golden Vectors
    logic [7:0] p5_em6_in   [0:P5_EM6_SRC_LEN-1];
    logic [7:0] p5_em6_out  [0:P5_EM6_DST_LEN-1];
    logic [7:0] p5_em8_in   [0:P5_EM8_SRC_LEN-1];
    logic [7:0] p5_em8_out  [0:P5_EM8_DST_LEN-1];
    logic [7:0] p5_prec_in  [0:P5_PREC_SRC_LEN-1];
    logic [7:0] p5_prec_out [0:P5_PREC_DST_LEN-1];
    logic [7:0] p5_byp_in   [0:P5_BYP_SRC_LEN-1];
    logic [7:0] p5_byp_out  [0:P5_BYP_DST_LEN-1];
    logic [7:0] p5_eq12_in  [0:P5_EQ12_SRC_LEN-1];
    logic [7:0] p5_eq12_out [0:P5_EQ12_DST_LEN-1];
    logic [7:0] p5_eq24_in  [0:P5_EQ24_SRC_LEN-1];
    logic [7:0] p5_eq24_out [0:P5_EQ24_DST_LEN-1];
    logic [7:0] p5_dmrs_in  [0:P5_DMRS_SRC_LEN-1];
    logic [7:0] p5_dmrs_out [0:P5_DMRS_DST_LEN-1];

    task automatic load_phase5_golden_vectors();
        $readmemh("../tb/vectors/p5_enc_mod_qm6_in.hex",  p5_em6_in,   0, P5_EM6_SRC_LEN-1);
        $readmemh("../tb/vectors/p5_enc_mod_qm6_out.hex", p5_em6_out,  0, P5_EM6_DST_LEN-1);
        $readmemh("../tb/vectors/p5_enc_mod_qm8_in.hex",  p5_em8_in,   0, P5_EM8_SRC_LEN-1);
        $readmemh("../tb/vectors/p5_enc_mod_qm8_out.hex", p5_em8_out,  0, P5_EM8_DST_LEN-1);
        $readmemh("../tb/vectors/p5_precode_in.hex",      p5_prec_in,  0, P5_PREC_SRC_LEN-1);
        $readmemh("../tb/vectors/p5_precode_out.hex",     p5_prec_out, 0, P5_PREC_DST_LEN-1);
        $readmemh("../tb/vectors/p5_bypass_eq_in.hex",    p5_byp_in,   0, P5_BYP_SRC_LEN-1);
        $readmemh("../tb/vectors/p5_bypass_eq_out.hex",   p5_byp_out,  0, P5_BYP_DST_LEN-1);
        $readmemh("../tb/vectors/p5_eq12_in.hex",         p5_eq12_in,  0, P5_EQ12_SRC_LEN-1);
        $readmemh("../tb/vectors/p5_eq12_out.hex",        p5_eq12_out, 0, P5_EQ12_DST_LEN-1);
        $readmemh("../tb/vectors/p5_eq24_in.hex",         p5_eq24_in,  0, P5_EQ24_SRC_LEN-1);
        $readmemh("../tb/vectors/p5_eq24_out.hex",        p5_eq24_out, 0, P5_EQ24_DST_LEN-1);
        $readmemh("../tb/vectors/p5_dmrs_in.hex",         p5_dmrs_in,  0, P5_DMRS_SRC_LEN-1);
        $readmemh("../tb/vectors/p5_dmrs_out.hex",        p5_dmrs_out, 0, P5_DMRS_DST_LEN-1);
    endtask

    // =========================================================================
    // Main Test Sequence
    // =========================================================================
    logic [31:0] rdata, status_v, cycles_v, cyc_1x, cyc_4x, hstat_v, ch0_b, ch1_b;
    int i, c, mis, s_off, d_off;

    initial begin
        csr_address    = 8'd0;
        csr_read       = 1'b0;
        csr_write      = 1'b0;
        csr_byteenable = 4'hF;
        csr_writedata  = 32'd0;

        for (i = 0; i < STAGING_BYTES; i++) mem[i] = 8'h00;
        load_golden_vectors();
        load_dec_golden_vectors();
        load_harq_golden_vectors();
        load_phase5_golden_vectors();

        rst_n = 1'b0;
        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // ---------------------------------------------------------------------
        // 0. Reset CSR & HARQ_DDR4_STATUS Checks (wait for 2048-cycle reset scrub)
        // ---------------------------------------------------------------------
        csr_rd(CSR_MAGIC, rdata);         check_eq32("MAGIC", rdata, 32'h4131_3046);
        csr_rd(CSR_ABI_VER, rdata);       check_eq32("ABI_VER", rdata, 32'd1);
        csr_rd(CSR_STAGING_BYTES, rdata); check_eq32("STAGING_BYTES", rdata, STAGING_BYTES);
        csr_rd(CSR_CAPABILITIES, rdata);  check_eq32("CAPABILITIES", rdata, {16'd256, 6'd18, 1'b1, 1'b1, 4'b1111, 4'd1});
        csr_rd(CSR_CTRL, rdata);          check_eq32("CTRL_DEFAULT", rdata, 32'h0000_0000);
        csr_rd(CSR_STATUS, rdata);        check_eq32("STATUS_INIT", rdata, 32'd0);

        // Wait for harq_ddr4_mgr power-on validity bitmap scrub (~2,048 cycles)
        for (i = 0; i < 4000; i++) begin
            csr_rd(CSR_HARQ_STATUS, hstat_v);
            if (hstat_v[4]) break;
        end
        check_eq32("HARQ_STATUS_INIT", hstat_v, {16'd0, 8'(NUM_DEC_CORES), 8'b0011_0101});
        $display("[INFO] Reset CSR & HARQ_DDR4_STATUS checks complete (NUM_DEC_CORES=%0d, DDR4 TOP+BOT cal_ok, scrub_done).", NUM_DEC_CORES);

        // ---------------------------------------------------------------------
        // 1. Loopback Mode (CTRL[2]=1): Mixed 6-Descriptor Batch
        // ---------------------------------------------------------------------
        for (i = 32'hA000; i < 32'hB000; i++) mem[i] = 8'hCC;
        for (i = 0; i < 44; i++)  mem[32'h2000 + i] = 8'((i * 7 + 13) & 8'hFF);
        for (i = 0; i < 120; i++) mem[32'h2100 + i] = 8'((8'hA0 ^ i) & 8'hFF);

        write_desc(32'h0000, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_ENCODE, 8'h00, 64'h1111_0000_0000_0001,
            64'h0000_2000, 64'h0000_A000, 32'd44, 32'd66,
            8'd1, 16'd16, 8'd0, 32'd528, 32'd1056, 16'd0, 8'd4,
            `FEC_CB_MODE_CB, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd1, 64'd10);
        write_desc(32'h0080, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, `FEC_FLAG_HARQ_COMBINE_IN, 64'h2222_0000_0000_0002,
            64'h0000_2100, 64'h0000_A100, 32'd120, 32'd10,
            8'd2, 16'd8, 8'd2, 32'd120, 32'd416, 16'd0, 8'd6,
            `FEC_CB_MODE_CB, 16'd1, `FEC_CRC_CHECK_24B, 16'd8, 8'd1, 64'd2, 64'd20);
        write_desc(32'h0100, 32'hDEAD_BEEF, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_ENCODE, 8'h00, 64'h3333_0000_0000_0003,
            64'h0000_2000, 64'h0000_A200, 32'd44, 32'd66,
            8'd1, 16'd16, 8'd0, 32'd528, 32'd1056, 16'd0, 8'd4,
            `FEC_CB_MODE_CB, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd3, 64'd30);
        write_desc(32'h0180, `FEC_DESCRIPTOR_MAGIC, 16'd2,
            `FEC_OP_LDPC_ENCODE, 8'h00, 64'h4444_0000_0000_0004,
            64'h0000_2000, 64'h0000_A300, 32'd44, 32'd66,
            8'd1, 16'd16, 8'd0, 32'd528, 32'd1056, 16'd0, 8'd4,
            `FEC_CB_MODE_CB, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd4, 64'd40);
        write_desc(32'h0200, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_ENCODE, 8'h00, 64'h5555_0000_0000_0005,
            64'h0000_2000, 64'h0000_A400, 32'd44, 32'd66,
            8'd1, 16'd16, 8'd0, 32'd528, 32'd1056, 16'd0, 8'd4,
            `FEC_CB_MODE_CB, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd5, 64'd50);
        mem[32'h0200 + 55] = 8'hAA;
        write_desc(32'h0280, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, 8'h00, 64'h6666_0000_0000_0006,
            64'h0000_2100, 64'h0000_A500, 32'd120, 32'd10,
            8'd2, 16'd8, 8'd0, 32'd120, 32'd416, 16'd0, 8'd6,
            `FEC_CB_MODE_TB, 16'd0, `FEC_CRC_NONE, 16'd8, 8'd0, 64'd6, 64'd60);

        csr_wr(CSR_DESC_BASE_OFF, 32'h0000_0000);
        csr_wr(CSR_COMP_BASE_OFF, 32'h0000_1000);
        csr_wr(CSR_BATCH_COUNT,   32'd6);
        csr_wr(CSR_CTRL,          32'h0000_0005); // LOOPBACK_MODE=1 | START_BATCH

        wait_batch_done(2000, status_v);
        check_eq32("LOOPBACK_STATUS", status_v & 32'h7, 32'h6);
        check_completion("J0_ENC", 32'h1000 + 0*64, 64'h1111_0000_0000_0001, `FEC_STATUS_OK,      32'd66, 16'h0000);
        check_completion("J1_DEC", 32'h1000 + 1*64, 64'h2222_0000_0000_0002, `FEC_STATUS_OK,      32'd10, 16'h0000);
        check_completion("J2_MAG", 32'h1000 + 2*64, 64'h3333_0000_0000_0003, `FEC_STATUS_INVALID, 32'd0,  16'h0010);
        check_completion("J3_VER", 32'h1000 + 3*64, 64'h4444_0000_0000_0004, `FEC_STATUS_INVALID, 32'd0,  16'h0011);
        check_completion("J4_RSV", 32'h1000 + 4*64, 64'h5555_0000_0000_0005, `FEC_STATUS_INVALID, 32'd0,  16'h0012);
        check_completion("J5_TBM", 32'h1000 + 5*64, 64'h6666_0000_0000_0006, `FEC_STATUS_INVALID, 32'd0,  16'h0014);
        for (i = 0; i < 44; i++)  if (mem[32'hA000 + i] !== mem[32'h2000 + i]) errors++;
        for (i = 44; i < 66; i++) if (mem[32'hA000 + i] !== 8'h00) errors++;
        for (i = 66; i < 96; i++) if (mem[32'hA000 + i] !== 8'hCC) errors++;
        csr_rd(CSR_LAST_CYCLES, cycles_v);
        $display("[INFO] Test 1 (loopback mixed 6-job batch) completed in %0d cycles.", cycles_v);

        // ---------------------------------------------------------------------
        // 2. Real 3GPP TS 38.212 11-CB Golden Batch (7 Raw Bypass + 4 Full Chain)
        // ---------------------------------------------------------------------
        // Staging RAM map (total < 64 KiB):
        //   0x00000 : 11 x 128B descriptors
        //   0x00800 : 11 x  64B completions
        //   0x01000 + c*0x0500 : input payloads (1280B stride, 64B aligned)
        //   0x05000 + c*0x0D00 : output buffers (3328B stride, 64B aligned, pre-filled 0xCC)
        for (c = 0; c < NUM_GC; c++) begin
            s_off = 32'h01000 + c * 32'h0500;
            d_off = 32'h05000 + c * 32'h0D00;
            for (i = 0; i < 32'h0500; i++) mem[s_off + i] = 8'h00;
            for (i = 0; i < g_src[c]; i++) mem[s_off + i] = g_in[c][i];
            for (i = 0; i < 32'h0D00; i++) mem[d_off + i] = 8'hCC;

            write_desc(32'h0000 + c * 128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
                `FEC_OP_LDPC_ENCODE, 8'h00, 64'h3821_2000_0000_0000 + c,
                64'(s_off), 64'(d_off), 32'(g_src[c]), 32'(g_dst[c]),
                g_bg[c], g_z[c], g_rv[c], 32'(g_e[c]), 32'(g_ncb[c]), g_fill[c], g_qm[c],
                `FEC_CB_MODE_CB, 16'(c), g_crc[c], 16'd0, 8'd0, 64'(c), 64'd1);
        end

        csr_wr(CSR_DESC_BASE_OFF, 32'h0000_0000);
        csr_wr(CSR_COMP_BASE_OFF, 32'h0000_0800);
        csr_wr(CSR_BATCH_COUNT,   32'(NUM_GC));
        csr_wr(CSR_CTRL,          32'h0000_0001); // LOOPBACK_MODE=0 | START_BATCH

        wait_batch_done(60000, status_v);
        check_eq32("LDPC11_STATUS", status_v & 32'h7, 32'h2); // DONE=1, ERR=0, BUSY=0
        csr_rd(CSR_ERR_CODE, rdata);      check_eq32("LDPC11_ERR_CODE", rdata, 32'd0);
        csr_rd(CSR_COMPLETED_CNT, rdata); check_eq32("LDPC11_COMPLETED", rdata, 32'(NUM_GC));
        csr_rd(CSR_LAST_CYCLES, cycles_v);
        $display("[INFO] Test 2 (real 3GPP 38.212 11-CB golden batch: 7 raw + 4 full-chain) completed in %0d cycles.", cycles_v);

        for (c = 0; c < NUM_GC; c++) begin
            d_off = 32'h05000 + c * 32'h0D00;
            check_completion(g_name[c], 32'h0800 + c * 64,
                             64'h3821_2000_0000_0000 + c, `FEC_STATUS_OK, 32'(g_dst[c]), 16'h0000);
            mis = 0;
            for (i = 0; i < g_dst[c]; i++) begin
                if (mem[d_off + i] !== g_out[c][i]) begin
                    if (mis < 4)
                        $display("[FAIL] %s byte %0d: got=0x%02x exp=0x%02x",
                                 g_name[c], i, mem[d_off + i], g_out[c][i]);
                    mis++;
                end
            end
            for (i = g_dst[c]; i < g_dst[c] + 32; i++) begin
                if (mem[d_off + i] !== 8'hCC) begin
                    if (mis < 4)
                        $display("[FAIL] %s guard byte %0d clobbered: got=0x%02x",
                                 g_name[c], i, mem[d_off + i]);
                    mis++;
                end
            end
            if (mis == 0) begin
                $display("[PASS] Golden %-27s (BG%0d Z=%3d RV=%0d qm=%0d fill=%3d crc=%0d, %4dB -> %4dB): 100%% bit-exact!",
                         g_name[c], g_bg[c], g_z[c], g_rv[c], g_qm[c], g_fill[c], g_crc[c], g_src[c], g_dst[c]);
            end else begin
                $display("[FAIL] Golden %s had %0d byte mismatches!", g_name[c], mis);
                errors += mis;
            end
        end

        // ---------------------------------------------------------------------
        // 3. Real 3GPP TS 38.212 5-CB AWGN Decode Golden Batch (8/10/8 NMS 0.75)
        // ---------------------------------------------------------------------
        for (c = 0; c < NUM_DC; c++) begin
            s_off = d_soff[c];
            d_off = d_doff[c];
            for (i = 0; i < d_src[c] + 32; i++) mem[s_off + i] = 8'h00;
            for (i = 0; i < d_src[c]; i++)      mem[s_off + i] = d_in[c][i];
            for (i = 0; i < d_dst[c] + 64; i++) mem[d_off + i] = 8'hCC;

            write_desc(32'h0000 + c * 128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
                `FEC_OP_LDPC_DECODE, 8'h00, 64'hDEC0_0000_0000_0000 + c,
                64'(s_off), 64'(d_off), 32'(d_src[c]), 32'(d_dst[c]),
                d_bg[c], d_z[c], d_rv[c], 32'(d_e[c]), 32'(d_ncb[c]), d_fill[c], d_qm[c],
                `FEC_CB_MODE_CB, 16'(c), d_crc[c], d_iterl[c], d_estop[c], 64'(c), 64'd2);
        end

        csr_wr(CSR_DESC_BASE_OFF, 32'h0000_0000);
        csr_wr(CSR_COMP_BASE_OFF, 32'h0000_0800);
        csr_wr(CSR_BATCH_COUNT,   32'(NUM_DC));
        csr_wr(CSR_CTRL,          32'h0000_0001);

        wait_batch_done(250000, status_v);
        // Note: DECODE_FAILED is a normal per-CB result (NOT sticky STATUS.ERR!)
        check_eq32("DEC5_STATUS",    status_v & 32'h7, 32'h2);
        csr_rd(CSR_ERR_CODE, rdata);      check_eq32("DEC5_ERR_CODE", rdata, 32'd0);
        csr_rd(CSR_COMPLETED_CNT, rdata); check_eq32("DEC5_COMPLETED", rdata, 32'(NUM_DC));
        csr_rd(CSR_LAST_CYCLES, cycles_v);
        $display("[INFO] Test 3 (real 3GPP 38.212 5-CB AWGN decode golden batch) completed in %0d cycles.", cycles_v);

        for (c = 0; c < NUM_DC; c++) begin
            d_off = d_doff[c];
            check_completion(d_name[c], 32'h0800 + c * 64,
                             64'hDEC0_0000_0000_0000 + c, d_estat[c], 32'(d_eolen[c]), 16'h0000);
            check_eq32({d_name[c], ".crc_res"},
                       {24'd0, mem[32'h0800 + c * 64 + `FEC_COMP_CRC_RESULT_OFFSET]},
                       {24'd0, d_ecrc[c]});
            check_eq32({d_name[c], ".actual_iters"},
                       {16'd0, mem_rd16(32'h0800 + c * 64 + `FEC_COMP_ITERATIONS_OFFSET)},
                       {16'd0, d_eiter[c]});
            mis = 0;
            if (d_estat[c] == `FEC_STATUS_OK) begin
                for (i = 0; i < d_dst[c]; i++) begin
                    if (mem[d_off + i] !== d_out[c][i]) begin
                        if (mis < 4)
                            $display("[FAIL] %s byte %0d: got=0x%02x exp=0x%02x",
                                     d_name[c], i, mem[d_off + i], d_out[c][i]);
                        mis++;
                    end
                end
                for (i = d_dst[c]; i < d_dst[c] + 32; i++) begin
                    if (mem[d_off + i] !== 8'hCC) begin
                        if (mis < 4)
                            $display("[FAIL] %s guard byte %0d clobbered: got=0x%02x",
                                     d_name[c], i, mem[d_off + i]);
                        mis++;
                    end
                end
            end else begin
                // Non-converged frame must leave entire destination buffer untouched
                for (i = 0; i < d_dst[c] + 32; i++) begin
                    if (mem[d_off + i] !== 8'hCC) begin
                        if (mis < 4)
                            $display("[FAIL] %s dst byte %0d touched on DECODE_FAILED: got=0x%02x",
                                     d_name[c], i, mem[d_off + i]);
                        mis++;
                    end
                end
            end
            if (mis == 0) begin
                $display("[PASS] Decode %-23s (BG%0d Z=%3d qm=%0d fill=%2d crc=%0d, %5dB -> %4dB): status=%0d iters=%0d/%0d crc_res=%0d bit-exact!",
                         d_name[c], d_bg[c], d_z[c], d_qm[c], d_fill[c], d_crc[c], d_src[c], d_eolen[c],
                         d_estat[c], d_eiter[c], d_iterl[c], d_ecrc[c]);
            end else begin
                $display("[FAIL] Decode %s had %0d byte mismatches!", d_name[c], mis);
                errors += mis;
            end
        end

        // ---------------------------------------------------------------------
        // 3B. 4x Parallel Decode Speedup Verification (1x vs 4x dec_bg1_z384_r067_crc)
        // ---------------------------------------------------------------------
        // Pack 4 copies of dec_bg1_z384_r067_crc (12672 B -> 1056 B each) inside 128 KiB
        for (c = 0; c < 4; c++) begin
            s_off = 32'h01000 + c * 32'h3200; // 12800 B stride
            d_off = 32'h0F000 + c * 32'h0500; // 1280 B stride
            for (i = 0; i < d_src[1]; i++)      mem[s_off + i] = d_in[1][i];
            for (i = 0; i < d_dst[1] + 64; i++) mem[d_off + i] = 8'hCC;
            write_desc(32'h0000 + c * 128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
                `FEC_OP_LDPC_DECODE, 8'h00, 64'h4DEC_0000_0000_0000 + c,
                64'(s_off), 64'(d_off), 32'(d_src[1]), 32'(d_dst[1]),
                d_bg[1], d_z[1], d_rv[1], 32'(d_e[1]), 32'(d_ncb[1]), d_fill[1], d_qm[1],
                `FEC_CB_MODE_CB, 16'(c), d_crc[1], d_iterl[1], d_estop[1], 64'(100 + c), 64'd3);
        end
        // Run 1x first to measure single-core baseline cycles
        csr_wr(CSR_DESC_BASE_OFF, 32'h0000_0000);
        csr_wr(CSR_COMP_BASE_OFF, 32'h0000_0800);
        csr_wr(CSR_BATCH_COUNT,   32'd1);
        csr_wr(CSR_CTRL,          32'h0000_0001);
        wait_batch_done(100000, status_v);
        check_eq32("DEC_1X_STATUS", status_v & 32'h7, 32'h2);
        csr_rd(CSR_LAST_CYCLES, cyc_1x);

        // Re-fill dst with 0xCC and run all 4x in parallel!
        for (c = 0; c < 4; c++) begin
            d_off = 32'h0F000 + c * 32'h0500;
            for (i = 0; i < d_dst[1] + 64; i++) mem[d_off + i] = 8'hCC;
        end
        csr_wr(CSR_BATCH_COUNT, 32'd4);
        csr_wr(CSR_CTRL,        32'h0000_0001);
        wait_batch_done(150000, status_v);
        check_eq32("DEC_4X_STATUS", status_v & 32'h7, 32'h2);
        csr_rd(CSR_LAST_CYCLES, cyc_4x);
        for (c = 0; c < 4; c++) begin
            d_off = 32'h0F000 + c * 32'h0500;
            check_completion("DEC_4X", 32'h0800 + c * 64,
                             64'h4DEC_0000_0000_0000 + c, `FEC_STATUS_OK, 32'(d_dst[1]), 16'h0000);
            for (i = 0; i < d_dst[1]; i++) begin
                if (mem[d_off + i] !== d_out[1][i]) errors++;
            end
        end
        if (cyc_4x >= (cyc_1x * 2)) begin
            $display("[FAIL] Expected 4x parallel decode speedup (cyc_1x=%0d, cyc_4x=%0d)!", cyc_1x, cyc_4x);
            errors++;
        end
        $display("[PASS] Test 3B (4x Parallel BG1 Z=384 R=0.67 Decode): 1x=%0d cyc, 4x=%0d cyc -> %.2fx speedup, 4/4 bit-exact!",
                 cyc_1x, cyc_4x, (4.0 * cyc_1x) / cyc_4x);

        // ---------------------------------------------------------------------
        // 3C. End-to-End Dual-Channel DDR4 HARQ IR Recovery (ch0 TOP even=42 & ch1 BOT odd=43)
        // ---------------------------------------------------------------------
        // Stage RV0 at 0x01000, RV2 at 0x02000; dst buffers at 0x12000..0x12600
        for (i = 0; i < 2816; i++) begin
            mem[32'h01000 + i] = h_rv0[i];
            mem[32'h02000 + i] = h_rv2[i];
        end
        for (i = 0; i < 32'h0800; i++) mem[32'h12000 + i] = 8'hCC;

        // Batch A: Parallel RV0 on BOTH cb_id=42 (TOP ch0) and cb_id=43 (BOT ch1) -> BOTH FAIL & store in DDR4!
        write_desc(32'h0000, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, `FEC_FLAG_HARQ_COMBINE_IN, 64'h4A20_0000_0000_0042,
            64'h0000_1000, 64'h0001_2000, 32'd2816, 32'd176,
            8'd1, 16'd64, 8'd0, 32'd2816, 32'd4224, 16'd0, 8'd2,
            `FEC_CB_MODE_CB, 16'd0, `FEC_CRC_CHECK_24B, 16'd10, 8'd1, 64'd42, 64'h005A);
        write_desc(32'h0080, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, `FEC_FLAG_HARQ_COMBINE_IN, 64'h4A20_0000_0000_0043,
            64'h0000_1000, 64'h0001_2200, 32'd2816, 32'd176,
            8'd1, 16'd64, 8'd0, 32'd2816, 32'd4224, 16'd0, 8'd2,
            `FEC_CB_MODE_CB, 16'd1, `FEC_CRC_CHECK_24B, 16'd10, 8'd1, 64'd43, 64'h005A);

        csr_wr(CSR_DESC_BASE_OFF, 32'h0000_0000);
        csr_wr(CSR_COMP_BASE_OFF, 32'h0000_0800);
        csr_wr(CSR_BATCH_COUNT,   32'd2);
        csr_wr(CSR_CTRL,          32'h0000_0001);
        wait_batch_done(100000, status_v);
        check_eq32("HARQ_RV0_STATUS", status_v & 32'h7, 32'h2);
        check_completion("HARQ_CH0_RV0", 32'h0800 + 0*64, 64'h4A20_0000_0000_0042, `FEC_STATUS_DECODE_FAILED, 32'd0, 16'h0000);
        check_completion("HARQ_CH1_RV0", 32'h0800 + 1*64, 64'h4A20_0000_0000_0043, `FEC_STATUS_DECODE_FAILED, 32'd0, 16'h0000);
        csr_rd(CSR_HARQ_FAST_HITS, rdata); check_eq32("HARQ_RV0_FAST_HITS", rdata, 32'd2);
        csr_rd(CSR_HARQ_CH0_BEATS, ch0_b); // [15:0]=rd, [31:16]=wr
        csr_rd(CSR_HARQ_CH1_BEATS, ch1_b);
        if (ch0_b[15:0] != 16'd0 || ch0_b[31:16] == 16'd0 || ch1_b[15:0] != 16'd0 || ch1_b[31:16] == 16'd0) begin
            $display("[FAIL] HARQ RV0 expected wr>0, rd==0 on BOTH ch0 (0x%08x) and ch1 (0x%08x)!", ch0_b, ch1_b);
            errors++;
        end

        // Batch B: Parallel RV2 on BOTH cb_id=42 (TOP ch0) and cb_id=43 (BOT ch1) -> DDR4 combine -> BOTH PASS bit-exact!
        write_desc(32'h0000, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, `FEC_FLAG_HARQ_COMBINE_IN, 64'h4A22_0000_0000_0042,
            64'h0000_2000, 64'h0001_2000, 32'd2816, 32'd176,
            8'd1, 16'd64, 8'd2, 32'd2816, 32'd4224, 16'd0, 8'd2,
            `FEC_CB_MODE_CB, 16'd0, `FEC_CRC_CHECK_24B, 16'd10, 8'd1, 64'd42, 64'h005A);
        write_desc(32'h0080, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, `FEC_FLAG_HARQ_COMBINE_IN, 64'h4A22_0000_0000_0043,
            64'h0000_2000, 64'h0001_2200, 32'd2816, 32'd176,
            8'd1, 16'd64, 8'd2, 32'd2816, 32'd4224, 16'd0, 8'd2,
            `FEC_CB_MODE_CB, 16'd1, `FEC_CRC_CHECK_24B, 16'd10, 8'd1, 64'd43, 64'h005A);

        csr_wr(CSR_BATCH_COUNT, 32'd2);
        csr_wr(CSR_CTRL,        32'h0000_0001);
        wait_batch_done(100000, status_v);
        check_eq32("HARQ_RV2_STATUS", status_v & 32'h7, 32'h2);
        check_completion("HARQ_CH0_RV2", 32'h0800 + 0*64, 64'h4A22_0000_0000_0042, `FEC_STATUS_OK, 32'd176, 16'h0000);
        check_completion("HARQ_CH1_RV2", 32'h0800 + 1*64, 64'h4A22_0000_0000_0043, `FEC_STATUS_OK, 32'd176, 16'h0000);
        check_eq32("HARQ_CH0_RV2.crc",   {24'd0, mem[32'h0800 + `FEC_COMP_CRC_RESULT_OFFSET]}, 32'd1);
        check_eq32("HARQ_CH1_RV2.crc",   {24'd0, mem[32'h0840 + `FEC_COMP_CRC_RESULT_OFFSET]}, 32'd1);
        check_eq32("HARQ_CH0_RV2.iters", {16'd0, mem_rd16(32'h0800 + `FEC_COMP_ITERATIONS_OFFSET)}, 32'd5);
        check_eq32("HARQ_CH1_RV2.iters", {16'd0, mem_rd16(32'h0840 + `FEC_COMP_ITERATIONS_OFFSET)}, 32'd5);
        for (i = 0; i < 176; i++) begin
            if (mem[32'h12000 + i] !== h_out[i]) errors++;
            if (mem[32'h12200 + i] !== h_out[i]) errors++;
        end
        csr_rd(CSR_HARQ_STATUS, hstat_v);
        check_eq32("HARQ_COMBINE_HITS", {16'd0, hstat_v[31:16]}, 32'd2);
        csr_rd(CSR_HARQ_CH0_BEATS, ch0_b);
        csr_rd(CSR_HARQ_CH1_BEATS, ch1_b);
        if (ch0_b[15:0] == 16'd0 || ch1_b[15:0] == 16'd0) begin
            $display("[FAIL] HARQ RV2 expected rd>0 on BOTH ch0 (0x%08x) and ch1 (0x%08x)!", ch0_b, ch1_b);
            errors++;
        end

        // Batch C: Same-batch same-cb_id=50 hazard serialization (RV0 + RV2 back-to-back in ONE batch!)
        //          + Job 2: HARQ_CONTEXT_CLEAR on cb_id=42 -> fails alone (slot cleared!)
        write_desc(32'h0000, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, `FEC_FLAG_HARQ_COMBINE_IN, 64'h4A50_0000_0000_0001,
            64'h0000_1000, 64'h0001_2400, 32'd2816, 32'd176,
            8'd1, 16'd64, 8'd0, 32'd2816, 32'd4224, 16'd0, 8'd2,
            `FEC_CB_MODE_CB, 16'd0, `FEC_CRC_CHECK_24B, 16'd10, 8'd1, 64'd50, 64'h0077);
        write_desc(32'h0080, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, `FEC_FLAG_HARQ_COMBINE_IN, 64'h4A50_0000_0000_0002,
            64'h0000_2000, 64'h0001_2500, 32'd2816, 32'd176,
            8'd1, 16'd64, 8'd2, 32'd2816, 32'd4224, 16'd0, 8'd2,
            `FEC_CB_MODE_CB, 16'd1, `FEC_CRC_CHECK_24B, 16'd10, 8'd1, 64'd50, 64'h0077);
        write_desc(32'h0100, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, `FEC_FLAG_HARQ_CONTEXT_CLEAR, 64'h4A42_0000_0000_0003,
            64'h0000_1000, 64'h0001_2600, 32'd2816, 32'd176,
            8'd1, 16'd64, 8'd0, 32'd2816, 32'd4224, 16'd0, 8'd2,
            `FEC_CB_MODE_CB, 16'd2, `FEC_CRC_CHECK_24B, 16'd10, 8'd1, 64'd42, 64'h005A);

        csr_wr(CSR_BATCH_COUNT, 32'd3);
        csr_wr(CSR_CTRL,        32'h0000_0001);
        wait_batch_done(150000, status_v);
        check_eq32("HARQ_HAZ_STATUS", status_v & 32'h7, 32'h2);
        check_completion("HARQ_CB50_RV0", 32'h0800 + 0*64, 64'h4A50_0000_0000_0001, `FEC_STATUS_DECODE_FAILED, 32'd0,   16'h0000);
        check_completion("HARQ_CB50_RV2", 32'h0800 + 1*64, 64'h4A50_0000_0000_0002, `FEC_STATUS_OK,            32'd176, 16'h0000);
        check_completion("HARQ_CB42_CLR", 32'h0800 + 2*64, 64'h4A42_0000_0000_0003, `FEC_STATUS_DECODE_FAILED, 32'd0,   16'h0000);
        for (i = 0; i < 176; i++) begin
            if (mem[32'h12500 + i] !== h_out[i]) errors++;
        end
        csr_rd(CSR_HARQ_ISO_CLRS, rdata); check_eq32("HARQ_ISO_CLRS", rdata, 32'd1);

        // CSR CTRL[3] on-demand HARQ_SCRUB verification
        csr_wr(CSR_CTRL, 32'h0000_0008);
        repeat (5) @(posedge clk);
        for (i = 0; i < 4000; i++) begin
            csr_rd(CSR_HARQ_STATUS, hstat_v);
            if (hstat_v[4]) break;
        end
        if (!hstat_v[4]) begin
            $display("[FAIL] CSR HARQ_SCRUB did not complete!");
            errors++;
        end
        check_eq32("DDR4_CH0_PROTO_ERRS", ch0_proto_errs, 32'd0);
        check_eq32("DDR4_CH1_PROTO_ERRS", ch1_proto_errs, 32'd0);
        $display("[PASS] Test 3C (Dual-Channel DDR4 HARQ IR ch0=42/ch1=43 RV0->RV2, same-cb hazard=50, CLEAR & SCRUB): ch0=0x%08x ch1=0x%08x, 0 proto errors!", ch0_b, ch1_b);

        // ---------------------------------------------------------------------
        // 4. Unified Worker Rejection Paths + Mixed Decode->Encode Recovery
        // ---------------------------------------------------------------------
        // Re-seed encode vector #7 input at 0x10000 and decode vector #0 at d_soff[0]
        for (i = 0; i < 32'h0500; i++) mem[32'h10000 + i] = 8'h00;
        for (i = 0; i < g_src[7]; i++) mem[32'h10000 + i] = g_in[7][i];
        for (i = 0; i < d_src[0]; i++) mem[d_soff[0] + i] = d_in[0][i];
        for (i = 0; i < 32'h2000; i++) mem[32'h13000 + i] = 8'hCC;

        // Job 0: Decode with unsupported iteration_limit=100 (>63) -> UNSUPPORTED (0x0021)
        write_desc(32'h0000, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, 8'h00, 64'hBAD0_0000_0000_0001,
            64'(d_soff[0]), 64'h0001_3000, 32'(d_src[0]), 32'(d_dst[0]),
            d_bg[0], d_z[0], d_rv[0], 32'(d_e[0]), 32'(d_ncb[0]), d_fill[0], d_qm[0],
            `FEC_CB_MODE_CB, 16'd0, d_crc[0], 16'd100, d_estop[0], 64'd1, 64'd1);
        // Job 1: Encode with unsupported q_m=3 -> UNSUPPORTED (0x0021)
        write_desc(32'h0080, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_ENCODE, 8'h00, 64'hBAD0_0000_0000_0002,
            64'h0001_0000, 64'h0001_3100, 32'd6, 32'd17,
            8'd1, 16'd2, 8'd0, 32'd132, 32'd132, 16'd0, 8'd3,
            `FEC_CB_MODE_CB, 16'd1, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd2, 64'd1);
        // Job 2: Encode with invalid 3GPP lifting size Z=17 -> INVALID (0x0015)
        write_desc(32'h0100, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_ENCODE, 8'h00, 64'hBAD0_0000_0000_0003,
            64'h0001_0000, 64'h0001_3200, 32'd47, 32'd141,
            8'd1, 16'd17, 8'd0, 32'd1122, 32'd1122, 16'd0, 8'd1,
            `FEC_CB_MODE_CB, 16'd2, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd3, 64'd1);
        // Job 3: Decode with invalid 3GPP lifting size Z=17 -> INVALID (0x0015) via u_dm/u_dec
        write_desc(32'h0180, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, 8'h00, 64'hBAD0_0000_0000_0004,
            64'(d_soff[0]), 64'h0001_3300, 32'd1122, 32'd47,
            8'd1, 16'd17, 8'd0, 32'd1122, 32'd1122, 16'd0, 8'd2,
            `FEC_CB_MODE_CB, 16'd3, `FEC_CRC_NONE, 16'd8, 8'd1, 64'd4, 64'd1);
        // Job 4: Valid AWGN Decode dec_bg1_z64_r050_crc right after decode Z=17 rejection
        write_desc(32'h0200, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, 8'h00, 64'h600D_0000_0000_0005,
            64'(d_soff[0]), 64'h0001_3400, 32'(d_src[0]), 32'(d_dst[0]),
            d_bg[0], d_z[0], d_rv[0], 32'(d_e[0]), 32'(d_ncb[0]), d_fill[0], d_qm[0],
            `FEC_CB_MODE_CB, 16'd4, d_crc[0], d_iterl[0], d_estop[0], 64'd5, 64'd1);
        // Job 5: Valid full-chain Encode bg1_z384_rv0_qm6_crc right after decode
        write_desc(32'h0280, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_ENCODE, 8'h00, 64'h600D_0000_0000_0006,
            64'h0001_0000, 64'h0001_3600, 32'(g_src[7]), 32'(g_dst[7]),
            g_bg[7], g_z[7], g_rv[7], 32'(g_e[7]), 32'(g_ncb[7]), g_fill[7], g_qm[7],
            `FEC_CB_MODE_CB, 16'd5, g_crc[7], 16'd0, 8'd0, 64'd6, 64'd1);

        csr_wr(CSR_DESC_BASE_OFF, 32'h0000_0000);
        csr_wr(CSR_COMP_BASE_OFF, 32'h0000_0800);
        csr_wr(CSR_BATCH_COUNT,   32'd6);
        csr_wr(CSR_CTRL,          32'h0000_0001);

        wait_batch_done(60000, status_v);
        check_eq32("WRK_REJ_STATUS", status_v & 32'h7, 32'h6);
        check_completion("WRK_UNSUP_ITER", 32'h0800 + 0*64, 64'hBAD0_0000_0000_0001, `FEC_STATUS_UNSUPPORTED, 32'd0,    16'h0021);
        check_completion("WRK_UNSUP_QM3",  32'h0800 + 1*64, 64'hBAD0_0000_0000_0002, `FEC_STATUS_UNSUPPORTED, 32'd0,    16'h0021);
        check_completion("WRK_ENC_BADZ",   32'h0800 + 2*64, 64'hBAD0_0000_0000_0003, `FEC_STATUS_INVALID,     32'd0,    16'h0015);
        check_completion("WRK_DEC_BADZ",   32'h0800 + 3*64, 64'hBAD0_0000_0000_0004, `FEC_STATUS_INVALID,     32'd0,    16'h0015);
        check_completion("WRK_DEC_RECOV",  32'h0800 + 4*64, 64'h600D_0000_0000_0005, `FEC_STATUS_OK,          32'd176,  16'h0000);
        check_completion("WRK_ENC_RECOV",  32'h0800 + 5*64, 64'h600D_0000_0000_0006, `FEC_STATUS_OK,          32'd3168, 16'h0000);
        for (i = 0; i < 64; i++) begin
            if (mem[32'h13000 + i] !== 8'hCC || mem[32'h13100 + i] !== 8'hCC ||
                mem[32'h13200 + i] !== 8'hCC || mem[32'h13300 + i] !== 8'hCC) errors++;
        end
        for (i = 0; i < d_dst[0]; i++) begin
            if (mem[32'h13400 + i] !== d_out[0][i]) errors++;
        end
        for (i = 0; i < g_dst[7]; i++) begin
            if (mem[32'h13600 + i] !== g_out[7][i]) errors++;
        end
        $display("[INFO] Test 4 (worker HARQ/qm=3/Z=17 rejections + mixed decode->encode recovery) passed.");

        // ---------------------------------------------------------------------
        // 5. Mid-Decode SOFT_RESET + Recovery (dec_bg1_z64_r050_crc)
        // ---------------------------------------------------------------------
        for (i = 0; i < 256; i++) mem[32'h15000 + i] = 8'hCC;
        write_desc(32'h0000, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_DECODE, 8'h00, 64'h7777_0000_0000_0001,
            64'(d_soff[0]), 64'h0001_5000, 32'(d_src[0]), 32'(d_dst[0]),
            d_bg[0], d_z[0], d_rv[0], 32'(d_e[0]), 32'(d_ncb[0]), d_fill[0], d_qm[0],
            `FEC_CB_MODE_CB, 16'd0, d_crc[0], d_iterl[0], d_estop[0], 64'd1, 64'd1);

        csr_wr(CSR_DESC_BASE_OFF, 32'h0000_0000);
        csr_wr(CSR_COMP_BASE_OFF, 32'h0000_0800);
        csr_wr(CSR_BATCH_COUNT,   32'd1);
        csr_wr(CSR_CTRL,          32'h0000_0001);
        repeat (200) @(posedge clk);
        csr_rd(CSR_STATUS, status_v);
        if (!status_v[0]) begin
            $display("[FAIL] Expected BUSY=1 mid-decode, STATUS=0x%08x", status_v);
            errors++;
        end
        csr_wr(CSR_CTRL, 32'h0000_0002); // SOFT_RESET
        csr_rd(CSR_STATUS, status_v);
        check_eq32("SOFTRST_STATUS", status_v, 32'd0);

        csr_wr(CSR_BATCH_COUNT, 32'd1);
        csr_wr(CSR_CTRL,        32'h0000_0001);
        wait_batch_done(30000, status_v);
        check_eq32("SOFTRST_RECOV_STATUS", status_v & 32'h7, 32'h2);
        check_completion("SOFTRST_DEC", 32'h0800, 64'h7777_0000_0000_0001, `FEC_STATUS_OK, 32'd176, 16'h0000);
        for (i = 0; i < d_dst[0]; i++) begin
            if (mem[32'h15000 + i] !== d_out[0][i]) errors++;
        end
        csr_rd(CSR_LAST_CYCLES, cycles_v);
        $display("[INFO] Test 5 (mid-decode SOFT_RESET + dec_bg1_z64_r050_crc recovery: %0d cycles) passed.", cycles_v);

        // ---------------------------------------------------------------------
        // 6. Invalid Batch Configuration Rejection
        // ---------------------------------------------------------------------
        csr_wr(CSR_BATCH_COUNT, 32'd0);
        csr_wr(CSR_CTRL,        32'h0000_0001);
        csr_rd(CSR_STATUS, status_v);
        check_eq32("BADCFG_STATUS", status_v & 32'h7, 32'h4);
        csr_rd(CSR_ERR_CODE, rdata);
        check_eq32("BADCFG_ERR", rdata, 32'h0001);
        $display("[INFO] Test 6 (invalid batch cfg rejection) passed.");

        // ---------------------------------------------------------------------
        // 7. Phase 5 (5A + 5B) Full End-to-End Mixed Batch + 256 KiB High Staging RAM
        //    Places buffers across [0x20000 .. 0x3F000] to exercise 18-bit 256 KiB RAM!
        //    Jobs:
        //      0: OP=1 + DL_SCRAM_MOD (BG1 Z=384 q_m=6 CRC24B, 8448B ci8_t out)
        //      1: OP=3 PDSCH_PRECODE  (2L x 4P, nof_re=37 unaligned!)
        //      2: OP=4 UL_BYPASS_EQ   (q_m=6, scram=1, nof_re=53, 2 invalid nvars + SINR)
        //      3: OP=4 UL_DO_EQ       (1L x 2P, q_m=4, nof_re=35 unaligned + SINR)
        //      4: OP=4 UL_DO_EQ       (2L x 4P, q_m=8, nof_re=29 unaligned + SINR)
        //      5: OP=4 UL_DO_DMRS_CE  (2L x 2P, nof_prb=3 unaligned + noise_var[0..1])
        //      6: OP=1 + DL_SCRAM_MOD (BG1 Z=64 fill=16 q_m=8 CRC24B, 704B ci8_t out)
        //      7: NEG: OP=1 + DL_SCRAM_MOD bad dst_len (q_m=6) -> INVALID (0x0017)
        //      8: NEG: OP=4 bad flags (0x18 two-hot)           -> INVALID (0x0014)
        //      9: NEG: OP=3 non-zero bytes 112..127            -> INVALID (0x0012)
        // ---------------------------------------------------------------------
        // Clear & load high 128 KiB..256 KiB staging region
        for (i = 32'h20000; i < 32'h3C000; i++) mem[i] = 8'hCC;
        for (i = 0; i < P5_EM6_SRC_LEN;  i++) mem[32'h21000 + i] = p5_em6_in[i];
        for (i = 0; i < P5_PREC_SRC_LEN; i++) mem[32'h21800 + i] = p5_prec_in[i];
        for (i = 0; i < P5_BYP_SRC_LEN;  i++) mem[32'h21C00 + i] = p5_byp_in[i];
        for (i = 0; i < P5_EQ12_SRC_LEN; i++) mem[32'h22000 + i] = p5_eq12_in[i];
        for (i = 0; i < P5_EQ24_SRC_LEN; i++) mem[32'h22800 + i] = p5_eq24_in[i];
        for (i = 0; i < P5_DMRS_SRC_LEN; i++) mem[32'h23000 + i] = p5_dmrs_in[i];
        for (i = 0; i < P5_EM8_SRC_LEN;  i++) mem[32'h23400 + i] = p5_em8_in[i];

        // Descriptors at 0x20000, completions at 0x20800 (both > 128 KiB!)
        // Job 0: OP=1 + DL_SCRAM_MOD (q_m=6, BG1 Z=384)
        write_desc(32'h20000 + 0*128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_ENCODE, `FEC_FLAG_DL_SCRAM_MOD, 64'h5A01_0000_0000_0000,
            64'h0002_1000, 64'h0002_4000, P5_EM6_SRC_LEN, P5_EM6_DST_LEN,
            8'd1, 16'd384, 8'd0, 32'd25344, 32'd25344, 16'd0, 8'd6,
            `FEC_CB_MODE_CB, 16'd0, `FEC_CRC_ATTACH_24B, 16'd0, 8'd0, 64'd0, 64'd0);
        write_desc_ext(32'h20000 + 0*128, P5_EM6_CINIT, P5_EM6_OFF, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0);

        // Job 1: OP=3 PDSCH_PRECODE (2L x 4P, nof_re=37)
        write_desc(32'h20000 + 1*128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_PDSCH_PRECODE, 8'h00, 64'h5B03_0000_0000_0001,
            64'h0002_1800, 64'h0002_7000, P5_PREC_SRC_LEN, P5_PREC_DST_LEN,
            8'd2, 16'd4, 8'd0, P5_PREC_RE, 32'd0, 16'd0, 8'd0,
            8'd0, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd0, 64'd0);
        write_desc_ext(32'h20000 + 1*128,
            P5_PREC_W0, P5_PREC_W1, P5_PREC_W2, P5_PREC_W3,
            P5_PREC_W4, P5_PREC_W5, P5_PREC_W6, P5_PREC_W7);

        // Job 2: OP=4 UL_BYPASS_EQ (q_m=6, scram=1, nof_re=53)
        write_desc(32'h20000 + 2*128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_PUSCH_RX_FE, `FEC_FLAG_UL_BYPASS_EQ, 64'h5A04_0000_0000_0002,
            64'h0002_1C00, 64'h0002_8000, P5_BYP_SRC_LEN, P5_BYP_DST_LEN,
            8'd1, 16'd1, 8'd0, P5_BYP_RE, 32'd0, 16'd0, 8'd6,
            8'd1, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd0, 64'd0);
        write_desc_ext(32'h20000 + 2*128, P5_BYP_CINIT, P5_BYP_OFF, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0);

        // Job 3: OP=4 UL_DO_EQ (1L x 2P, q_m=4, nof_re=35)
        write_desc(32'h20000 + 3*128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_PUSCH_RX_FE, `FEC_FLAG_UL_DO_EQ, 64'h5B04_0000_0000_0003,
            64'h0002_2000, 64'h0002_8800, P5_EQ12_SRC_LEN, P5_EQ12_DST_LEN,
            8'd1, 16'd2, 8'd0, P5_EQ12_RE, 32'd0, 16'd0, 8'd4,
            8'd1, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd0, 64'd0);
        write_desc_ext(32'h20000 + 3*128,
            P5_EQ12_CINIT, P5_EQ12_OFF, P5_EQ12_TXSCALE, 32'd0,
            P5_EQ12_NV0, P5_EQ12_NV1, P5_EQ12_NV2, P5_EQ12_NV3);

        // Job 4: OP=4 UL_DO_EQ (2L x 4P, q_m=8, nof_re=29)
        write_desc(32'h20000 + 4*128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_PUSCH_RX_FE, `FEC_FLAG_UL_DO_EQ, 64'h5B04_0000_0000_0004,
            64'h0002_2800, 64'h0002_9000, P5_EQ24_SRC_LEN, P5_EQ24_DST_LEN,
            8'd2, 16'd4, 8'd0, P5_EQ24_RE, 32'd0, 16'd0, 8'd8,
            8'd1, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd0, 64'd0);
        write_desc_ext(32'h20000 + 4*128,
            P5_EQ24_CINIT, P5_EQ24_OFF, P5_EQ24_TXSCALE, 32'd0,
            P5_EQ24_NV0, P5_EQ24_NV1, P5_EQ24_NV2, P5_EQ24_NV3);

        // Job 5: OP=4 UL_DO_DMRS_CE (2L x 2P, nof_prb=3)
        write_desc(32'h20000 + 5*128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_PUSCH_RX_FE, `FEC_FLAG_UL_DO_DMRS_CE, 64'h5B04_0000_0000_0005,
            64'h0002_3000, 64'h0002_9800, P5_DMRS_SRC_LEN, P5_DMRS_DST_LEN,
            8'd2, 16'd2, 8'd0, P5_DMRS_PRB, 32'd0, 16'd0, 8'd0,
            8'd0, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd0, 64'd0);
        write_desc_ext(32'h20000 + 5*128,
            P5_DMRS_CINIT, P5_DMRS_POFF, P5_DMRS_BETA, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0);

        // Job 6: OP=1 + DL_SCRAM_MOD (q_m=8, BG1 Z=64 fill=16)
        write_desc(32'h20000 + 6*128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_ENCODE, `FEC_FLAG_DL_SCRAM_MOD, 64'h5A01_0000_0000_0006,
            64'h0002_3400, 64'h0002_A000, P5_EM8_SRC_LEN, P5_EM8_DST_LEN,
            8'd1, 16'd64, 8'd3, 32'd2816, 32'd4224, 16'd16, 8'd8,
            `FEC_CB_MODE_CB, 16'd0, `FEC_CRC_ATTACH_24B, 16'd0, 8'd0, 64'd0, 64'd0);
        write_desc_ext(32'h20000 + 6*128, P5_EM8_CINIT, P5_EM8_OFF, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0);

        // Job 7: NEG - OP=1 + DL_SCRAM_MOD wrong dst_len (off by 2 for q_m=6) -> ERR_BAD_ADDR_LEN (0x0017)
        write_desc(32'h20000 + 7*128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_LDPC_ENCODE, `FEC_FLAG_DL_SCRAM_MOD, 64'h5E00_0000_0000_0007,
            64'h0002_1000, 64'h0002_B000, P5_EM6_SRC_LEN, P5_EM6_DST_LEN + 2,
            8'd1, 16'd384, 8'd0, 32'd25344, 32'd25344, 16'd0, 8'd6,
            `FEC_CB_MODE_CB, 16'd0, `FEC_CRC_ATTACH_24B, 16'd0, 8'd0, 64'd0, 64'd0);

        // Job 8: NEG - OP=4 two-hot flags (0x18) -> ERR_BAD_FLAGS_MODE (0x0014)
        write_desc(32'h20000 + 8*128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_PUSCH_RX_FE, 8'h18, 64'h5E00_0000_0000_0008,
            64'h0002_1C00, 64'h0002_B400, P5_BYP_SRC_LEN, P5_BYP_DST_LEN,
            8'd1, 16'd1, 8'd0, P5_BYP_RE, 32'd0, 16'd0, 8'd6,
            8'd1, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd0, 64'd0);

        // Job 9: NEG - OP=3 non-zero tail byte 120 -> ERR_NONZERO_RESV (0x0012)
        write_desc(32'h20000 + 9*128, `FEC_DESCRIPTOR_MAGIC, `FEC_PROTOCOL_VERSION,
            `FEC_OP_PDSCH_PRECODE, 8'h00, 64'h5E00_0000_0000_0009,
            64'h0002_1800, 64'h0002_B800, P5_PREC_SRC_LEN, P5_PREC_DST_LEN,
            8'd2, 16'd4, 8'd0, P5_PREC_RE, 32'd0, 16'd0, 8'd0,
            8'd0, 16'd0, `FEC_CRC_NONE, 16'd0, 8'd0, 64'd0, 64'd0);
        mem[32'h20000 + 9*128 + 120] = 8'h55;

        csr_wr(CSR_DESC_BASE_OFF, 32'h0002_0000);
        csr_wr(CSR_COMP_BASE_OFF, 32'h0002_0800);
        csr_wr(CSR_BATCH_COUNT,   32'd10);
        csr_wr(CSR_CTRL,          32'h0000_0001);

        wait_batch_done(60000, status_v);
        check_eq32("P5_BATCH_STATUS", status_v & 32'h7, 32'h6); // DONE=1, ERR=1 (from 3 neg jobs)
        csr_rd(CSR_LAST_CYCLES, cycles_v);

        check_completion("P5_EM6",     32'h20800 + 0*64, 64'h5A01_0000_0000_0000, `FEC_STATUS_OK,      P5_EM6_DST_LEN,  16'h0000);
        check_completion("P5_PREC",    32'h20800 + 1*64, 64'h5B03_0000_0000_0001, `FEC_STATUS_OK,      P5_PREC_DST_LEN, 16'h0000);
        check_completion("P5_BYP",     32'h20800 + 2*64, 64'h5A04_0000_0000_0002, `FEC_STATUS_OK,      P5_BYP_DST_LEN,  16'h0000);
        check_completion("P5_EQ12",    32'h20800 + 3*64, 64'h5B04_0000_0000_0003, `FEC_STATUS_OK,      P5_EQ12_DST_LEN, 16'h0000);
        check_completion("P5_EQ24",    32'h20800 + 4*64, 64'h5B04_0000_0000_0004, `FEC_STATUS_OK,      P5_EQ24_DST_LEN, 16'h0000);
        check_completion("P5_DMRS",    32'h20800 + 5*64, 64'h5B04_0000_0000_0005, `FEC_STATUS_OK,      P5_DMRS_DST_LEN, 16'h0000);
        check_completion("P5_EM8",     32'h20800 + 6*64, 64'h5A01_0000_0000_0006, `FEC_STATUS_OK,      P5_EM8_DST_LEN,  16'h0000);
        check_completion("P5_NEG_LEN", 32'h20800 + 7*64, 64'h5E00_0000_0000_0007, `FEC_STATUS_INVALID, 32'd0,           16'h0017);
        check_completion("P5_NEG_FLG", 32'h20800 + 8*64, 64'h5E00_0000_0000_0008, `FEC_STATUS_INVALID, 32'd0,           16'h0014);
        check_completion("P5_NEG_RSV", 32'h20800 + 9*64, 64'h5E00_0000_0000_0009, `FEC_STATUS_INVALID, 32'd0,           16'h0012);

        // Verify 100% bit-exact payload bytes + sentinel guard bytes
        mis = 0;
        for (i = 0; i < P5_EM6_DST_LEN;  i++) if (mem[32'h24000 + i] !== p5_em6_out[i])  mis++;
        if (mem[32'h24000 + P5_EM6_DST_LEN] !== 8'hCC) mis++;
        if (mis != 0) begin $display("[FAIL] P5_EM6 payload mismatches=%0d", mis); errors += mis; end

        mis = 0;
        for (i = 0; i < P5_PREC_DST_LEN; i++) if (mem[32'h27000 + i] !== p5_prec_out[i]) mis++;
        if (mem[32'h27000 + P5_PREC_DST_LEN] !== 8'hCC) mis++;
        if (mis != 0) begin $display("[FAIL] P5_PREC payload mismatches=%0d", mis); errors += mis; end

        mis = 0;
        for (i = 0; i < P5_BYP_DST_LEN;  i++) if (mem[32'h28000 + i] !== p5_byp_out[i])  mis++;
        if (mem[32'h28000 + P5_BYP_DST_LEN] !== 8'hCC) mis++;
        if (mis != 0) begin $display("[FAIL] P5_BYP payload mismatches=%0d", mis); errors += mis; end

        mis = 0;
        for (i = 0; i < P5_EQ12_DST_LEN; i++) if (mem[32'h28800 + i] !== p5_eq12_out[i]) mis++;
        if (mem[32'h28800 + P5_EQ12_DST_LEN] !== 8'hCC) mis++;
        if (mis != 0) begin $display("[FAIL] P5_EQ12 payload mismatches=%0d", mis); errors += mis; end

        mis = 0;
        for (i = 0; i < P5_EQ24_DST_LEN; i++) if (mem[32'h29000 + i] !== p5_eq24_out[i]) mis++;
        if (mem[32'h29000 + P5_EQ24_DST_LEN] !== 8'hCC) mis++;
        if (mis != 0) begin $display("[FAIL] P5_EQ24 payload mismatches=%0d", mis); errors += mis; end

        mis = 0;
        for (i = 0; i < P5_DMRS_DST_LEN; i++) if (mem[32'h29800 + i] !== p5_dmrs_out[i]) mis++;
        if (mem[32'h29800 + P5_DMRS_DST_LEN] !== 8'hCC) mis++;
        if (mis != 0) begin $display("[FAIL] P5_DMRS payload mismatches=%0d", mis); errors += mis; end

        mis = 0;
        for (i = 0; i < P5_EM8_DST_LEN;  i++) if (mem[32'h2A000 + i] !== p5_em8_out[i])  mis++;
        if (mem[32'h2A000 + P5_EM8_DST_LEN] !== 8'hCC) mis++;
        if (mis != 0) begin $display("[FAIL] P5_EM8 payload mismatches=%0d", mis); errors += mis; end

        // Verify Completion telemetry bytes 28..43
        check_fp32_close("P5_BYP.sinr_sum",  mem_rd32(32'h20800 + 2*64 + 28), P5_BYP_SINR_SUM);
        check_eq32      ("P5_BYP.sinr_cnt",  mem_rd32(32'h20800 + 2*64 + 32), P5_BYP_SINR_CNT);
        check_fp32_close("P5_EQ12.sinr_sum", mem_rd32(32'h20800 + 3*64 + 28), P5_EQ12_SINR_SUM);
        check_eq32      ("P5_EQ12.sinr_cnt", mem_rd32(32'h20800 + 3*64 + 32), P5_EQ12_SINR_CNT);
        check_fp32_close("P5_EQ24.sinr_sum", mem_rd32(32'h20800 + 4*64 + 28), P5_EQ24_SINR_SUM);
        check_eq32      ("P5_EQ24.sinr_cnt", mem_rd32(32'h20800 + 4*64 + 32), P5_EQ24_SINR_CNT);
        check_eq32      ("P5_DMRS.nv0",      mem_rd32(32'h20800 + 5*64 + 28), P5_DMRS_NV0);
        check_eq32      ("P5_DMRS.nv1",      mem_rd32(32'h20800 + 5*64 + 32), P5_DMRS_NV1);
        check_eq32      ("P5_DMRS.nv2",      mem_rd32(32'h20800 + 5*64 + 36), 32'd0);
        check_eq32      ("P5_DMRS.nv3",      mem_rd32(32'h20800 + 5*64 + 40), 32'd0);
        $display("[PASS] Test 7 (Phase 5A+5B full 10-job batch + 256 KiB high RAM + telemetry: %0d cycles) passed!", cycles_v);

        if (errors == 0) begin
            $display("A10_FEC_AVMM_PASS");
        end else begin
            $display("A10_FEC_AVMM_FAIL (errors=%0d)", errors);
            $fatal(1, "Testbench failed with %0d errors", errors);
        end
        $finish;
    end

endmodule
