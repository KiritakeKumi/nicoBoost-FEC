// SPDX-License-Identifier: GPL-3.0-only
// Pluggable External Decoder Worker with Live Dual-Channel DDR4 HARQ Support:
//   fec_unified_worker <-> [nr_rate_dematcher <-> harq_ddr4_mgr] -> [2-entry skid] -> [nr_ldpc_decoder_full]
//
// Features:
//   - Full 3GPP TS 38.212 CB-mode NR LDPC decode chain:
//       [Rate Dematch + Deinterleave + HARQ IR Soft Combine (BG1/BG2, Z=2..384, RV=0..3, q_m=1/2/4/6/8)]
//       -> [2-entry timing-isolation FIFO]
//       -> [Compact P=64 Layered NMS Decoder (8/10/8 alpha=0.75, optional CRC-24B CHECK/DROP, 0 DSPs)]
//   - Live DDR4 HARQ IR Combining (flags[0]=HARQ_COMBINE_IN, flags[1]=HARQ_CONTEXT_CLEAR):
//       * flags[1:0] == 2'b00 : zero HARQ lock / zero DDR4 traffic (full parallel multi-core speed)
//       * flags[1]   == 1'b1  : issues OP_CLEAR_SLOT to harq_ddr4_mgr, then decodes fresh
//       * flags[1:0] == 2'b01 : probes harq_ddr4_mgr (OP_READ_COMBINE_IN):
//           - RV0 fast path (slot_was_valid==0): skips DDR4 read, streams dematcher harq_out directly
//             into OP_WRITE_COMBINE_OUT, releases HARQ lock while u_dec iterates!
//           - Combine-in hit (slot_was_valid==1): streams DDR4 prior LLRs into u_dm.harq_in, captures
//             combined N_cb LLRs in shared 1024x256b M20K buffer, commits OP_WRITE_COMBINE_OUT, then
//             releases HARQ lock while u_dec iterates!
//   - Pipelined 8-deep Avalon-MM read prefetch FIFO (up to 4 pending reads -> 1 beat/cycle = 8 GB/s)
//   - Pipelined 4-deep Avalon-MM write FIFO (1 beat/cycle + breaks waitrequest -> out_ready path)
//   - Non-converged frames (DECODE_FAILED) drain decoder cleanly without writing staging RAM
//   - Dedicated local high-fanout synchronous reset FFs (`dm_rst_r`, `dec_rst_r`)
`timescale 1ns/1ps

`include "fec_protocol.svh"

module fec_ldpc_dec_worker #(
    parameter int RAM_ADDR_W    = 18,
    parameter bit HAS_DDR4_HARQ = 1'b1
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    soft_reset,

    // Job interface from fec_unified_worker
    input  logic                    wrk_valid,
    output logic                    wrk_ready,
    input  logic [7:0]              wrk_op_type,
    input  logic [7:0]              wrk_flags,
    input  logic [7:0]              wrk_bg,
    input  logic [15:0]             wrk_z,
    input  logic [7:0]              wrk_rv,
    input  logic [31:0]             wrk_e,
    input  logic [31:0]             wrk_ncb,
    input  logic [15:0]             wrk_n_filler,
    input  logic [7:0]              wrk_q_m,
    input  logic [7:0]              wrk_cb_mode,
    input  logic [15:0]             wrk_cb_index,
    input  logic [7:0]              wrk_crc_req,
    input  logic [15:0]             wrk_iter_limit,
    input  logic                    wrk_early_stop,
    input  logic [RAM_ADDR_W-1:0]   wrk_src_addr,
    input  logic [RAM_ADDR_W-1:0]   wrk_dst_addr,
    input  logic [31:0]             wrk_src_len,
    input  logic [31:0]             wrk_dst_len,
    input  logic [63:0]             wrk_abs_cb_id,
    input  logic [63:0]             wrk_harq_id,

    // Completion response (1-cycle pulse)
    output logic                    wrk_done,
    output logic [7:0]              wrk_status,
    output logic [31:0]             wrk_output_len,
    output logic [7:0]              wrk_crc_result,
    output logic [15:0]             wrk_actual_iters,
    output logic [15:0]             wrk_err_code,

    // 256-bit Staging RAM Avalon-MM master
    output logic [RAM_ADDR_W-1:0]   wrk_ram_address,
    output logic                    wrk_ram_read,
    output logic                    wrk_ram_write,
    output logic [31:0]             wrk_ram_byteenable,
    output logic [255:0]            wrk_ram_writedata,
    input  logic                    wrk_ram_waitrequest,
    input  logic [255:0]            wrk_ram_readdata,
    input  logic                    wrk_ram_readdatavalid,

    // Arbitrated HARQ DDR4 Manager Interface (owned exclusively while harq_req && harq_gnt)
    output logic                    harq_req,
    input  logic                    harq_gnt,
    output logic                    harq_job_valid,
    input  logic                    harq_job_ready,
    output logic [1:0]              harq_job_op,
    output logic [16:0]             harq_cb_id,
    output logic [15:0]             harq_id,
    output logic [15:0]             harq_n_llrs,
    output logic                    harq_flags_comb_in,
    output logic                    harq_flags_clr_ctx,
    input  logic                    harq_job_done,
    input  logic                    harq_job_err,
    input  logic                    harq_slot_was_valid,

    input  logic                    harq_rd_valid,
    output logic                    harq_rd_ready,
    input  logic [255:0]            harq_rd_data,
    input  logic                    harq_rd_last,

    output logic                    harq_wr_valid,
    input  logic                    harq_wr_ready,
    output logic [255:0]            harq_wr_data,
    output logic                    harq_wr_last,

    // Shared 1024x256b Combined-LLR Capture RAM port (owned exclusively while harq_req && harq_gnt)
    output logic                    cap_wr_en,
    output logic [9:0]              cap_wr_addr,
    output logic [255:0]            cap_wr_data,
    output logic [9:0]              cap_rd_addr,
    input  logic [255:0]            cap_rd_data
);

    localparam logic [15:0] ERR_NONE           = 16'h0000;
    localparam logic [15:0] ERR_BAD_LDPC_PARAM = 16'h0015;
    localparam logic [15:0] ERR_UNSUPPORTED_OP = 16'h0021;

    localparam logic [1:0] HARQ_OP_READ_COMBINE_IN   = 2'd0;
    localparam logic [1:0] HARQ_OP_WRITE_COMBINE_OUT = 2'd1;
    localparam logic [1:0] HARQ_OP_CLEAR_SLOT        = 2'd2;

    wire _unused_ok = &{1'b0, wrk_cb_index, wrk_abs_cb_id[63:17], wrk_harq_id[63:16],
                        harq_rd_last, harq_job_err, harq_slot_was_valid};

    // Valid 3GPP TS 38.212 lifting size check (51 values) so invalid Z rejects before touching HARQ
    function automatic logic is_valid_3gpp_z(input logic [8:0] z_val);
        case (z_val)
            9'd2,  9'd4,  9'd8,  9'd16, 9'd32, 9'd64, 9'd128, 9'd256,
            9'd3,  9'd6,  9'd12, 9'd24, 9'd48, 9'd96, 9'd192, 9'd384,
            9'd5,  9'd10, 9'd20, 9'd40, 9'd80, 9'd160, 9'd320,
            9'd7,  9'd14, 9'd28, 9'd56, 9'd112, 9'd224,
            9'd9,  9'd18, 9'd36, 9'd72, 9'd144, 9'd288,
            9'd11, 9'd22, 9'd44, 9'd88, 9'd176, 9'd352,
            9'd13, 9'd26, 9'd52, 9'd104, 9'd208,
            9'd15, 9'd30, 9'd60, 9'd120, 9'd240: is_valid_3gpp_z = 1'b1;
            default:                             is_valid_3gpp_z = 1'b0;
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // Local High-Fanout Reset Registers (isolates CSR reset + error recovery)
    // -------------------------------------------------------------------------
    logic sub_rst_req;
    (* maxfan = 64 *) logic dm_rst_r;
    (* maxfan = 64 *) logic dec_rst_r;

    always_ff @(posedge clk) begin
        dm_rst_r  <= (!rst_n) || soft_reset || sub_rst_req;
        dec_rst_r <= (!rst_n) || soft_reset || sub_rst_req;
    end

    // -------------------------------------------------------------------------
    // 3GPP TS 38.212 Rate Dematcher + Deinterleaver + HARQ Soft Combiner
    // -------------------------------------------------------------------------
    logic         dm_start;
    logic         dm_bg;
    logic [8:0]   dm_z;
    logic [1:0]   dm_rv;
    logic [3:0]   dm_qm;
    logic [16:0]  dm_e_len;
    logic [14:0]  dm_n_cb;
    logic [13:0]  dm_n_filler;
    logic         dm_harq_comb_in;
    logic         dm_harq_comb_out;
    logic         dm_in_valid;
    logic         dm_in_ready;
    logic [255:0] dm_in_data;
    logic         dm_harq_in_valid;
    logic         dm_harq_in_ready;
    logic [255:0] dm_harq_in_data;
    logic         dm_out_valid;
    logic         dm_out_ready;
    logic [255:0] dm_out_data;
    logic         dm_out_last;
    logic         dm_harq_out_valid;
    logic         dm_harq_out_ready;
    logic [255:0] dm_harq_out_data;
    logic         dm_harq_out_last;
    logic         dm_busy;
    logic         dm_done;
    logic         dm_error;

    nr_rate_dematcher #(
        .DATA_WIDTH (256),
        .MAX_E      (65536),
        .MAX_NCB    (32768)
    ) u_dm (
        .clk              (clk),
        .rst              (dm_rst_r),
        .start            (dm_start),
        .basegraph        (dm_bg),
        .z                (dm_z),
        .rv               (dm_rv),
        .q_m              (dm_qm),
        .e_len            (dm_e_len),
        .n_cb             (dm_n_cb),
        .n_filler         (dm_n_filler),
        .harq_combine_in  (dm_harq_comb_in),
        .harq_combine_out (dm_harq_comb_out),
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

    // -------------------------------------------------------------------------
    // 2-Entry Registered Timing-Isolation FIFO (u_dm -> u_dec)
    // Force logic registers (never MLAB) to eliminate MLAB->MLAB routing slack!
    // -------------------------------------------------------------------------
    (* ramstyle = "logic" *) logic [255:0] mid_fifo [0:1]; // No sync reset
    logic         mid_wptr, mid_rptr;
    logic [1:0]   mid_cnt;
    logic         mid_push, mid_pop;

    logic         dec_in_valid;
    logic         dec_in_ready;
    logic [255:0] dec_in_data;

    assign dm_out_ready = (mid_cnt < 2'd2);
    assign dec_in_valid = (mid_cnt != 2'd0);
    assign dec_in_data  = mid_fifo[mid_rptr];
    assign mid_push     = dm_out_valid && dm_out_ready && (!dm_harq_comb_out || dm_harq_out_ready);
    assign mid_pop      = dec_in_valid && dec_in_ready;

    always_ff @(posedge clk) begin
        if (mid_push) begin
            mid_fifo[mid_wptr] <= dm_out_data;
        end
    end

    always_ff @(posedge clk) begin
        if (dm_rst_r || dec_rst_r || dm_start) begin
            mid_wptr <= 1'b0;
            mid_rptr <= 1'b0;
            mid_cnt  <= 2'd0;
        end else begin
            if (mid_push) mid_wptr <= ~mid_wptr;
            if (mid_pop)  mid_rptr <= ~mid_rptr;
            mid_cnt <= mid_cnt + {1'b0, mid_push} - {1'b0, mid_pop};
        end
    end

    // -------------------------------------------------------------------------
    // 3GPP TS 38.212 Compact P=64 NR LDPC Decoder (8/10/8 NMS 0.75, 0 DSPs)
    // -------------------------------------------------------------------------
    logic         dec_start;
    logic         dec_bg;
    logic [8:0]   dec_z;
    logic [14:0]  dec_n_cb;
    logic [13:0]  dec_n_filler;
    logic [5:0]   dec_iter_limit;
    logic         dec_early_stop;
    logic [1:0]   dec_crc_mode;
    logic         dec_out_valid;
    logic         dec_out_ready;
    logic [255:0] dec_out_data;
    logic         dec_out_last;
    logic         dec_busy;
    logic         dec_done;
    logic         dec_error;
    logic         dec_converged;
    logic         dec_crc_pass;
    logic [5:0]   dec_actual_iters;
    logic [14:0]  dec_syndrome_weight_unused;
    logic [5:0]   dec_active_rows_unused;

    nr_ldpc_decoder_full #(
        .P                     (64),
        .W_CH                  (8),
        .W_V                   (10),
        .W_C                   (8),
        .IN_DATA_WIDTH         (256),
        .OUT_DATA_WIDTH        (256),
        .BIT_ORDER_MSB_IN_BYTE (1'b1)
    ) u_dec (
        .clk             (clk),
        .rst             (dec_rst_r),
        .start           (dec_start),
        .basegraph       (dec_bg),
        .z               (dec_z),
        .n_cb            (dec_n_cb),
        .n_filler        (dec_n_filler),
        .iteration_limit (dec_iter_limit),
        .early_stop      (dec_early_stop),
        .force_full_rows (1'b0),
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
        .syndrome_weight (dec_syndrome_weight_unused),
        .active_rows     (dec_active_rows_unused)
    );

    wire _unused_dm_dec = &{1'b0, dm_done, dec_syndrome_weight_unused, dec_active_rows_unused};

    // -------------------------------------------------------------------------
    // Worker Main FSM & Concurrent HARQ Writeback FSM
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        W_IDLE             = 4'd0,
        W_CHECK_JOB0       = 4'd1,
        W_CHECK_JOB1       = 4'd2,
        W_HARQ_ACQ         = 4'd3,
        W_HARQ_CLR_WAIT    = 4'd4,
        W_HARQ_PROBE_WAIT  = 4'd5,
        W_HARQ_RV0_ISSUE   = 4'd7,
        W_START_PULSE      = 4'd8,
        W_START_CHECK      = 4'd9,
        W_FEED_STREAM      = 4'd10,
        W_OUT_STREAM       = 4'd11,
        W_WAIT_HARQ_COMMIT = 4'd12,
        W_ERR_DRAIN        = 4'd13
    } wstate_t;

    typedef enum logic [2:0] {
        HM_NONE       = 3'd0, // No HARQ active
        HM_RV0_WR     = 3'd1, // RV0 fast path: u_dm.harq_out -> harq_ddr4_mgr.harq_wr
        HM_HIT_RD     = 3'd2, // Combine-in hit: harq_rd -> u_dm.harq_in, capturing u_dm.out -> cap_mem
        HM_HIT_WB_REQ = 3'd3, // Issue OP_WRITE_COMBINE_OUT after combine-in read completes
        HM_HIT_WB_RUN = 3'd4, // Stream cap_mem[0..ncb_beats-1] -> harq_ddr4_mgr.harq_wr
        HM_DONE       = 3'd5  // HARQ transaction committed & lock released
    } hmode_t;

    wstate_t wstate;
    hmode_t  hmode;

    logic    j_supported_r;
    logic    j_z_ok_r;

    // Latched job state
    logic [7:0]            j_op_type;
    logic [7:0]            j_flags;
    logic [7:0]            j_cb_mode;
    logic [7:0]            j_crc_req;
    logic [1:0]            j_crc_mode;
    logic [15:0]           j_n_filler;
    logic [7:0]            j_rv;
    logic [7:0]            j_q_m;
    logic [7:0]            j_bg_byte;
    logic [15:0]           j_z_full;
    logic [31:0]           j_e;
    logic [31:0]           j_ncb;
    logic [15:0]           j_ncb_eff;
    logic [10:0]           j_ncb_beats;
    logic [15:0]           j_iter_limit;
    logic                  j_early_stop;
    logic [RAM_ADDR_W-1:0] j_src_addr;
    logic [RAM_ADDR_W-1:0] j_dst_addr;
    logic [31:0]           j_dst_len;
    logic [12:0]           j_in_beats;
    logic [16:0]           j_abs_cb_id;
    logic [15:0]           j_harq_id;

    // Deferred completion state while waiting for HARQ DDR4 commit to finish
    logic [7:0]            pend_status;
    logic [31:0]           pend_out_len;
    logic [7:0]            pend_crc_res;
    logic [15:0]           pend_iters;

    // HARQ capture & writeback tracking
    logic [10:0]           cap_wcnt;
    logic                  harq_rd_done_seen;
    logic                  dm_out_done_seen;
    logic [10:0]           wb_rd_idx;     // Current cap_mem beat being prefetched/sent
    logic [10:0]           wb_sent_idx;   // Beats accepted by harq_wr_skid
    logic                  wb_buf_valid;
    logic                  wb_rd_p0;
    logic                  wb_rd_p1;

    // Pipelined 8-deep Read Prefetch FIFO (up to 4 in-flight reads -> 1 beat/cycle)
    logic [255:0]          rd_fifo [0:7]; // No sync reset
    logic [2:0]            rd_wptr, rd_rptr;
    logic [3:0]            rd_cnt;        // Entries currently in rd_fifo (0..8)
    logic [2:0]            rd_inflight;   // Outstanding Avalon-MM reads (0..4)
    logic [12:0]           rd_req_idx;    // Beats requested from staging RAM
    logic [12:0]           rd_sent_idx;   // Beats accepted by u_dm

    // Pipelined 4-deep Write FIFO (1 beat/cycle + breaks waitrequest -> out_ready)
    logic [255:0]          wr_fifo_data [0:3]; // No sync reset
    logic                  wr_fifo_last [0:3];
    logic [1:0]            wr_wptr, wr_rptr;
    logic [2:0]            wr_cnt;        // Entries currently in wr_fifo (0..4)
    logic [11:0]           out_wr_idx;    // Beats written to staging RAM
    logic                  out_last_seen; // Final beat accepted from u_dec

    // Support check (registered in W_CHECK_JOB0 -> W_CHECK_JOB1)
    logic [31:0] n_short_bits;
    logic        qm_supported;
    logic        crc_supported;
    logic        flags_supported;
    logic        job_supported;

    always_comb begin
        if (j_bg_byte == 8'd1) begin
            n_short_bits = ({16'd0, j_z_full} << 6) + ({16'd0, j_z_full} << 1);
        end else begin
            n_short_bits = ({16'd0, j_z_full} << 5) + ({16'd0, j_z_full} << 4) + ({16'd0, j_z_full} << 1);
        end
        qm_supported    = (j_q_m == 8'd1) || (j_q_m == 8'd2) || (j_q_m == 8'd4) ||
                          (j_q_m == 8'd6) || (j_q_m == 8'd8);
        crc_supported   = (j_crc_req == `FEC_CRC_NONE) ||
                          (j_crc_req == `FEC_CRC_CHECK_24B) ||
                          (j_crc_req == `FEC_CRC_DROP_24B);
        flags_supported = HAS_DDR4_HARQ ? ((j_flags & 8'hFC) == 8'd0) : (j_flags[0] == 1'b0);
        job_supported   = (j_op_type == `FEC_OP_LDPC_DECODE) &&
                          (j_cb_mode == `FEC_CB_MODE_CB)     &&
                          flags_supported                    &&
                          crc_supported                      &&
                          (j_rv      <= 8'd3)                &&
                          qm_supported                       &&
                          ((j_bg_byte == 8'd1) || (j_bg_byte == 8'd2)) &&
                          (j_z_full  <= 16'd384)             &&
                          (j_e       >= 32'd1)               &&
                          (j_e       <= 32'd65536)           &&
                          (j_ncb     <= n_short_bits)        &&
                          (j_iter_limit <= 16'd63);
    end

    // Per-byte tail write enable
    logic [31:0] out_wr_be;
    always_comb begin
        logic [31:0] base_byte;
        base_byte = {15'd0, out_wr_idx, 5'd0};
        for (int b = 0; b < 32; b++) begin
            out_wr_be[b] = ((base_byte + b[31:0]) < j_dst_len);
        end
    end

    // ABI v1 CRC result encoding: 0=NONE, 1=PASS, 2=FAIL
    logic [7:0] crc_res_val;
    always_comb begin
        if (j_crc_mode == 2'd0) begin
            crc_res_val = 8'd0;
        end else begin
            crc_res_val = dec_crc_pass ? 8'd1 : 8'd2;
        end
    end

    // Pipelined staging RAM handshakes
    logic rd_issue;
    logic rd_pop;
    logic dec_out_fire;
    logic wr_push;
    logic wr_fire;

    assign rd_issue = (wstate == W_FEED_STREAM) &&
                      !(dm_error || dec_error) &&
                      (rd_req_idx < j_in_beats) &&
                      (rd_inflight < 3'd6) &&
                      (({1'b0, rd_cnt} + {2'd0, rd_inflight}) < 5'd8);
    assign dm_in_valid = (wstate == W_FEED_STREAM) && !(dm_error || dec_error) && (rd_cnt != 4'd0);
    assign dm_in_data  = rd_fifo[rd_rptr];
    assign rd_pop      = dm_in_valid && dm_in_ready;

    assign dec_out_ready = (wstate == W_OUT_STREAM) && !out_last_seen && (wr_cnt < 3'd4);
    assign dec_out_fire  = dec_out_valid && dec_out_ready;
    assign wr_push       = dec_out_fire && dec_converged;
    assign wr_fire       = (wstate == W_OUT_STREAM) && (wr_cnt != 3'd0) && !wrk_ram_waitrequest;

    logic wrk_ready_r;
    assign wrk_ready = wrk_ready_r;

    // -------------------------------------------------------------------------
    // HARQ Streaming Muxes (u_dm <-> harq_ddr4_mgr & Shared Capture RAM)
    // -------------------------------------------------------------------------
    assign dm_harq_in_valid  = (hmode == HM_HIT_RD) ? harq_rd_valid : 1'b0;
    assign dm_harq_in_data   = harq_rd_data;
    assign harq_rd_ready     = (hmode == HM_HIT_RD) ? dm_harq_in_ready : 1'b0;

    assign dm_harq_out_ready = (hmode == HM_RV0_WR) ? harq_wr_ready : 1'b1;

    assign cap_wr_en         = (hmode == HM_HIT_RD) && mid_push;
    assign cap_wr_addr       = cap_wcnt[9:0];
    assign cap_wr_data       = dm_out_data;
    assign cap_rd_addr       = wb_rd_idx[9:0];

    always_comb begin
        if (hmode == HM_RV0_WR) begin
            harq_wr_valid = dm_harq_out_valid && dm_out_ready;
            harq_wr_data  = dm_harq_out_data;
            harq_wr_last  = dm_harq_out_last;
        end else if (hmode == HM_HIT_WB_RUN) begin
            harq_wr_valid = wb_buf_valid;
            harq_wr_data  = cap_rd_data;
            harq_wr_last  = wb_buf_valid && ((wb_sent_idx + 11'd1) == j_ncb_beats);
        end else begin
            harq_wr_valid = 1'b0;
            harq_wr_data  = 256'd0;
            harq_wr_last  = 1'b0;
        end
    end

    // Staging RAM Avalon-MM master outputs
    always_comb begin
        wrk_ram_address    = '0;
        wrk_ram_read       = 1'b0;
        wrk_ram_write      = 1'b0;
        wrk_ram_byteenable = 32'hFFFF_FFFF;
        wrk_ram_writedata  = 256'd0;

        if (rd_issue) begin
            wrk_ram_address = RAM_ADDR_W'({{(32-RAM_ADDR_W){1'b0}}, j_src_addr} + ({19'd0, rd_req_idx} << 5));
            wrk_ram_read    = 1'b1;
        end else if ((wstate == W_OUT_STREAM) && (wr_cnt != 3'd0)) begin
            wrk_ram_address    = RAM_ADDR_W'({{(32-RAM_ADDR_W){1'b0}}, j_dst_addr} + ({20'd0, out_wr_idx} << 5));
            wrk_ram_write      = 1'b1;
            wrk_ram_byteenable = out_wr_be;
            wrk_ram_writedata  = wr_fifo_data[wr_rptr];
        end
    end

    // Wide FIFO data storage (no synchronous reset)
    always_ff @(posedge clk) begin
        if (wrk_ram_readdatavalid && (wstate == W_FEED_STREAM)) begin
            rd_fifo[rd_wptr] <= wrk_ram_readdata;
        end
        if (wr_push) begin
            wr_fifo_data[wr_wptr] <= dec_out_data;
            wr_fifo_last[wr_wptr] <= dec_out_last;
        end
    end

    // Helper task-like inline signals for launching u_dm + u_dec
    logic launch_dm_dec;
    logic launch_comb_in;
    logic launch_comb_out;

    // -------------------------------------------------------------------------
    // Main Sequential Logic (Worker FSM + Concurrent HARQ Writeback Tracker)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if ((!rst_n) || soft_reset) begin
            wstate             <= W_IDLE;
            hmode              <= HM_NONE;
            sub_rst_req        <= 1'b0;
            j_supported_r      <= 1'b0;
            j_z_ok_r           <= 1'b0;
            dm_start           <= 1'b0;
            dm_bg              <= 1'b1;
            dm_z               <= 9'd2;
            dm_rv              <= 2'd0;
            dm_qm              <= 4'd1;
            dm_e_len           <= 17'd0;
            dm_n_cb            <= 15'd0;
            dm_n_filler        <= 14'd0;
            dm_harq_comb_in    <= 1'b0;
            dm_harq_comb_out   <= 1'b0;
            dec_start          <= 1'b0;
            dec_bg             <= 1'b1;
            dec_z              <= 9'd2;
            dec_n_cb           <= 15'd0;
            dec_n_filler       <= 14'd0;
            dec_iter_limit     <= 6'd8;
            dec_early_stop     <= 1'b1;
            dec_crc_mode       <= 2'd0;
            j_op_type          <= 8'd0;
            j_flags            <= 8'd0;
            j_cb_mode          <= 8'd0;
            j_crc_req          <= 8'd0;
            j_crc_mode         <= 2'd0;
            j_n_filler         <= 16'd0;
            j_rv               <= 8'd0;
            j_q_m              <= 8'd0;
            j_bg_byte          <= 8'd1;
            j_z_full           <= 16'd2;
            j_e                <= 32'd0;
            j_ncb              <= 32'd0;
            j_ncb_eff          <= 16'd0;
            j_ncb_beats        <= 11'd0;
            j_iter_limit       <= 16'd8;
            j_early_stop       <= 1'b1;
            j_src_addr         <= '0;
            j_dst_addr         <= '0;
            j_dst_len          <= 32'd0;
            j_in_beats         <= 13'd0;
            j_abs_cb_id        <= 17'd0;
            j_harq_id          <= 16'd0;
            pend_status        <= `FEC_STATUS_OK;
            pend_out_len       <= 32'd0;
            pend_crc_res       <= 8'd0;
            pend_iters         <= 16'd0;
            harq_req           <= 1'b0;
            harq_job_valid     <= 1'b0;
            harq_job_op        <= HARQ_OP_READ_COMBINE_IN;
            harq_cb_id         <= 17'd0;
            harq_id            <= 16'd0;
            harq_n_llrs        <= 16'd0;
            harq_flags_comb_in <= 1'b0;
            harq_flags_clr_ctx <= 1'b0;
            cap_wcnt           <= 11'd0;
            harq_rd_done_seen  <= 1'b0;
            dm_out_done_seen   <= 1'b0;
            wb_rd_idx          <= 11'd0;
            wb_sent_idx        <= 11'd0;
            wb_buf_valid       <= 1'b0;
            wb_rd_p0           <= 1'b0;
            wb_rd_p1           <= 1'b0;
            rd_wptr            <= 3'd0;
            rd_rptr            <= 3'd0;
            rd_cnt             <= 4'd0;
            rd_inflight        <= 3'd0;
            rd_req_idx         <= 13'd0;
            rd_sent_idx        <= 13'd0;
            wr_wptr            <= 2'd0;
            wr_rptr            <= 2'd0;
            wr_cnt             <= 3'd0;
            out_wr_idx         <= 12'd0;
            out_last_seen      <= 1'b0;
            wrk_done           <= 1'b0;
            wrk_ready_r        <= 1'b0;
            wrk_status         <= `FEC_STATUS_OK;
            wrk_output_len     <= 32'd0;
            wrk_crc_result     <= 8'd0;
            wrk_actual_iters   <= 16'd0;
            wrk_err_code       <= ERR_NONE;
        end else begin
            dm_start       <= 1'b0;
            dec_start      <= 1'b0;
            wrk_done       <= 1'b0;
            sub_rst_req    <= 1'b0;
            harq_job_valid <= 1'b0;
            wrk_ready_r    <= (wstate == W_IDLE) && !(wrk_valid && wrk_ready_r) &&
                              !dm_busy && !dec_busy && !harq_req &&
                              !dm_rst_r && !dec_rst_r && !sub_rst_req;

            // -----------------------------------------------------------------
            // Concurrent HARQ Background Tracker (runs in parallel with u_dec!)
            // -----------------------------------------------------------------
            case (hmode)
                HM_RV0_WR: begin
                    if (harq_job_done) begin
                        harq_req <= 1'b0;
                        hmode    <= HM_DONE;
                    end
                end

                HM_HIT_RD: begin
                    if (mid_push) begin
                        cap_wcnt <= cap_wcnt + 11'd1;
                        if (dm_out_last) begin
                            dm_out_done_seen <= 1'b1;
                        end
                    end
                    if (harq_job_done) begin
                        harq_rd_done_seen <= 1'b1;
                    end
                    if ((harq_rd_done_seen || harq_job_done) &&
                        (dm_out_done_seen  || (mid_push && dm_out_last))) begin
                        hmode <= HM_HIT_WB_REQ;
                    end
                end

                HM_HIT_WB_REQ: begin
                    if (harq_job_ready) begin
                        harq_job_valid     <= 1'b1;
                        harq_job_op        <= HARQ_OP_WRITE_COMBINE_OUT;
                        harq_cb_id         <= j_abs_cb_id;
                        harq_id            <= j_harq_id;
                        harq_n_llrs        <= j_ncb_eff;
                        harq_flags_comb_in <= 1'b0;
                        harq_flags_clr_ctx <= 1'b0;
                        wb_rd_idx          <= 11'd0;
                        wb_sent_idx        <= 11'd0;
                        wb_buf_valid       <= 1'b0;
                        wb_rd_p0           <= 1'b1; // 2-cycle registered M20K prefetch for beat 0
                        wb_rd_p1           <= 1'b0;
                        hmode              <= HM_HIT_WB_RUN;
                    end
                end

                HM_HIT_WB_RUN: begin
                    // 2-cycle registered M20K cap_mem -> harq_wr_skid stream (100% backpressure-safe!)
                    if (wb_rd_p0) begin
                        wb_rd_p0 <= 1'b0;
                        wb_rd_p1 <= 1'b1;
                    end else if (wb_rd_p1) begin
                        wb_rd_p1     <= 1'b0;
                        wb_buf_valid <= 1'b1;
                    end else if (wb_buf_valid && harq_wr_ready) begin
                        wb_sent_idx  <= wb_sent_idx + 11'd1;
                        wb_rd_idx    <= wb_rd_idx + 11'd1;
                        wb_buf_valid <= 1'b0;
                        if ((wb_sent_idx + 11'd1) != j_ncb_beats) begin
                            wb_rd_p0 <= 1'b1;
                        end
                    end

                    if (harq_job_done) begin
                        harq_req <= 1'b0;
                        hmode    <= HM_DONE;
                    end
                end

                default: ;
            endcase

            // -----------------------------------------------------------------
            // Main Worker FSM
            // -----------------------------------------------------------------
            case (wstate)
                W_IDLE: begin
                    hmode <= HM_NONE;
                    if (wrk_valid && wrk_ready) begin
                        j_op_type     <= wrk_op_type;
                        j_flags       <= wrk_flags;
                        j_cb_mode     <= wrk_cb_mode;
                        j_crc_req     <= wrk_crc_req;
                        j_crc_mode    <= (wrk_crc_req == `FEC_CRC_CHECK_24B) ? 2'd1 :
                                         (wrk_crc_req == `FEC_CRC_DROP_24B)  ? 2'd2 : 2'd0;
                        j_n_filler    <= wrk_n_filler;
                        j_rv          <= wrk_rv;
                        j_q_m         <= wrk_q_m;
                        j_bg_byte     <= wrk_bg;
                        j_z_full      <= wrk_z;
                        j_e           <= wrk_e;
                        j_ncb         <= wrk_ncb;
                        j_iter_limit  <= wrk_iter_limit;
                        j_early_stop  <= wrk_early_stop;
                        j_src_addr    <= wrk_src_addr;
                        j_dst_addr    <= wrk_dst_addr;
                        j_dst_len     <= wrk_dst_len;
                        j_in_beats    <= 13'((wrk_src_len + 32'd31) >> 5);
                        j_abs_cb_id   <= wrk_abs_cb_id[16:0];
                        j_harq_id     <= wrk_harq_id[15:0];
                        rd_wptr       <= 3'd0;
                        rd_rptr       <= 3'd0;
                        rd_cnt        <= 4'd0;
                        rd_inflight   <= 3'd0;
                        rd_req_idx    <= 13'd0;
                        rd_sent_idx   <= 13'd0;
                        wr_wptr       <= 2'd0;
                        wr_rptr       <= 2'd0;
                        wr_cnt        <= 3'd0;
                        out_wr_idx    <= 12'd0;
                        out_last_seen <= 1'b0;
                        cap_wcnt      <= 11'd0;
                        harq_rd_done_seen <= 1'b0;
                        dm_out_done_seen  <= 1'b0;
                        wstate        <= W_CHECK_JOB0;
                    end
                end

                W_CHECK_JOB0: begin
                    logic [15:0] eff_ncb;
                    eff_ncb       = (j_ncb == 32'd0) ? n_short_bits[15:0] : j_ncb[15:0];
                    j_supported_r <= job_supported;
                    j_z_ok_r      <= is_valid_3gpp_z(j_z_full[8:0]);
                    j_ncb_eff     <= eff_ncb;
                    j_ncb_beats   <= 11'((eff_ncb + 16'd31) >> 5);
                    wstate        <= W_CHECK_JOB1;
                end

                W_CHECK_JOB1: begin
                    if (!j_supported_r) begin
                        wrk_done         <= 1'b1;
                        wrk_status       <= `FEC_STATUS_UNSUPPORTED;
                        wrk_output_len   <= 32'd0;
                        wrk_crc_result   <= 8'd0;
                        wrk_actual_iters <= 16'd0;
                        wrk_err_code     <= ERR_UNSUPPORTED_OP;
                        wstate           <= W_IDLE;
                    end else if (!j_z_ok_r) begin
                        wrk_done         <= 1'b1;
                        wrk_status       <= `FEC_STATUS_INVALID;
                        wrk_output_len   <= 32'd0;
                        wrk_crc_result   <= 8'd0;
                        wrk_actual_iters <= 16'd0;
                        wrk_err_code     <= ERR_BAD_LDPC_PARAM;
                        wstate           <= W_IDLE;
                    end else if (HAS_DDR4_HARQ && (j_flags[1:0] != 2'b00)) begin
                        // Acquire shared harq_ddr4_mgr lock
                        harq_req <= 1'b1;
                        wstate   <= W_HARQ_ACQ;
                    end else begin
                        // Zero-HARQ fast path: launch u_dm + u_dec immediately!
                        dm_bg            <= (j_bg_byte == 8'd1);
                        dm_z             <= j_z_full[8:0];
                        dm_rv            <= j_rv[1:0];
                        dm_qm            <= j_q_m[3:0];
                        dm_e_len         <= j_e[16:0];
                        dm_n_cb          <= j_ncb[14:0];
                        dm_n_filler      <= j_n_filler[13:0];
                        dm_harq_comb_in  <= 1'b0;
                        dm_harq_comb_out <= 1'b0;
                        dm_start         <= 1'b1;

                        dec_bg           <= (j_bg_byte == 8'd1);
                        dec_z            <= j_z_full[8:0];
                        dec_n_cb         <= j_ncb[14:0];
                        dec_n_filler     <= j_n_filler[13:0];
                        dec_iter_limit   <= j_iter_limit[5:0];
                        dec_early_stop   <= j_early_stop;
                        dec_crc_mode     <= j_crc_mode;
                        dec_start        <= 1'b1;

                        hmode            <= HM_NONE;
                        wstate           <= W_START_PULSE;
                    end
                end

                // Wait for HARQ arbiter grant + harq_ddr4_mgr ready (e.g. post-scrub)
                W_HARQ_ACQ: begin
                    if (harq_gnt && harq_job_ready) begin
                        harq_cb_id  <= j_abs_cb_id;
                        harq_id     <= j_harq_id;
                        harq_n_llrs <= j_ncb_eff;
                        if (j_flags[1]) begin
                            // HARQ_CONTEXT_CLEAR: invalidate slot, then decode without combining
                            harq_job_valid     <= 1'b1;
                            harq_job_op        <= HARQ_OP_CLEAR_SLOT;
                            harq_flags_comb_in <= 1'b0;
                            harq_flags_clr_ctx <= 1'b1;
                            wstate             <= W_HARQ_CLR_WAIT;
                        end else begin
                            // HARQ_COMBINE_IN=1, CLEAR=0: probe validity/tag & start read if hit
                            harq_job_valid     <= 1'b1;
                            harq_job_op        <= HARQ_OP_READ_COMBINE_IN;
                            harq_flags_comb_in <= 1'b1;
                            harq_flags_clr_ctx <= 1'b0;
                            wstate             <= W_HARQ_PROBE_WAIT;
                        end
                    end
                end

                W_HARQ_CLR_WAIT: begin
                    if (harq_job_done) begin
                        harq_req         <= 1'b0;
                        hmode            <= HM_DONE;

                        dm_bg            <= (j_bg_byte == 8'd1);
                        dm_z             <= j_z_full[8:0];
                        dm_rv            <= j_rv[1:0];
                        dm_qm            <= j_q_m[3:0];
                        dm_e_len         <= j_e[16:0];
                        dm_n_cb          <= j_ncb[14:0];
                        dm_n_filler      <= j_n_filler[13:0];
                        dm_harq_comb_in  <= 1'b0;
                        dm_harq_comb_out <= 1'b0;
                        dm_start         <= 1'b1;

                        dec_bg           <= (j_bg_byte == 8'd1);
                        dec_z            <= j_z_full[8:0];
                        dec_n_cb         <= j_ncb[14:0];
                        dec_n_filler     <= j_n_filler[13:0];
                        dec_iter_limit   <= j_iter_limit[5:0];
                        dec_early_stop   <= j_early_stop;
                        dec_crc_mode     <= j_crc_mode;
                        dec_start        <= 1'b1;

                        wstate           <= W_START_PULSE;
                    end
                end

                // Purely handshaked HARQ probe wait (latency-insensitive to harq_ddr4_mgr pipeline!):
                //   - RV0 miss / tag mismatch -> harq_job_done pulses (no harq_rd_valid)
                //   - Combine-in HIT          -> harq_rd_valid asserts & holds beat 0 in rd_skid
                W_HARQ_PROBE_WAIT: begin
                    if (harq_job_done) begin
                        // RV0 zero-read fast path (or cross-owner tag mismatch cleared)
                        wstate <= W_HARQ_RV0_ISSUE;
                    end else if (harq_rd_valid) begin
                        // Combine-in HIT! Beat 0 is waiting in rd_skid -> launch u_dm + u_dec
                        dm_bg            <= (j_bg_byte == 8'd1);
                        dm_z             <= j_z_full[8:0];
                        dm_rv            <= j_rv[1:0];
                        dm_qm            <= j_q_m[3:0];
                        dm_e_len         <= j_e[16:0];
                        dm_n_cb          <= j_ncb[14:0];
                        dm_n_filler      <= j_n_filler[13:0];
                        dm_harq_comb_in  <= 1'b1;
                        dm_harq_comb_out <= 1'b0;
                        dm_start         <= 1'b1;

                        dec_bg           <= (j_bg_byte == 8'd1);
                        dec_z            <= j_z_full[8:0];
                        dec_n_cb         <= j_ncb[14:0];
                        dec_n_filler     <= j_n_filler[13:0];
                        dec_iter_limit   <= j_iter_limit[5:0];
                        dec_early_stop   <= j_early_stop;
                        dec_crc_mode     <= j_crc_mode;
                        dec_start        <= 1'b1;

                        cap_wcnt          <= 11'd0;
                        harq_rd_done_seen <= 1'b0;
                        dm_out_done_seen  <= 1'b0;
                        hmode             <= HM_HIT_RD;
                        wstate            <= W_START_PULSE;
                    end
                end

                // RV0 Fast Path: issue OP_WRITE_COMBINE_OUT + launch u_dm(comb_in=0, comb_out=1) + u_dec
                W_HARQ_RV0_ISSUE: begin
                    if (harq_job_ready) begin
                        harq_job_valid     <= 1'b1;
                        harq_job_op        <= HARQ_OP_WRITE_COMBINE_OUT;
                        harq_cb_id         <= j_abs_cb_id;
                        harq_id            <= j_harq_id;
                        harq_n_llrs        <= j_ncb_eff;
                        harq_flags_comb_in <= 1'b0;
                        harq_flags_clr_ctx <= 1'b0;

                        dm_bg              <= (j_bg_byte == 8'd1);
                        dm_z               <= j_z_full[8:0];
                        dm_rv              <= j_rv[1:0];
                        dm_qm              <= j_q_m[3:0];
                        dm_e_len           <= j_e[16:0];
                        dm_n_cb            <= j_ncb[14:0];
                        dm_n_filler        <= j_n_filler[13:0];
                        dm_harq_comb_in    <= 1'b0;
                        dm_harq_comb_out   <= 1'b1;
                        dm_start           <= 1'b1;

                        dec_bg             <= (j_bg_byte == 8'd1);
                        dec_z              <= j_z_full[8:0];
                        dec_n_cb           <= j_ncb[14:0];
                        dec_n_filler       <= j_n_filler[13:0];
                        dec_iter_limit     <= j_iter_limit[5:0];
                        dec_early_stop     <= j_early_stop;
                        dec_crc_mode       <= j_crc_mode;
                        dec_start          <= 1'b1;

                        hmode              <= HM_RV0_WR;
                        wstate             <= W_START_PULSE;
                    end
                end

                W_START_PULSE: begin
                    wstate <= W_START_CHECK;
                end

                W_START_CHECK: begin
                    if (dm_error || dec_error) begin
                        sub_rst_req <= 1'b1;
                        harq_req    <= 1'b0;
                        hmode       <= HM_NONE;
                        wstate      <= W_ERR_DRAIN;
                    end else if (j_in_beats == 13'd0) begin
                        wstate <= W_OUT_STREAM;
                    end else begin
                        wstate <= W_FEED_STREAM;
                    end
                end

                // Continuous pipelined staging RAM reads -> 8-deep FIFO -> u_dm
                W_FEED_STREAM: begin
                    logic rd_acc;
                    logic rd_rsp;
                    rd_acc = rd_issue && !wrk_ram_waitrequest;
                    rd_rsp = wrk_ram_readdatavalid;

                    if (rd_acc) begin
                        rd_req_idx <= rd_req_idx + 13'd1;
                    end
                    rd_inflight <= rd_inflight + {2'd0, rd_acc} - {2'd0, rd_rsp};

                    if (dm_error || dec_error) begin
                        sub_rst_req <= 1'b1;
                        harq_req    <= 1'b0;
                        hmode       <= HM_NONE;
                        wstate      <= W_ERR_DRAIN;
                    end else begin
                        if (rd_rsp) begin
                            rd_wptr <= rd_wptr + 3'd1;
                        end
                        if (rd_pop) begin
                            rd_rptr     <= rd_rptr + 3'd1;
                            rd_sent_idx <= rd_sent_idx + 13'd1;
                        end
                        rd_cnt <= rd_cnt + {3'd0, rd_rsp} - {3'd0, rd_pop};

                        if (rd_pop && ((rd_sent_idx + 13'd1) == j_in_beats)) begin
                            wstate <= W_OUT_STREAM;
                        end
                    end
                end

                // Wait for decoder completion & stream hard bits -> 4-deep write FIFO -> staging RAM
                W_OUT_STREAM: begin
                    if (dm_error || dec_error) begin
                        sub_rst_req <= 1'b1;
                        harq_req    <= 1'b0;
                        hmode       <= HM_NONE;
                        wstate      <= W_ERR_DRAIN;
                    end else if (dec_done && (j_dst_len == 32'd0)) begin
                        if (!harq_req) begin
                            wrk_done         <= 1'b1;
                            wrk_status       <= dec_converged ? `FEC_STATUS_OK : `FEC_STATUS_DECODE_FAILED;
                            wrk_output_len   <= 32'd0;
                            wrk_crc_result   <= crc_res_val;
                            wrk_actual_iters <= {10'd0, dec_actual_iters};
                            wrk_err_code     <= ERR_NONE;
                            wstate           <= W_IDLE;
                        end else begin
                            pend_status  <= dec_converged ? `FEC_STATUS_OK : `FEC_STATUS_DECODE_FAILED;
                            pend_out_len <= 32'd0;
                            pend_crc_res <= crc_res_val;
                            pend_iters   <= {10'd0, dec_actual_iters};
                            wstate       <= W_WAIT_HARQ_COMMIT;
                        end
                    end else begin
                        if (dec_out_fire && dec_out_last) begin
                            out_last_seen <= 1'b1;
                        end

                        if (wr_push) begin
                            wr_wptr <= wr_wptr + 2'd1;
                        end
                        if (wr_fire) begin
                            wr_rptr    <= wr_rptr + 2'd1;
                            out_wr_idx <= out_wr_idx + 12'd1;
                        end
                        wr_cnt <= wr_cnt + {2'd0, wr_push} - {2'd0, wr_fire};

                        if (dec_out_fire && dec_out_last && !dec_converged) begin
                            if (!harq_req) begin
                                wrk_done         <= 1'b1;
                                wrk_status       <= `FEC_STATUS_DECODE_FAILED;
                                wrk_output_len   <= 32'd0;
                                wrk_crc_result   <= crc_res_val;
                                wrk_actual_iters <= {10'd0, dec_actual_iters};
                                wrk_err_code     <= ERR_NONE;
                                wstate           <= W_IDLE;
                            end else begin
                                pend_status  <= `FEC_STATUS_DECODE_FAILED;
                                pend_out_len <= 32'd0;
                                pend_crc_res <= crc_res_val;
                                pend_iters   <= {10'd0, dec_actual_iters};
                                wstate       <= W_WAIT_HARQ_COMMIT;
                            end
                        end else if (wr_fire && wr_fifo_last[wr_rptr]) begin
                            if (!harq_req) begin
                                wrk_done         <= 1'b1;
                                wrk_status       <= `FEC_STATUS_OK;
                                wrk_output_len   <= j_dst_len;
                                wrk_crc_result   <= crc_res_val;
                                wrk_actual_iters <= {10'd0, dec_actual_iters};
                                wrk_err_code     <= ERR_NONE;
                                wstate           <= W_IDLE;
                            end else begin
                                pend_status  <= `FEC_STATUS_OK;
                                pend_out_len <= j_dst_len;
                                pend_crc_res <= crc_res_val;
                                pend_iters   <= {10'd0, dec_actual_iters};
                                wstate       <= W_WAIT_HARQ_COMMIT;
                            end
                        end
                    end
                end

                // Guarantee HARQ DDR4 writeback is committed before signaling completion
                W_WAIT_HARQ_COMMIT: begin
                    if (!harq_req) begin
                        wrk_done         <= 1'b1;
                        wrk_status       <= pend_status;
                        wrk_output_len   <= pend_out_len;
                        wrk_crc_result   <= pend_crc_res;
                        wrk_actual_iters <= pend_iters;
                        wrk_err_code     <= ERR_NONE;
                        wstate           <= W_IDLE;
                    end
                end

                // Drain any in-flight RAM reads after submodule error before completing
                W_ERR_DRAIN: begin
                    logic [2:0] next_inflight;
                    next_inflight = rd_inflight - {2'd0, wrk_ram_readdatavalid};
                    rd_inflight  <= next_inflight;
                    if (next_inflight == 3'd0) begin
                        wrk_done         <= 1'b1;
                        wrk_status       <= `FEC_STATUS_INVALID;
                        wrk_output_len   <= 32'd0;
                        wrk_crc_result   <= 8'd0;
                        wrk_actual_iters <= 16'd0;
                        wrk_err_code     <= ERR_BAD_LDPC_PARAM;
                        wstate           <= W_IDLE;
                    end
                end

                default: wstate <= W_IDLE;
            endcase
        end
    end

endmodule
