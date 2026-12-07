// SPDX-License-Identifier: GPL-3.0-only
// Pluggable External Encoder Worker: fec_avmm_engine <-> nr_ldpc_encode_chain (256-bit @ 250 MHz).
//
// Features:
//   - Full 3GPP TS 38.212 CB-mode LDPC encode chain:
//       [Optional CRC-24B] -> [Filler Zero-Pad] -> [BG1/BG2 Z=2..384 LDPC Enc] -> [RateMatch/Interleave]
//   - Pipelined 8-deep Avalon-MM read prefetch FIFO (up to 4 pending reads -> 1 beat/cycle = 8 GB/s!)
//   - Pipelined 4-deep Avalon-MM write FIFO (1 beat/cycle = 8 GB/s + zero waitrequest -> out_ready path!)
//   - Exact tail byte-enable masking so bytes beyond wrk_dst_len are never overwritten
//   - Dedicated local high-fanout synchronous reset FF (`enc_rst_r`)
`timescale 1ns/1ps

`include "fec_protocol.svh"

module fec_ldpc_enc_worker #(
    parameter int RAM_ADDR_W = 18
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    soft_reset,

    // Job interface from fec_avmm_engine / fec_unified_worker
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
    input  logic [255:0]            wrk_ext_words,

    // Completion response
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
    input  logic                    wrk_ram_readdatavalid
);

    localparam logic [15:0] ERR_NONE           = 16'h0000;
    localparam logic [15:0] ERR_BAD_LDPC_PARAM = 16'h0015;
    localparam logic [15:0] ERR_UNSUPPORTED_OP = 16'h0021;

    wire _unused_ok = &{1'b0, wrk_flags[7:3], wrk_flags[1:0], wrk_cb_index, wrk_iter_limit,
                        wrk_early_stop, wrk_abs_cb_id, wrk_harq_id,
                        wrk_ext_words[255:53], wrk_ext_words[31]};

    // -------------------------------------------------------------------------
    // 3GPP TS 38.212 Full NR LDPC Encode Chain + Optional Phase 5A QAM Modulator
    // -------------------------------------------------------------------------
    (* maxfan = 64 *) logic enc_rst_r;
    (* maxfan = 64 *) logic mod_rst_r;
    logic         ch_start;
    logic         ch_bg;
    logic [8:0]   ch_z;
    logic [1:0]   ch_rv;
    logic [3:0]   ch_qm;
    logic [19:0]  ch_e;
    logic [14:0]  ch_ncb;
    logic [13:0]  ch_n_filler;
    logic [7:0]   ch_crc_req;
    logic         ch_in_valid;
    logic         ch_in_ready;
    logic [255:0] ch_in_data;
    logic         ch_out_valid;
    logic         ch_out_ready;
    logic [255:0] ch_out_data;
    logic         ch_out_last;
    logic         ch_busy;
    logic         ch_done;
    logic         ch_error;

    // Phase 5A Fused Gold Scrambler + QAM ci8_t Modulator (0 DSPs)
    logic         mod_start;
    logic         mod_skid_s_valid;
    logic         mod_skid_s_ready;
    logic         mod_in_valid;
    logic         mod_in_ready;
    logic [255:0] mod_in_data;
    logic         mod_in_last;
    logic         mod_out_valid;
    logic         mod_out_ready;
    logic [255:0] mod_out_data;
    logic         mod_out_last;
    logic         mod_busy;
    logic         mod_done;
    logic         mod_error;

    // Latched Phase 5A job parameters
    logic         j_dl_scram_mod;
    logic [30:0]  j_c_init;
    logic [20:0]  j_scram_off;

    always_ff @(posedge clk) begin
        enc_rst_r <= (!rst_n) || soft_reset;
        mod_rst_r <= (!rst_n) || soft_reset;
    end

    nr_ldpc_encode_chain #(
        .DATA_WIDTH            (256),
        .BIT_ORDER_MSB_IN_BYTE (1'b1)
    ) u_chain (
        .clk       (clk),
        .rst       (enc_rst_r),
        .start     (ch_start),
        .basegraph (ch_bg),
        .z         (ch_z),
        .rv        (ch_rv),
        .q_m       (ch_qm),
        .e         (ch_e),
        .ncb       (ch_ncb),
        .n_filler  (ch_n_filler),
        .crc_req   (ch_crc_req),
        .rm_bypass (1'b0),
        .in_valid  (ch_in_valid),
        .in_ready  (ch_in_ready),
        .in_data   (ch_in_data),
        .out_valid (ch_out_valid),
        .out_ready (ch_out_ready),
        .out_data  (ch_out_data),
        .out_last  (ch_out_last),
        .busy      (ch_busy),
        .done      (ch_done),
        .error     (ch_error)
    );

    // 0-bubble registered AXI-Stream skid isolating u_chain -> u_mod at 250 MHz
    assign mod_skid_s_valid = j_dl_scram_mod && ch_out_valid;

    fec_axis_skid #(.DATA_W(256)) u_mod_skid (
        .clk        (clk),
        .rst_n      (rst_n),
        .soft_reset (soft_reset || mod_rst_r),
        .s_valid    (mod_skid_s_valid),
        .s_ready    (mod_skid_s_ready),
        .s_data     (ch_out_data),
        .s_last     (ch_out_last),
        .m_valid    (mod_in_valid),
        .m_ready    (mod_in_ready),
        .m_data     (mod_in_data),
        .m_last     (mod_in_last)
    );

    nr_qam_modulator u_mod (
        .clk          (clk),
        .rst          (mod_rst_r),
        .start        (mod_start),
        .e_bits       (ch_e),
        .q_m          (ch_qm),
        .scram_en     (1'b1),
        .c_init       (j_c_init),
        .scram_offset (j_scram_off),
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

    // -------------------------------------------------------------------------
    // Worker FSM (Pipelined Staging RAM Read & Write Streaming)
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        W_IDLE        = 3'd0,
        W_CHECK_JOB0  = 3'd1,
        W_CHECK_JOB1  = 3'd2,
        W_START_PULSE = 3'd3,
        W_START_CHECK = 3'd4,
        W_FEED_STREAM = 3'd5,
        W_OUT_STREAM  = 3'd6
    } wstate_t;

    wstate_t wstate;
    logic    j_supported_r;

    // Latched job state
    logic [7:0]            j_op_type;
    logic [7:0]            j_cb_mode;
    logic [7:0]            j_crc_req;
    logic [15:0]           j_n_filler;
    logic [7:0]            j_rv;
    logic [7:0]            j_q_m;
    logic [7:0]            j_bg_byte;
    logic [15:0]           j_z_full;
    logic [31:0]           j_e;
    logic [31:0]           j_ncb;
    logic [RAM_ADDR_W-1:0] j_src_addr;
    logic [RAM_ADDR_W-1:0] j_dst_addr;
    logic [31:0]           j_dst_len;
    logic [11:0]           j_in_beats;

    // Pipelined 8-deep Read Prefetch FIFO (up to 4 in-flight reads -> 1 beat/cycle!)
    logic [255:0]          rd_fifo [0:7]; // No sync reset (MLAB/FF friendly)
    logic [2:0]            rd_wptr, rd_rptr;
    logic [3:0]            rd_cnt;        // Entries currently in rd_fifo (0..8)
    logic [2:0]            rd_inflight;   // Outstanding Avalon-MM read responses (0..4)
    logic [11:0]           rd_req_idx;    // Beats requested from staging RAM
    logic [11:0]           rd_sent_idx;   // Beats accepted by u_chain

    // Pipelined 4-deep Write FIFO (1 beat/cycle + breaks waitrequest -> out_ready!)
    logic [255:0]          wr_fifo_data [0:3]; // No sync reset
    logic                  wr_fifo_last [0:3];
    logic [1:0]            wr_wptr, wr_rptr;
    logic [2:0]            wr_cnt;        // Entries currently in wr_fifo (0..4)
    logic [11:0]           out_wr_idx;    // Beats written to staging RAM
    logic                  out_last_seen; // Final beat accepted from u_chain

    // Support check (registered in W_CHECK_JOB0 -> W_CHECK_JOB1)
    logic [31:0] n_short_bits;
    logic        qm_supported;
    logic        job_supported;

    always_comb begin
        if (j_bg_byte == 8'd1) begin
            n_short_bits = ({16'd0, j_z_full} << 6) + ({16'd0, j_z_full} << 1);
        end else begin
            n_short_bits = ({16'd0, j_z_full} << 5) + ({16'd0, j_z_full} << 4) + ({16'd0, j_z_full} << 1);
        end
        qm_supported  = j_dl_scram_mod
                        ? ((j_q_m == 8'd2) || (j_q_m == 8'd4) || (j_q_m == 8'd6) || (j_q_m == 8'd8))
                        : ((j_q_m == 8'd1) || (j_q_m == 8'd2) || (j_q_m == 8'd4) ||
                           (j_q_m == 8'd6) || (j_q_m == 8'd8));
        job_supported = (j_op_type == `FEC_OP_LDPC_ENCODE) &&
                        (j_cb_mode == `FEC_CB_MODE_CB)     &&
                        ((j_crc_req == `FEC_CRC_NONE) || (j_crc_req == `FEC_CRC_ATTACH_24B)) &&
                        (j_rv      <= 8'd3)                &&
                        qm_supported                       &&
                        ((j_bg_byte == 8'd1) || (j_bg_byte == 8'd2)) &&
                        (j_z_full  <= 16'd384)             &&
                        (j_e       != 32'd0)               &&
                        (j_e       <= 32'h000F_FFFF)       &&
                        (j_ncb     <= n_short_bits);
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

    // Pipelined handshakes
    logic rd_issue;
    logic rd_pop;
    logic wr_push;
    logic wr_fire;

    assign rd_issue = (wstate == W_FEED_STREAM) &&
                      (rd_req_idx < j_in_beats) &&
                      (rd_inflight < 3'd6) &&
                      (({1'b0, rd_cnt} + {2'd0, rd_inflight}) < 5'd8);
    assign ch_in_valid = (wstate == W_FEED_STREAM) && (rd_cnt != 4'd0);
    assign ch_in_data  = rd_fifo[rd_rptr];
    assign rd_pop      = ch_in_valid && ch_in_ready;

    // Output stream mux: bypass u_mod when j_dl_scram_mod==0, else u_chain -> skid -> u_mod -> wr_fifo
    logic         final_out_valid;
    logic         final_out_ready;
    logic [255:0] final_out_data;
    logic         final_out_last;

    assign final_out_valid = j_dl_scram_mod ? mod_out_valid : ch_out_valid;
    assign final_out_data  = j_dl_scram_mod ? mod_out_data  : ch_out_data;
    assign final_out_last  = j_dl_scram_mod ? mod_out_last  : ch_out_last;
    assign final_out_ready = (wstate == W_OUT_STREAM) && !out_last_seen && (wr_cnt < 3'd4);

    assign ch_out_ready    = j_dl_scram_mod ? mod_skid_s_ready : final_out_ready;
    assign mod_out_ready   = j_dl_scram_mod && final_out_ready;

    assign wr_push = final_out_valid && final_out_ready;
    assign wr_fire = (wstate == W_OUT_STREAM) && (wr_cnt != 3'd0) && !wrk_ram_waitrequest;

    logic wrk_ready_r;
    assign wrk_ready        = wrk_ready_r;
    assign wrk_crc_result   = 8'd0;
    assign wrk_actual_iters = 16'd0;

    always_comb begin
        wrk_ram_address    = '0;
        wrk_ram_read       = 1'b0;
        wrk_ram_write      = 1'b0;
        wrk_ram_byteenable = 32'hFFFF_FFFF;
        wrk_ram_writedata  = 256'd0;

        if (rd_issue) begin
            wrk_ram_address = RAM_ADDR_W'({{(32-RAM_ADDR_W){1'b0}}, j_src_addr} + ({20'd0, rd_req_idx} << 5));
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
            wr_fifo_data[wr_wptr] <= final_out_data;
            wr_fifo_last[wr_wptr] <= final_out_last;
        end
    end

    // -------------------------------------------------------------------------
    // Main Sequential Logic
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if ((!rst_n) || soft_reset || enc_rst_r) begin
            wstate         <= W_IDLE;
            j_supported_r  <= 1'b0;
            ch_start       <= 1'b0;
            mod_start      <= 1'b0;
            ch_bg          <= 1'b1;
            ch_z           <= 9'd2;
            ch_rv          <= 2'd0;
            ch_qm          <= 4'd1;
            ch_e           <= 20'd0;
            ch_ncb         <= 15'd0;
            ch_n_filler    <= 14'd0;
            ch_crc_req     <= 8'd0;
            j_dl_scram_mod <= 1'b0;
            j_c_init       <= 31'd0;
            j_scram_off    <= 21'd0;
            j_op_type      <= 8'd0;
            j_cb_mode      <= 8'd0;
            j_crc_req      <= 8'd0;
            j_n_filler     <= 16'd0;
            j_rv           <= 8'd0;
            j_q_m          <= 8'd0;
            j_bg_byte      <= 8'd1;
            j_z_full       <= 16'd2;
            j_e            <= 32'd0;
            j_ncb          <= 32'd0;
            j_src_addr     <= '0;
            j_dst_addr     <= '0;
            j_dst_len      <= 32'd0;
            j_in_beats     <= 12'd0;
            rd_wptr        <= 3'd0;
            rd_rptr        <= 3'd0;
            rd_cnt         <= 4'd0;
            rd_inflight    <= 3'd0;
            rd_req_idx     <= 12'd0;
            rd_sent_idx    <= 12'd0;
            wr_wptr        <= 2'd0;
            wr_rptr        <= 2'd0;
            wr_cnt         <= 3'd0;
            out_wr_idx     <= 12'd0;
            out_last_seen  <= 1'b0;
            wrk_done       <= 1'b0;
            wrk_ready_r    <= 1'b0;
            wrk_status     <= `FEC_STATUS_OK;
            wrk_output_len <= 32'd0;
            wrk_err_code   <= ERR_NONE;
        end else begin
            ch_start    <= 1'b0;
            mod_start   <= 1'b0;
            wrk_done    <= 1'b0;
            wrk_ready_r <= (wstate == W_IDLE) && !(wrk_valid && wrk_ready_r) &&
                           !ch_busy && !mod_busy && !enc_rst_r;

            case (wstate)
                W_IDLE: begin
                    if (wrk_valid && wrk_ready) begin
                        j_op_type      <= wrk_op_type;
                        j_cb_mode      <= wrk_cb_mode;
                        j_crc_req      <= wrk_crc_req;
                        j_n_filler     <= wrk_n_filler;
                        j_rv           <= wrk_rv;
                        j_q_m          <= wrk_q_m;
                        j_bg_byte      <= wrk_bg;
                        j_z_full       <= wrk_z;
                        j_e            <= wrk_e;
                        j_ncb          <= wrk_ncb;
                        j_src_addr     <= wrk_src_addr;
                        j_dst_addr     <= wrk_dst_addr;
                        j_dst_len      <= wrk_dst_len;
                        j_dl_scram_mod <= wrk_flags[2];
                        j_c_init       <= wrk_ext_words[30:0];
                        j_scram_off    <= wrk_ext_words[52:32];
                        j_in_beats     <= 12'((wrk_src_len + 32'd31) >> 5);
                        rd_wptr       <= 3'd0;
                        rd_rptr       <= 3'd0;
                        rd_cnt        <= 4'd0;
                        rd_inflight   <= 3'd0;
                        rd_req_idx    <= 12'd0;
                        rd_sent_idx   <= 12'd0;
                        wr_wptr       <= 2'd0;
                        wr_rptr       <= 2'd0;
                        wr_cnt        <= 3'd0;
                        out_wr_idx    <= 12'd0;
                        out_last_seen <= 1'b0;
                        wstate        <= W_CHECK_JOB0;
                    end
                end

                W_CHECK_JOB0: begin
                    j_supported_r <= job_supported;
                    wstate        <= W_CHECK_JOB1;
                end

                W_CHECK_JOB1: begin
                    if (!j_supported_r) begin
                        wrk_done       <= 1'b1;
                        wrk_status     <= `FEC_STATUS_UNSUPPORTED;
                        wrk_output_len <= 32'd0;
                        wrk_err_code   <= ERR_UNSUPPORTED_OP;
                        wstate         <= W_IDLE;
                    end else begin
                        ch_bg       <= (j_bg_byte == 8'd1);
                        ch_z        <= j_z_full[8:0];
                        ch_rv       <= j_rv[1:0];
                        ch_qm       <= j_q_m[3:0];
                        ch_e        <= j_e[19:0];
                        ch_ncb      <= j_ncb[14:0];
                        ch_n_filler <= j_n_filler[13:0];
                        ch_crc_req  <= j_crc_req;
                        ch_start    <= 1'b1;
                        wstate      <= W_START_PULSE;
                    end
                end

                W_START_PULSE: begin
                    wstate <= W_START_CHECK;
                end

                W_START_CHECK: begin
                    if (ch_error) begin
                        wrk_done       <= 1'b1;
                        wrk_status     <= `FEC_STATUS_INVALID;
                        wrk_output_len <= 32'd0;
                        wrk_err_code   <= ERR_BAD_LDPC_PARAM;
                        wstate         <= W_IDLE;
                    end else begin
                        if (j_dl_scram_mod) begin
                            mod_start <= 1'b1;
                        end
                        if (j_in_beats == 12'd0) begin
                            wstate <= W_OUT_STREAM;
                        end else begin
                            wstate <= W_FEED_STREAM;
                        end
                    end
                end

                // Continuous pipelined staging RAM reads -> 8-deep FIFO -> u_chain
                W_FEED_STREAM: begin
                    logic rd_acc;
                    logic rd_rsp;
                    rd_acc = rd_issue && !wrk_ram_waitrequest;
                    rd_rsp = wrk_ram_readdatavalid;

                    if (rd_acc) begin
                        rd_req_idx <= rd_req_idx + 12'd1;
                    end
                    rd_inflight <= rd_inflight + {2'd0, rd_acc} - {2'd0, rd_rsp};

                    if (rd_rsp) begin
                        rd_wptr <= rd_wptr + 3'd1;
                    end
                    if (rd_pop) begin
                        rd_rptr     <= rd_rptr + 3'd1;
                        rd_sent_idx <= rd_sent_idx + 12'd1;
                    end
                    rd_cnt <= rd_cnt + {3'd0, rd_rsp} - {3'd0, rd_pop};

                    if (rd_pop && ((rd_sent_idx + 12'd1) == j_in_beats)) begin
                        wstate <= W_OUT_STREAM;
                    end
                end

                // Continuous pipelined u_chain output -> 4-deep FIFO -> staging RAM writes
                W_OUT_STREAM: begin
                    if (ch_error || (j_dl_scram_mod && mod_error)) begin
                        wrk_done       <= 1'b1;
                        wrk_status     <= `FEC_STATUS_INVALID;
                        wrk_output_len <= 32'd0;
                        wrk_err_code   <= ERR_BAD_LDPC_PARAM;
                        wstate         <= W_IDLE;
                    end else begin
                        if (wr_push) begin
                            wr_wptr <= wr_wptr + 2'd1;
                            if (final_out_last) begin
                                out_last_seen <= 1'b1;
                            end
                        end
                        if (wr_fire) begin
                            wr_rptr    <= wr_rptr + 2'd1;
                            out_wr_idx <= out_wr_idx + 12'd1;
                        end
                        wr_cnt <= wr_cnt + {2'd0, wr_push} - {2'd0, wr_fire};

                        if (wr_fire && wr_fifo_last[wr_rptr]) begin
                            wrk_done       <= 1'b1;
                            wrk_status     <= `FEC_STATUS_OK;
                            wrk_output_len <= j_dst_len;
                            wrk_err_code   <= ERR_NONE;
                            wstate         <= W_IDLE;
                        end
                    end
                end

                default: wstate <= W_IDLE;
            endcase
        end
    end

endmodule
