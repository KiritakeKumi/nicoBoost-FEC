// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
`include "fec_protocol.svh"

// Protocol transaction shell only. This stub does not implement an FEC datapath.
module fec_queue_shell (
    input  logic                         clk,
    input  logic                         rst,
    input  logic                         descriptor_valid,
    output logic                         descriptor_ready,
    input  logic [`FEC_DESCRIPTOR_BYTES*8-1:0] descriptor_data,
    output logic                         completion_valid,
    input  logic                         completion_ready,
    output logic [`FEC_COMPLETION_BYTES*8-1:0] completion_data
);
    logic [63:0] cookie;
    logic [63:0] src_addr;
    logic [63:0] dst_addr;
    logic [31:0] src_length;
    logic [31:0] dst_length;
    logic [15:0] version;
    logic [7:0] op_type;
    logic [7:0] bg;
    logic [15:0] z;
    logic [7:0] rv;
    logic [31:0] e;
    logic [31:0] ncb;
    logic [15:0] n_filler;
    logic [7:0] q_m;
    logic [7:0] cb_mode;
    logic [7:0] crc_request;
    logic [15:0] iteration_limit;
    logic [7:0] early_stop;
    logic [7:0] flags;
    logic malformed;
    logic capable;

    always_comb begin
        descriptor_ready = !rst && (!completion_valid || completion_ready);
        cookie = descriptor_data[8*`FEC_DESC_COOKIE_OFFSET +: 64];
        version = descriptor_data[8*`FEC_DESC_VERSION_OFFSET +: 16];
        op_type = descriptor_data[8*`FEC_DESC_OP_TYPE_OFFSET +: 8];
        flags = descriptor_data[8*`FEC_DESC_FLAGS_OFFSET +: 8];
        bg = descriptor_data[8*`FEC_DESC_BG_OFFSET +: 8];
        z = descriptor_data[8*`FEC_DESC_Z_OFFSET +: 16];
        rv = descriptor_data[8*`FEC_DESC_RV_OFFSET +: 8];
        e = descriptor_data[8*`FEC_DESC_E_OFFSET +: 32];
        ncb = descriptor_data[8*`FEC_DESC_NCB_OFFSET +: 32];
        n_filler = descriptor_data[8*`FEC_DESC_N_FILLER_OFFSET +: 16];
        q_m = descriptor_data[8*`FEC_DESC_QM_OFFSET +: 8];
        cb_mode = descriptor_data[8*`FEC_DESC_CB_MODE_OFFSET +: 8];
        crc_request = descriptor_data[8*`FEC_DESC_CRC_OFFSET +: 8];
        iteration_limit = descriptor_data[8*`FEC_DESC_ITER_LIMIT_OFFSET +: 16];
        early_stop = descriptor_data[8*`FEC_DESC_EARLY_STOP_OFFSET +: 8];
        src_addr = descriptor_data[8*`FEC_DESC_SRC_ADDR_OFFSET +: 64];
        dst_addr = descriptor_data[8*`FEC_DESC_DST_ADDR_OFFSET +: 64];
        src_length = descriptor_data[8*`FEC_DESC_SRC_LENGTH_OFFSET +: 32];
        dst_length = descriptor_data[8*`FEC_DESC_DST_LENGTH_OFFSET +: 32];
        malformed = descriptor_data[8*`FEC_DESC_MAGIC_OFFSET +: 32] != `FEC_DESCRIPTOR_MAGIC ||
            version != `FEC_PROTOCOL_VERSION || descriptor_data[8*55 +: 8] != 0 ||
            descriptor_data[8*63 +: 8] != 0 || (|descriptor_data[8*80 +: 384]) ||
            (flags & 8'hfc) != 0 || (bg != 1 && bg != 2) || rv > 3 || z == 0 || q_m == 0 || q_m > 8 ||
            cb_mode > 1 || (crc_request != 0 && crc_request != 1 && crc_request != 2 && crc_request != 4) ||
            (early_stop != 0 && early_stop != 1) ||
            n_filler > ncb ||
            src_length > `FEC_MAX_BUFFER_BYTES || dst_length > `FEC_MAX_BUFFER_BYTES ||
            e > (`FEC_MAX_BUFFER_BYTES * 8) ||
            (src_addr[5:0] != 0) || (dst_addr[5:0] != 0) ||
            ((src_length != 0) && src_addr == 0) || ((dst_length != 0) && dst_addr == 0) ||
            (op_type == `FEC_OP_LDPC_DECODE && cb_mode == 0) || e == 0 || ncb == 0 ||
            ncb > ((bg == 1) ? 66 * z : 52 * z) || n_filler > ((bg == 1) ? 22 * z : 10 * z) ||
            e % q_m != 0 ||
            (src_length != ((op_type == `FEC_OP_LDPC_DECODE) ? e : (((bg == 1) ? 22 * z : 10 * z) - n_filler + 7) / 8)) ||
            (dst_length != (((op_type == `FEC_OP_LDPC_DECODE) ? ((bg == 1) ? 22 * z : 10 * z) - n_filler : e) + 7) / 8);
        capable = op_type == `FEC_OP_LDPC_ENCODE && bg inside {8'd1, 8'd2} && z == 16'd2 &&
            rv == 0 && flags == 0 && e > 0 && ncb > 0 && n_filler == 0 && q_m == 1 &&
            cb_mode == 1 && crc_request == 0 && iteration_limit == 0 && early_stop == 0;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            completion_valid <= 1'b0;
            completion_data <= '0;
        end else begin
            if (completion_valid && completion_ready)
                completion_valid <= 1'b0;

            if (descriptor_valid && descriptor_ready) begin
                completion_valid <= 1'b1;
                completion_data <= '0;
                completion_data[8*`FEC_COMP_MAGIC_OFFSET +: 32] <= `FEC_DESCRIPTOR_MAGIC;
                completion_data[8*`FEC_COMP_VERSION_OFFSET +: 16] <= `FEC_PROTOCOL_VERSION;
                completion_data[8*`FEC_COMP_COOKIE_OFFSET +: 64] <= cookie;

                if (malformed || (op_type != `FEC_OP_LDPC_ENCODE && op_type != `FEC_OP_LDPC_DECODE)) begin
                    completion_data[8*`FEC_COMP_STATUS_OFFSET +: 8] <= `FEC_STATUS_INVALID;
                end else if (!capable) begin
                    completion_data[8*`FEC_COMP_STATUS_OFFSET +: 8] <= `FEC_STATUS_UNSUPPORTED;
                end else begin
                    completion_data[8*`FEC_COMP_STATUS_OFFSET +: 8] <= `FEC_STATUS_OK;
                    completion_data[8*`FEC_COMP_OUTPUT_LENGTH_OFFSET +: 32] <= dst_length;
                end
            end
        end
    end
endmodule
