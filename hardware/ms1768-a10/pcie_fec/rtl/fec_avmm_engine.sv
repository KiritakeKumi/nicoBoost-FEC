// SPDX-License-Identifier: GPL-3.0-only
// MS1768 Arria 10 DMA-first Batched FEC Accelerator Engine (Avalon-MM).
//
// Operates on coreclkout_hip (250 MHz):
//   - 32-bit Avalon-MM CSR slave (BAR2 0x100..0x1FF)
//   - 256-bit Avalon-MM master connected to dual-port staging RAM (port s2)
//   - 3-stage pipelined, multiplier-free ABI v1 descriptor validator (<= 3 LUT lvls @ 250 MHz)
//   - Concurrent multi-core dispatch & out-of-order completion drain (supports 4x parallel decode cores)
//   - 2-way staging RAM arbiter (engine vs unified worker) with read-response owner FIFO
//   - Built-in 256-bit payload loopback/copy execution mode (100% testable end-to-end)
//   - Dual-Channel DDR4-2133 HARQ status & telemetry CSRs (0x3C..0x4C) + CTRL[3] HARQ_SCRUB
`timescale 1ns/1ps

`include "fec_protocol.svh"

module fec_avmm_engine #(
    parameter int STAGING_BYTES   = 262144,
    parameter int RAM_ADDR_W      = $clog2(STAGING_BYTES),
    parameter int MAX_BATCH       = 256,
    parameter bit HAS_EXT_WORKER  = 1'b0,
    parameter bit HAS_EXT_DECODER = 1'b0,
    parameter bit HAS_DDR4_HARQ   = 1'b0,
    parameter bit HAS_PHASE5A     = 1'b0,
    parameter bit HAS_PHASE5B     = 1'b0,
    parameter int NUM_DEC_CORES   = 1
) (
    input  logic                    clk,
    input  logic                    rst_n,

    // -------------------------------------------------------------------------
    // BAR2 32-bit Avalon-MM CSR Slave (offset 0x00..0xFF -> BAR2 0x100..0x1FF)
    // -------------------------------------------------------------------------
    input  logic [7:0]              csr_address,
    input  logic                    csr_read,
    input  logic                    csr_write,
    input  logic [3:0]              csr_byteenable,
    input  logic [31:0]             csr_writedata,
    output logic [31:0]             csr_readdata,
    output logic                    csr_readdatavalid,
    output logic                    csr_waitrequest,

    // -------------------------------------------------------------------------
    // 256-bit Avalon-MM Master -> Staging RAM (port s2)
    // -------------------------------------------------------------------------
    output logic [RAM_ADDR_W-1:0]   ram_address,
    output logic                    ram_read,
    output logic                    ram_write,
    output logic [31:0]             ram_byteenable,
    output logic [255:0]            ram_writedata,
    output logic                    ram_burstcount,
    input  logic                    ram_waitrequest,
    input  logic [255:0]            ram_readdata,
    input  logic                    ram_readdatavalid,

    // -------------------------------------------------------------------------
    // Pluggable External FEC Worker Interface (supports parallel multi-core)
    // -------------------------------------------------------------------------
    output logic                    wrk_soft_reset,
    output logic                    harq_scrub_req,
    output logic                    wrk_valid,
    input  logic                    wrk_ready,
    output logic [15:0]             wrk_job_idx,
    output logic [63:0]             wrk_cookie,
    output logic [7:0]              wrk_op_type,
    output logic [7:0]              wrk_flags,
    output logic [7:0]              wrk_bg,
    output logic [15:0]             wrk_z,
    output logic [7:0]              wrk_rv,
    output logic [31:0]             wrk_e,
    output logic [31:0]             wrk_ncb,
    output logic [15:0]             wrk_n_filler,
    output logic [7:0]              wrk_q_m,
    output logic [7:0]              wrk_cb_mode,
    output logic [15:0]             wrk_cb_index,
    output logic [7:0]              wrk_crc_req,
    output logic [15:0]             wrk_iter_limit,
    output logic                    wrk_early_stop,
    output logic [RAM_ADDR_W-1:0]   wrk_src_addr,
    output logic [RAM_ADDR_W-1:0]   wrk_dst_addr,
    output logic [31:0]             wrk_src_len,
    output logic [31:0]             wrk_dst_len,
    output logic [63:0]             wrk_abs_cb_id,
    output logic [63:0]             wrk_harq_id,
    output logic [255:0]            wrk_ext_words,

    input  logic                    wrk_done,
    output logic                    wrk_done_ready,
    input  logic [15:0]             wrk_done_job_idx,
    input  logic [63:0]             wrk_done_cookie,
    input  logic [7:0]              wrk_status,
    input  logic [31:0]             wrk_output_len,
    input  logic [7:0]              wrk_crc_result,
    input  logic [15:0]             wrk_actual_iters,
    input  logic [15:0]             wrk_err_code,
    input  logic [127:0]            wrk_comp_meta,

    // Worker 256-bit staging RAM master signals (arbitrated concurrently with engine)
    input  logic [RAM_ADDR_W-1:0]   wrk_ram_address,
    input  logic                    wrk_ram_read,
    input  logic                    wrk_ram_write,
    input  logic [31:0]             wrk_ram_byteenable,
    input  logic [255:0]            wrk_ram_writedata,
    output logic                    wrk_ram_waitrequest,
    output logic [255:0]            wrk_ram_readdata,
    output logic                    wrk_ram_readdatavalid,

    // Dual-Channel DDR4-2133 & HARQ Telemetry Inputs (synchronized to clk)
    input  logic                    ddr4_top_cal_ok,
    input  logic                    ddr4_top_cal_fail,
    input  logic                    ddr4_bot_cal_ok,
    input  logic                    ddr4_bot_cal_fail,
    input  logic                    ddr4_top_ecc_irq,
    input  logic                    ddr4_bot_ecc_irq,
    input  logic                    harq_scrub_busy,
    input  logic [31:0]             harq_combine_hits,
    input  logic [31:0]             harq_fast_path_hits,
    input  logic [31:0]             harq_ch0_rd_beats,
    input  logic [31:0]             harq_ch1_rd_beats,
    input  logic [31:0]             harq_ch0_wr_beats,
    input  logic [31:0]             harq_ch1_wr_beats,
    input  logic [31:0]             harq_isolation_clears,

    // Activity / status indicator for top-level LEDs or diagnostics
    output logic                    fec_busy,
    output logic                    fec_err
);

    // =========================================================================
    // Constants & CSR Map
    // =========================================================================
    localparam logic [31:0] ENGINE_MAGIC = 32'h4131_3046; // "A10F"
    localparam logic [3:0]  CAP_ABI_VER  = 4'd1;
    localparam logic [3:0]  CAP_FEATURES = {1'b1, HAS_EXT_DECODER, HAS_EXT_WORKER, 1'b1};
    // Bits [9:8] = {HAS_PHASE5B, HAS_PHASE5A}; bits [15:10] = RAM_ADDR_W[5:0]
    localparam logic [5:0]  CAP_LOG2_RAM = RAM_ADDR_W[5:0];
    localparam logic [15:0] CAP_MAX_B    = MAX_BATCH[15:0];
    localparam logic [31:0] CAPABILITIES_VAL = {CAP_MAX_B, CAP_LOG2_RAM, HAS_PHASE5B, HAS_PHASE5A, CAP_FEATURES, CAP_ABI_VER};
    localparam logic [31:0] STAGING_BYTES_U32 = STAGING_BYTES[31:0];

    // Error codes (reported in ERR_CODE CSR and ABI v1 completion error_code)
    localparam logic [15:0] ERR_NONE            = 16'h0000;
    localparam logic [15:0] ERR_BAD_BATCH_CFG   = 16'h0001;
    localparam logic [15:0] ERR_BAD_MAGIC       = 16'h0010;
    localparam logic [15:0] ERR_BAD_VERSION     = 16'h0011;
    localparam logic [15:0] ERR_NONZERO_RESV    = 16'h0012;
    localparam logic [15:0] ERR_BAD_OP_TYPE     = 16'h0013;
    localparam logic [15:0] ERR_BAD_FLAGS_MODE  = 16'h0014;
    localparam logic [15:0] ERR_BAD_LDPC_PARAM  = 16'h0015;
    localparam logic [15:0] ERR_BAD_E_NCB_FILL  = 16'h0016;
    localparam logic [15:0] ERR_BAD_ADDR_LEN    = 16'h0017;
    localparam logic [15:0] ERR_STAGING_OOB     = 16'h0018;
    localparam logic [15:0] ERR_WORKER_FAIL     = 16'h0020;
    localparam logic [15:0] ERR_UNSUPPORTED_OP  = 16'h0021;

    // FSM states (exposed in STATUS[15:8])
    typedef enum logic [3:0] {
        ST_IDLE          = 4'h0,
        ST_DISPATCH      = 4'hC,
        ST_DESC_RD_REQ   = 4'h1,
        ST_DESC_RD_WAIT  = 4'h2,
        ST_DESC_VAL0A    = 4'h3,
        ST_DESC_VAL0B    = 4'hB,
        ST_DESC_VAL1     = 4'hA,
        ST_COPY_RD_REQ   = 4'h4,
        ST_COPY_RD_WAIT  = 4'h5,
        ST_COPY_WR_REQ   = 4'h6,
        ST_WORKER_ISSUE  = 4'h7,
        ST_COMP_WR_REQ   = 4'h9
    } state_t;

    state_t state;

    // Pack an up-to-16-byte ASCII error tag into little-endian byte order for 32-byte error_message
    function automatic logic [255:0] err_code_to_msg(input logic [15:0] code);
        logic [255:0] m;
        begin
            m = 256'd0;
            case (code)
                ERR_NONE:           m = 256'd0;
                ERR_BAD_MAGIC:      m[71:0]  = {8'h43, 8'h49, 8'h47, 8'h41, 8'h4D, 8'h5F, 8'h44, 8'h41, 8'h42}; // "BAD_MAGIC"
                ERR_BAD_VERSION:    m[87:0]  = {8'h4E, 8'h4F, 8'h49, 8'h53, 8'h52, 8'h45, 8'h56, 8'h5F, 8'h44, 8'h41, 8'h42}; // "BAD_VERSION"
                ERR_NONZERO_RESV:   m[95:0]  = {8'h56, 8'h53, 8'h45, 8'h52, 8'h5F, 8'h4F, 8'h52, 8'h45, 8'h5A, 8'h4E, 8'h4F, 8'h4E}; // "NONZERO_RESV"
                ERR_BAD_OP_TYPE:    m[87:0]  = {8'h45, 8'h50, 8'h59, 8'h54, 8'h5F, 8'h50, 8'h4F, 8'h5F, 8'h44, 8'h41, 8'h42}; // "BAD_OP_TYPE"
                ERR_BAD_FLAGS_MODE: m[71:0]  = {8'h45, 8'h44, 8'h4F, 8'h4D, 8'h5F, 8'h47, 8'h4C, 8'h46, 8'h42}; // "BFLG_MODE"
                ERR_BAD_LDPC_PARAM: m[79:0]  = {8'h4D, 8'h52, 8'h50, 8'h5F, 8'h43, 8'h50, 8'h44, 8'h4C, 8'h42, 8'h21}; // "!BLDPC_PRM"
                ERR_BAD_E_NCB_FILL: m[71:0]  = {8'h4C, 8'h49, 8'h46, 8'h5F, 8'h42, 8'h43, 8'h4E, 8'h5F, 8'h45}; // "E_NCB_FIL"
                ERR_BAD_ADDR_LEN:   m[95:0]  = {8'h4E, 8'h45, 8'h4C, 8'h5F, 8'h52, 8'h44, 8'h44, 8'h41, 8'h5F, 8'h44, 8'h41, 8'h42}; // "BAD_ADDR_LEN"
                ERR_STAGING_OOB:    m[87:0]  = {8'h42, 8'h4F, 8'h4F, 8'h5F, 8'h47, 8'h4E, 8'h49, 8'h47, 8'h41, 8'h54, 8'h53}; // "STAGING_OOB"
                ERR_UNSUPPORTED_OP: m[87:0]  = {8'h44, 8'h45, 8'h54, 8'h52, 8'h4F, 8'h50, 8'h50, 8'h55, 8'h53, 8'h4E, 8'h55}; // "UNSUPPORTED"
                default:            m[79:0]  = {8'h52, 8'h52, 8'h45, 8'h5F, 8'h52, 8'h45, 8'h4B, 8'h52, 8'h4F, 8'h57}; // "WORKER_ERR"
            endcase
            err_code_to_msg = m;
        end
    endfunction

    // =========================================================================
    // CSR Registers
    // =========================================================================
    logic        ctrl_loopback;
    logic        status_done;
    logic        status_err;
    logic [31:0] desc_base_off;
    logic [31:0] comp_base_off;
    logic [31:0] batch_count;
    logic [31:0] completed_count;
    logic [63:0] total_ops;
    logic [31:0] batch_cycles;
    logic [31:0] last_batch_cycles;
    logic [15:0] err_code;
    logic [31:0] invalid_desc_count;

    // Active batch & parallel in-flight tracking
    logic [15:0] issue_idx;
    logic [15:0] beat_idx;
    logic [7:0]  inflight_cnt;
    logic        desc_pending; // Validated descriptor waiting for wrk_ready across comp drain

    // Latched ABI v1 descriptor fields
    logic [31:0] d_magic;
    logic [15:0] d_version;
    logic [7:0]  d_op_type;
    logic [7:0]  d_flags;
    logic [63:0] d_cookie;
    logic [63:0] d_src_addr;
    logic [63:0] d_dst_addr;
    logic [31:0] d_src_len;
    logic [31:0] d_dst_len;
    logic [7:0]  d_bg;
    logic [15:0] d_z;
    logic [7:0]  d_rv;
    logic [31:0] d_e;
    logic [31:0] d_ncb;
    logic [15:0] d_n_filler;
    logic [7:0]  d_q_m;
    logic [7:0]  d_res_mode;
    logic [7:0]  d_cb_mode;
    logic [15:0] d_cb_index;
    logic [7:0]  d_crc_req;
    logic [15:0] d_iter_limit;
    logic [7:0]  d_early_stop;
    logic [7:0]  d_res_early;
    logic [63:0] d_abs_cb_id;
    logic [63:0] d_harq_id;
    // Phase 5 ABI v1.1 extension words (descriptor bytes 80..111) + reserved range flags
    logic [31:0] d_ext_w0; // bytes 80..83
    logic [31:0] d_ext_w1; // bytes 84..87
    logic [31:0] d_ext_w2; // bytes 88..91
    logic [31:0] d_ext_w3; // bytes 92..95
    logic [31:0] d_ext_w4; // bytes 96..99
    logic [31:0] d_ext_w5; // bytes 100..103
    logic [31:0] d_ext_w6; // bytes 104..107
    logic [31:0] d_ext_w7; // bytes 108..111
    logic        d_ext_w01_nz;
    logic        d_ext_w23_nz;
    logic        d_ext_w47_nz;
    logic        d_res_tail_nz;

    // Copy/loopback datapath registers
    logic [15:0]  copy_total_beats;
    logic [255:0] copy_buf;
    logic         copy_zero_beat;

    // Completion fields to write back (64 B = 2 beats)
    logic [15:0]  c_job_idx;
    logic [63:0]  c_cookie;
    logic [7:0]   c_status;
    logic [31:0]  c_output_len;
    logic [7:0]   c_crc_result;
    logic [15:0]  c_actual_iters;
    logic [15:0]  c_err_code;
    logic [127:0] c_comp_meta;

    // =========================================================================
    // 3-Stage Pipelined, Multiplier-Free ABI v1.1 Descriptor Validator (<= 4 LUT lvls)
    //   VAL0A: shift-add k_bits & ncb_max, mod partial sums (s3/s5/s7), OOB, early checks
    //   VAL0B: finish mod_qm, subtract n_filler & 24b, compute exp_src/dst for OP 1..4
    //   VAL1 : final length / alignment / OOB comparison & dispatch
    // =========================================================================
    logic [31:0]  v0a_k_bits;
    logic [31:0]  v0a_ncb_max;
    logic [5:0]   v0a_s3;
    logic [6:0]   v0a_s5;
    logic [6:0]   v0a_s7;
    logic [63:0]  v0a_staging_u64;
    logic         v0a_src_oob;
    logic         v0a_dst_oob;
    logic [15:0]  v0a_early_err;

    logic [31:0]  r_v0a_k_bits;
    logic [31:0]  r_v0a_k_p7;
    logic [31:0]  r_v0a_k_m17;
    logic [31:0]  r_v0a_k_m24;
    logic         r_v0a_k_ge24;
    logic [31:0]  r_v0a_ncb_max;
    logic [5:0]   r_v0a_s3;
    logic [6:0]   r_v0a_s5;
    logic [6:0]   r_v0a_s7;
    logic         r_val_src_oob;
    logic         r_val_dst_oob;
    logic [15:0]  r_val_early_err;

    logic [31:0]  v0b_k_bytes;
    logic [31:0]  v0b_k_m24_bytes;
    logic         v0b_e_mod_ok;
    logic         v0b_crc_len_ok;
    logic         v0b_e_ncb_ok;
    logic [31:0]  v0b_exp_src;
    logic [31:0]  v0b_exp_dst;
    logic         v0b_dst_x3_mode;
    logic         v0b_dst_x3_ok;

    logic [31:0]  r_val_exp_src;
    logic [31:0]  r_val_exp_dst;
    logic         r_val_e_ncb_ok;
    logic         r_val_dst_x3_mode;
    logic         r_val_dst_x3_ok;

    logic         val_ok;
    logic [15:0]  val_err;

    always_comb begin
        logic [31:0] z32;
        logic        is_enc, is_dec, is_prec, is_rxfe;
        logic        is_enc_mod;
        logic        is_rx_byp, is_rx_eq, is_rx_dmrs;
        logic        qm_even_ok;
        logic        ports_124_ok;
        logic        resv_bad;

        z32 = {16'd0, d_z};
        v0a_staging_u64 = {32'd0, STAGING_BYTES_U32};
        // Multiplier-free shift-add: 22=16+4+2, 10=8+2, 66=64+2, 52=32+16+4
        if (d_bg == 8'd1) begin
            v0a_k_bits  = (z32 << 4) + (z32 << 2) + (z32 << 1);
            v0a_ncb_max = (z32 << 6) + (z32 << 1);
        end else begin
            v0a_k_bits  = (z32 << 3) + (z32 << 1);
            v0a_ncb_max = (z32 << 5) + (z32 << 4) + (z32 << 2);
        end

        // Stage 1 of pipelined E % q_m (partial sums only -> <= 3 LUT levels!)
        v0a_s3 = {4'd0, d_e[1:0]}   + {4'd0, d_e[3:2]}   + {4'd0, d_e[5:4]}   + {4'd0, d_e[7:6]}
               + {4'd0, d_e[9:8]}   + {4'd0, d_e[11:10]} + {4'd0, d_e[13:12]} + {4'd0, d_e[15:14]}
               + {4'd0, d_e[17:16]} + {4'd0, d_e[19:18]} + {4'd0, d_e[21:20]} + {4'd0, d_e[23:22]}
               + {4'd0, d_e[25:24]} + {4'd0, d_e[27:26]} + {4'd0, d_e[29:28]} + {4'd0, d_e[31:30]};
        v0a_s5 = {3'd0, d_e[3:0]}   + {3'd0, d_e[7:4]}   + {3'd0, d_e[11:8]}  + {3'd0, d_e[15:12]}
               + {3'd0, d_e[19:16]} + {3'd0, d_e[23:20]} + {3'd0, d_e[27:24]} + {3'd0, d_e[31:28]};
        v0a_s7 = {4'd0, d_e[2:0]}   + {4'd0, d_e[5:3]}   + {4'd0, d_e[8:6]}   + {4'd0, d_e[11:9]}
               + {4'd0, d_e[14:12]} + {4'd0, d_e[17:15]} + {4'd0, d_e[20:18]} + {4'd0, d_e[23:21]}
               + {4'd0, d_e[26:24]} + {4'd0, d_e[29:27]} + {5'd0, d_e[31:30]};

        v0a_src_oob  = (d_src_addr > v0a_staging_u64) ||
                       ((v0a_staging_u64 - d_src_addr) < {32'd0, d_src_len});
        v0a_dst_oob  = (d_dst_addr > v0a_staging_u64) ||
                       ((v0a_staging_u64 - d_dst_addr) < {32'd0, d_dst_len});

        is_enc       = (d_op_type == `FEC_OP_LDPC_ENCODE);
        is_dec       = (d_op_type == `FEC_OP_LDPC_DECODE);
        is_prec      = (d_op_type == `FEC_OP_PDSCH_PRECODE);
        is_rxfe      = (d_op_type == `FEC_OP_PUSCH_RX_FE);
        is_enc_mod   = is_enc && d_flags[2];
        is_rx_byp    = is_rxfe && (d_flags == `FEC_FLAG_UL_BYPASS_EQ);
        is_rx_eq     = is_rxfe && (d_flags == `FEC_FLAG_UL_DO_EQ);
        is_rx_dmrs   = is_rxfe && (d_flags == `FEC_FLAG_UL_DO_DMRS_CE);
        qm_even_ok   = (d_q_m == 8'd2) || (d_q_m == 8'd4) || (d_q_m == 8'd6) || (d_q_m == 8'd8);
        ports_124_ok = (d_z[7:0] == 8'd1) || (d_z[7:0] == 8'd2) || (d_z[7:0] == 8'd4);

        resv_bad = (d_res_mode != 8'd0) || (d_res_early != 8'd0) || d_res_tail_nz ||
                   (((is_enc && !d_flags[2]) || is_dec) && (d_ext_w01_nz || d_ext_w23_nz || d_ext_w47_nz)) ||
                   (is_enc_mod && (d_ext_w23_nz || d_ext_w47_nz));

        v0a_early_err = ERR_NONE;
        if (d_magic != `FEC_DESCRIPTOR_MAGIC) begin
            v0a_early_err = ERR_BAD_MAGIC;
        end else if (d_version != `FEC_PROTOCOL_VERSION) begin
            v0a_early_err = ERR_BAD_VERSION;
        end else if (!(is_enc || is_dec || is_prec || is_rxfe)) begin
            v0a_early_err = ERR_BAD_OP_TYPE;
        end else if (resv_bad) begin
            v0a_early_err = ERR_NONZERO_RESV;
        end else if (is_enc) begin
            if (((d_flags & 8'hF8) != 8'd0) ||
                ((d_crc_req != `FEC_CRC_NONE) && (d_crc_req != `FEC_CRC_ATTACH_24B) &&
                 (d_crc_req != `FEC_CRC_CHECK_24B) && (d_crc_req != `FEC_CRC_DROP_24B)) ||
                (d_early_stop > 8'd1) ||
                (d_cb_mode > 8'd1) ||
                (is_enc_mod && (d_cb_mode != `FEC_CB_MODE_CB))) begin
                v0a_early_err = ERR_BAD_FLAGS_MODE;
            end else if (is_enc_mod && !HAS_PHASE5A) begin
                v0a_early_err = ERR_UNSUPPORTED_OP;
            end else if (((d_bg != 8'd1) && (d_bg != 8'd2)) ||
                         (d_z == 16'd0) ||
                         (d_rv > 8'd3) ||
                         (d_q_m < 8'd1) || (d_q_m > 8'd8) ||
                         (is_enc_mod && !qm_even_ok)) begin
                v0a_early_err = ERR_BAD_LDPC_PARAM;
            end
        end else if (is_dec) begin
            if (((d_flags & 8'hFC) != 8'd0) ||
                ((d_crc_req != `FEC_CRC_NONE) && (d_crc_req != `FEC_CRC_ATTACH_24B) &&
                 (d_crc_req != `FEC_CRC_CHECK_24B) && (d_crc_req != `FEC_CRC_DROP_24B)) ||
                (d_early_stop > 8'd1) ||
                (d_cb_mode != `FEC_CB_MODE_CB)) begin
                v0a_early_err = ERR_BAD_FLAGS_MODE;
            end else if (((d_bg != 8'd1) && (d_bg != 8'd2)) ||
                         (d_z == 16'd0) ||
                         (d_rv > 8'd3) ||
                         (d_q_m < 8'd1) || (d_q_m > 8'd8)) begin
                v0a_early_err = ERR_BAD_LDPC_PARAM;
            end
        end else if (is_prec) begin
            if (d_flags != 8'd0) begin
                v0a_early_err = ERR_BAD_FLAGS_MODE;
            end else if (!HAS_PHASE5B) begin
                v0a_early_err = ERR_UNSUPPORTED_OP;
            end else if (((d_bg != 8'd1) && (d_bg != 8'd2)) ||
                         !ports_124_ok ||
                         (d_z[15:8] != 8'd0)) begin
                v0a_early_err = ERR_BAD_LDPC_PARAM;
            end
        end else begin // is_rxfe (FEC_OP_PUSCH_RX_FE)
            if (!(is_rx_byp || is_rx_eq || is_rx_dmrs)) begin
                v0a_early_err = ERR_BAD_FLAGS_MODE;
            end else if ((is_rx_byp && !HAS_PHASE5A) ||
                         (is_rx_eq && !(HAS_PHASE5A && HAS_PHASE5B)) ||
                         (is_rx_dmrs && !HAS_PHASE5B)) begin
                v0a_early_err = ERR_UNSUPPORTED_OP;
            end else if (is_rx_byp) begin
                if (d_cb_mode > 8'd1) begin
                    v0a_early_err = ERR_BAD_FLAGS_MODE;
                end else if (!qm_even_ok) begin
                    v0a_early_err = ERR_BAD_LDPC_PARAM;
                end
            end else if (is_rx_eq) begin
                if (d_cb_mode > 8'd1) begin
                    v0a_early_err = ERR_BAD_FLAGS_MODE;
                end else if (!qm_even_ok ||
                             !(((d_bg == 8'd1) && ports_124_ok) ||
                               ((d_bg == 8'd2) && ((d_z[7:0] == 8'd2) || (d_z[7:0] == 8'd4))))) begin
                    v0a_early_err = ERR_BAD_LDPC_PARAM;
                end
            end else begin // is_rx_dmrs
                if (((d_bg != 8'd1) && (d_bg != 8'd2)) ||
                    !ports_124_ok ||
                    (d_z[15:8] != 8'd0)) begin
                    v0a_early_err = ERR_BAD_LDPC_PARAM;
                end
            end
        end
    end

    always_comb begin
        logic [3:0]  s3b;
        logic [4:0]  s5b;
        logic [4:0]  s7b;
        logic        mod3_z, mod5_z, mod7_z;
        logic        is_enc_attach24;
        logic        is_dec_check24;
        logic        is_dec_drop24;
        logic        need_24b;
        logic [31:0] re_x_qm;
        logic [31:0] prb_x24;
        logic [31:0] dmrs_src;
        logic [31:0] dst_x3;

        // Stage 2 of pipelined E % q_m (<= 3 LUT levels!)
        s3b    = {2'd0, r_v0a_s3[1:0]} + {2'd0, r_v0a_s3[3:2]} + {2'd0, r_v0a_s3[5:4]};
        mod3_z = (s3b == 4'd0) || (s3b == 4'd3) || (s3b == 4'd6) || (s3b == 4'd9);
        s5b    = {1'b0, r_v0a_s5[3:0]} + {2'd0, r_v0a_s5[6:4]};
        mod5_z = (s5b == 5'd0) || (s5b == 5'd5) || (s5b == 5'd10) || (s5b == 5'd15) || (s5b == 5'd20);
        s7b    = {2'd0, r_v0a_s7[2:0]} + {2'd0, r_v0a_s7[5:3]} + {4'd0, r_v0a_s7[6]};
        mod7_z = (s7b == 5'd0) || (s7b == 5'd7) || (s7b == 5'd14);

        case (d_q_m)
            8'd1:    v0b_e_mod_ok = 1'b1;
            8'd2:    v0b_e_mod_ok = (d_e[0] == 1'b0);
            8'd3:    v0b_e_mod_ok = mod3_z;
            8'd4:    v0b_e_mod_ok = (d_e[1:0] == 2'b00);
            8'd5:    v0b_e_mod_ok = mod5_z;
            8'd6:    v0b_e_mod_ok = (d_e[0] == 1'b0) && mod3_z;
            8'd7:    v0b_e_mod_ok = mod7_z;
            8'd8:    v0b_e_mod_ok = (d_e[2:0] == 3'b000);
            default: v0b_e_mod_ok = 1'b0;
        endcase

        // Single-stage parallel subtractors (replaces 3 cascaded 32-bit adders!)
        v0b_k_bytes     = (r_v0a_k_p7  - {16'd0, d_n_filler}) >> 3;
        v0b_k_m24_bytes = (r_v0a_k_m17 - {16'd0, d_n_filler}) >> 3;

        is_enc_attach24 = (d_op_type == `FEC_OP_LDPC_ENCODE) && (d_crc_req == `FEC_CRC_ATTACH_24B);
        is_dec_check24  = (d_op_type == `FEC_OP_LDPC_DECODE) && (d_crc_req == `FEC_CRC_CHECK_24B);
        is_dec_drop24   = (d_op_type == `FEC_OP_LDPC_DECODE) && (d_crc_req == `FEC_CRC_DROP_24B);
        need_24b        = is_enc_attach24 || is_dec_check24 || is_dec_drop24;
        v0b_crc_len_ok  = !need_24b || (r_v0a_k_ge24 && ({16'd0, d_n_filler} <= r_v0a_k_m24));

        // Phase 5 multiplier-free length helpers
        case (d_q_m)
            8'd2:    re_x_qm = d_e << 1;
            8'd4:    re_x_qm = d_e << 2;
            8'd6:    re_x_qm = (d_e << 2) + (d_e << 1);
            8'd8:    re_x_qm = d_e << 3;
            default: re_x_qm = 32'd0;
        endcase
        prb_x24  = (d_e << 4) + (d_e << 3); // 24 * nof_prb
        dmrs_src = (d_z[7:0] == 8'd4) ? (prb_x24 << 2) :
                   (d_z[7:0] == 8'd2) ? (prb_x24 << 1) : prb_x24;
        dst_x3   = d_dst_len + (d_dst_len << 1);

        v0b_dst_x3_mode = 1'b0;
        v0b_dst_x3_ok   = (dst_x3 == d_e);

        if (d_op_type == `FEC_OP_PDSCH_PRECODE) begin
            v0b_e_ncb_ok = (d_e != 32'd0) && (d_e <= 32'd32768);
            v0b_exp_src  = (d_bg == 8'd2) ? (d_e << 2) : (d_e << 1);
            v0b_exp_dst  = (d_z[7:0] == 8'd4) ? (d_e << 4) :
                           (d_z[7:0] == 8'd2) ? (d_e << 3) : (d_e << 2);
        end else if (d_op_type == `FEC_OP_PUSCH_RX_FE) begin
            if (d_flags == `FEC_FLAG_UL_BYPASS_EQ) begin
                v0b_e_ncb_ok = (d_e != 32'd0) && (d_e <= 32'd32768);
                v0b_exp_src  = d_e << 3;
                v0b_exp_dst  = re_x_qm;
            end else if (d_flags == `FEC_FLAG_UL_DO_EQ) begin
                v0b_e_ncb_ok = (d_e != 32'd0) && (d_e <= 32'd32768);
                if (d_bg == 8'd2) begin
                    // (1+2)*P*4 = 12*P: P=2 -> 24, P=4 -> 48
                    v0b_exp_src = (d_z[7:0] == 8'd4) ? ((d_e << 5) + (d_e << 4))
                                                     : ((d_e << 4) + (d_e << 3));
                    v0b_exp_dst = re_x_qm << 1;
                end else begin
                    // (1+1)*P*4 = 8*P: P=1 -> 8, P=2 -> 16, P=4 -> 32
                    v0b_exp_src = (d_z[7:0] == 8'd4) ? (d_e << 5) :
                                  (d_z[7:0] == 8'd2) ? (d_e << 4) : (d_e << 3);
                    v0b_exp_dst = re_x_qm;
                end
            end else begin // FEC_FLAG_UL_DO_DMRS_CE
                v0b_e_ncb_ok = (d_e != 32'd0) && (d_e <= 32'd275);
                v0b_exp_src  = dmrs_src;
                v0b_exp_dst  = (d_bg == 8'd2) ? (dmrs_src << 2) : (dmrs_src << 1);
            end
        end else begin
            v0b_exp_src = (d_op_type == `FEC_OP_LDPC_DECODE) ? d_e :
                          (is_enc_attach24 ? v0b_k_m24_bytes : v0b_k_bytes);
            if (d_op_type == `FEC_OP_LDPC_DECODE) begin
                v0b_exp_dst = is_dec_drop24 ? v0b_k_m24_bytes : v0b_k_bytes;
            end else if (d_flags[2]) begin
                // Phase 5A DL_SCRAM_MOD: dst_length == 2 * (e / q_m)
                case (d_q_m)
                    8'd2:    v0b_exp_dst = d_e;
                    8'd4:    v0b_exp_dst = d_e >> 1;
                    8'd6: begin
                        v0b_exp_dst     = d_dst_len;
                        v0b_dst_x3_mode = 1'b1;
                    end
                    8'd8:    v0b_exp_dst = d_e >> 2;
                    default: v0b_exp_dst = 32'd0;
                endcase
            end else begin
                v0b_exp_dst = (d_e + 32'd7) >> 3;
            end

            v0b_e_ncb_ok = (d_e != 32'd0) &&
                           (d_e <= (`FEC_MAX_BUFFER_BYTES * 32'd8)) &&
                           v0b_e_mod_ok &&
                           v0b_crc_len_ok &&
                           (d_ncb != 32'd0) && (d_ncb <= r_v0a_ncb_max) &&
                           ({16'd0, d_n_filler} <= d_ncb) && ({16'd0, d_n_filler} <= r_v0a_k_bits);
        end
    end

    always_comb begin
        logic dst_len_match;
        dst_len_match = r_val_dst_x3_mode ? r_val_dst_x3_ok : (d_dst_len == r_val_exp_dst);

        val_ok  = 1'b0;
        val_err = ERR_NONE;
        if (r_val_early_err != ERR_NONE) begin
            val_err = r_val_early_err;
        end else if (!r_val_e_ncb_ok) begin
            val_err = ERR_BAD_E_NCB_FILL;
        end else if ((d_src_len != r_val_exp_src) ||
                     !dst_len_match ||
                     (d_src_len > `FEC_MAX_BUFFER_BYTES) ||
                     (d_dst_len > `FEC_MAX_BUFFER_BYTES) ||
                     (d_src_addr[5:0] != 6'd0) || ((d_src_len != 32'd0) && (d_src_addr == 64'd0)) ||
                     (d_dst_addr[5:0] != 6'd0) || ((d_dst_len != 32'd0) && (d_dst_addr == 64'd0))) begin
            val_err = ERR_BAD_ADDR_LEN;
        end else if (r_val_src_oob || r_val_dst_oob) begin
            val_err = ERR_STAGING_OOB;
        end else begin
            val_ok  = 1'b1;
            val_err = ERR_NONE;
        end
    end

    // Batch configuration check (registered continuously to keep START_BATCH 1 FF deep)
    logic        batch_cfg_ok;
    logic        batch_cfg_ok_r;
    logic [33:0] desc_end_off;
    logic [33:0] comp_end_off;

    always_comb begin
        desc_end_off = {2'd0, desc_base_off} + ({18'd0, batch_count[15:0]} << 7); // * 128 B
        comp_end_off = {2'd0, comp_base_off} + ({18'd0, batch_count[15:0]} << 6); // *  64 B
        batch_cfg_ok = (batch_count != 32'd0) &&
                       (batch_count <= MAX_BATCH[31:0]) &&
                       (desc_base_off[4:0] == 5'd0) &&
                       (comp_base_off[4:0] == 5'd0) &&
                       (desc_end_off <= {2'd0, STAGING_BYTES_U32}) &&
                       (comp_end_off <= {2'd0, STAGING_BYTES_U32});
    end

    // =========================================================================
    // CSR Write Decode & Read Mux (0-wait-state, 1-cycle read latency)
    // =========================================================================
    logic csr_wr_ctrl_start;
    logic csr_wr_ctrl_reset;
    logic csr_wr_ctrl_scrub;
    logic [31:0] csr_rdata_next;

    assign csr_waitrequest   = 1'b0;
    assign csr_wr_ctrl_start = csr_write && (csr_address[7:2] == 6'h02) && csr_byteenable[0] && csr_writedata[0];
    assign csr_wr_ctrl_reset = csr_write && (csr_address[7:2] == 6'h02) && csr_byteenable[0] && csr_writedata[1];
    assign csr_wr_ctrl_scrub = csr_write && (csr_address[7:2] == 6'h02) && csr_byteenable[0] && csr_writedata[3];

    always_comb begin
        case (csr_address[7:2])
            6'h00: csr_rdata_next = ENGINE_MAGIC;
            6'h01: csr_rdata_next = CAPABILITIES_VAL;
            6'h02: csr_rdata_next = {29'd0, ctrl_loopback, 2'b00};
            6'h03: csr_rdata_next = {16'd0, 4'd0, state, 5'd0, status_err, status_done, (state != ST_IDLE)};
            6'h04: csr_rdata_next = desc_base_off;
            6'h05: csr_rdata_next = comp_base_off;
            6'h06: csr_rdata_next = batch_count;
            6'h07: csr_rdata_next = completed_count;
            6'h08: csr_rdata_next = total_ops[31:0];
            6'h09: csr_rdata_next = total_ops[63:32];
            6'h0A: csr_rdata_next = last_batch_cycles;
            6'h0B: csr_rdata_next = {16'd0, err_code};
            6'h0C: csr_rdata_next = invalid_desc_count;
            6'h0D: csr_rdata_next = {16'd0, `FEC_CSR_ABI_VERSION};
            6'h0E: csr_rdata_next = STAGING_BYTES_U32;
            // 0x3C: HARQ_DDR4_STATUS
            6'h0F: csr_rdata_next = {
                harq_combine_hits[15:0],
                NUM_DEC_CORES[7:0],
                ddr4_bot_ecc_irq,
                ddr4_top_ecc_irq,
                HAS_DDR4_HARQ,
                !harq_scrub_busy,
                ddr4_bot_cal_fail,
                ddr4_bot_cal_ok,
                ddr4_top_cal_fail,
                ddr4_top_cal_ok
            };
            // 0x40..0x4C: HARQ DDR4 Telemetry Counters
            6'h10: csr_rdata_next = harq_fast_path_hits;
            6'h11: csr_rdata_next = {harq_ch0_wr_beats[15:0], harq_ch0_rd_beats[15:0]};
            6'h12: csr_rdata_next = {harq_ch1_wr_beats[15:0], harq_ch1_rd_beats[15:0]};
            6'h13: csr_rdata_next = harq_isolation_clears;
            default: csr_rdata_next = 32'd0;
        endcase
    end

    function automatic logic [31:0] apply_be32(
        input logic [31:0] cur_val,
        input logic [31:0] wr_val,
        input logic [3:0]  be
    );
        logic [31:0] res;
        begin
            res[7:0]   = be[0] ? wr_val[7:0]   : cur_val[7:0];
            res[15:8]  = be[1] ? wr_val[15:8]  : cur_val[15:8];
            res[23:16] = be[2] ? wr_val[23:16] : cur_val[23:16];
            res[31:24] = be[3] ? wr_val[31:24] : cur_val[31:24];
            apply_be32 = res;
        end
    endfunction

    // =========================================================================
    // 256-bit Concurrent 2-Way Staging RAM Arbiter (Engine vs Parallel Workers)
    // =========================================================================
    logic [RAM_ADDR_W-1:0] eng_ram_address;
    logic                  eng_ram_read;
    logic                  eng_ram_write;
    logic [31:0]           eng_ram_byteenable;
    logic [255:0]          eng_ram_writedata;
    logic                  eng_ram_waitrequest;
    logic                  eng_ram_readdatavalid;

    logic [15:0]           arb_rsp_is_wrk;
    logic [15:0]           arb_rsp_stale;
    logic [3:0]            arb_rsp_wptr, arb_rsp_rptr;
    logic [4:0]            arb_rsp_cnt;

    logic [255:0]          ram_rdata_r;
    logic                  eng_rvalid_r;
    logic                  wrk_rvalid_r;

    logic [255:0] comp_msg_bytes;
    logic [255:0] comp_beat0;
    logic [255:0] comp_beat1;
    logic [31:0]  copy_wr_be;

    always_comb begin
        comp_msg_bytes = err_code_to_msg(c_err_code);
        comp_beat0 = {
            (c_status == `FEC_STATUS_OK) ? {c_comp_meta[31:0], 24'd0}
                                         : comp_msg_bytes[55:0],      // bytes 25..31 (28..31 = meta[31:0] on OK)
            c_err_code,                // bytes 23..24
            c_actual_iters,            // bytes 21..22
            c_crc_result,              // byte  20
            c_output_len,              // bytes 16..19
            c_cookie,                  // bytes  8..15
            8'd0,                      // byte   7 (reserved)
            c_status,                  // byte   6
            `FEC_PROTOCOL_VERSION,     // bytes  4..5
            `FEC_DESCRIPTOR_MAGIC      // bytes  0..3
        };
        comp_beat1 = (c_status == `FEC_STATUS_OK) ? {
            160'd0,                    // bytes 44..63 (zero)
            c_comp_meta[127:32]        // bytes 32..43 (meta[127:32] on OK)
        } : {
            56'd0,                     // bytes 57..63 (7 reserved zero bytes)
            comp_msg_bytes[255:56]     // bytes 32..56
        };
    end

    always_comb begin
        logic [31:0] base_byte;
        base_byte = {11'd0, beat_idx, 5'd0};
        for (int b = 0; b < 32; b++) begin
            copy_wr_be[b] = ((base_byte + b[31:0]) < d_dst_len);
        end
    end

    always_comb begin
        eng_ram_address    = '0;
        eng_ram_read       = 1'b0;
        eng_ram_write      = 1'b0;
        eng_ram_byteenable = 32'hFFFF_FFFF;
        eng_ram_writedata  = 256'd0;

        case (state)
            ST_DESC_RD_REQ: begin
                eng_ram_address = RAM_ADDR_W'(desc_base_off + ({16'd0, issue_idx} << 7) + ({16'd0, beat_idx} << 5));
                eng_ram_read    = 1'b1;
            end
            ST_COPY_RD_REQ: begin
                eng_ram_address = RAM_ADDR_W'(d_src_addr[31:0] + ({16'd0, beat_idx} << 5));
                eng_ram_read    = 1'b1;
            end
            ST_COPY_WR_REQ: begin
                eng_ram_address    = RAM_ADDR_W'(d_dst_addr[31:0] + ({16'd0, beat_idx} << 5));
                eng_ram_write      = 1'b1;
                eng_ram_byteenable = copy_wr_be;
                eng_ram_writedata  = copy_zero_beat ? 256'd0 : copy_buf;
            end
            ST_COMP_WR_REQ: begin
                eng_ram_address    = RAM_ADDR_W'(comp_base_off + ({16'd0, c_job_idx} << 6) + ({16'd0, beat_idx} << 5));
                eng_ram_write      = 1'b1;
                eng_ram_byteenable = 32'hFFFF_FFFF;
                eng_ram_writedata  = (beat_idx == 16'd0) ? comp_beat0 : comp_beat1;
            end
            default: ;
        endcase
    end

    // 2-way arbiter -> 0-bubble registered Avalon-MM command skid -> fec_ram_bridge
    logic                  eng_can_req;
    logic                  wrk_can_req;
    logic                  grant_eng;
    logic                  grant_wrk;

    logic [RAM_ADDR_W-1:0] arb_ram_address;
    logic                  arb_ram_read;
    logic                  arb_ram_write;
    logic [31:0]           arb_ram_byteenable;
    logic [255:0]          arb_ram_writedata;
    logic                  arb_ram_waitrequest;

    logic [RAM_ADDR_W-1:0] mid_ram_address;
    logic                  mid_ram_read;
    logic                  mid_ram_write;
    logic [31:0]           mid_ram_byteenable;
    logic [255:0]          mid_ram_writedata;
    logic                  mid_ram_burst;
    logic                  mid_ram_is_wrk;
    logic                  mid_ram_stale;
    logic                  mid_ram_waitrequest;

    logic                  out_skid_is_wrk;
    logic                  out_skid_stale;

    always_comb begin
        eng_can_req = eng_ram_write || (eng_ram_read && (arb_rsp_cnt < 5'd10));
        wrk_can_req = !wrk_soft_reset && (wrk_ram_write || (wrk_ram_read && (arb_rsp_cnt < 5'd10)));

        grant_eng = eng_can_req;
        grant_wrk = !eng_can_req && wrk_can_req;

        arb_ram_address    = grant_eng ? eng_ram_address    : wrk_ram_address;
        arb_ram_read       = grant_eng ? eng_ram_read       : (grant_wrk && wrk_ram_read);
        arb_ram_write      = grant_eng ? eng_ram_write      : (grant_wrk && wrk_ram_write);
        arb_ram_byteenable = grant_eng ? eng_ram_byteenable : wrk_ram_byteenable;
        arb_ram_writedata  = grant_eng ? eng_ram_writedata  : wrk_ram_writedata;

        eng_ram_waitrequest   = grant_eng ? arb_ram_waitrequest : 1'b1;
        wrk_ram_waitrequest   = grant_wrk ? arb_ram_waitrequest : 1'b1;
        wrk_ram_readdata      = ram_rdata_r;
        eng_ram_readdatavalid = eng_rvalid_r;
        wrk_ram_readdatavalid = wrk_rvalid_r;
    end

    // 2-stage registered Avalon-MM command skid -> u_sys|fec_ram_bridge (splits wire hop!)
    fec_avmm_cmd_skid #(
        .ADDR_W            (RAM_ADDR_W),
        .DATA_W            (256),
        .BURST_W           (1),
        .HARD_FLUSH_ON_RST (1'b1)
    ) u_ram_out_skid0 (
        .clk           (clk),
        .rst_n         (rst_n),
        .soft_reset    (csr_wr_ctrl_reset),
        .s_address     (arb_ram_address),
        .s_read        (arb_ram_read),
        .s_write       (arb_ram_write),
        .s_byteenable  (arb_ram_byteenable),
        .s_writedata   (arb_ram_writedata),
        .s_burstcount  (1'b1),
        .s_is_wrk      (grant_wrk),
        .s_waitrequest (arb_ram_waitrequest),
        .m_address     (mid_ram_address),
        .m_read        (mid_ram_read),
        .m_write       (mid_ram_write),
        .m_byteenable  (mid_ram_byteenable),
        .m_writedata   (mid_ram_writedata),
        .m_burstcount  (mid_ram_burst),
        .m_is_wrk      (mid_ram_is_wrk),
        .m_stale       (mid_ram_stale),
        .m_waitrequest (mid_ram_waitrequest)
    );
    wire _unused_mid_skid = &{1'b0, mid_ram_burst, mid_ram_stale};

    fec_avmm_cmd_skid #(
        .ADDR_W            (RAM_ADDR_W),
        .DATA_W            (256),
        .BURST_W           (1),
        .HARD_FLUSH_ON_RST (1'b0)
    ) u_ram_out_skid1 (
        .clk           (clk),
        .rst_n         (rst_n),
        .soft_reset    (csr_wr_ctrl_reset),
        .s_address     (mid_ram_address),
        .s_read        (mid_ram_read),
        .s_write       (mid_ram_write),
        .s_byteenable  (mid_ram_byteenable),
        .s_writedata   (mid_ram_writedata),
        .s_burstcount  (1'b1),
        .s_is_wrk      (mid_ram_is_wrk),
        .s_waitrequest (mid_ram_waitrequest),
        .m_address     (ram_address),
        .m_read        (ram_read),
        .m_write       (ram_write),
        .m_byteenable  (ram_byteenable),
        .m_writedata   (ram_writedata),
        .m_burstcount  (ram_burstcount),
        .m_is_wrk      (out_skid_is_wrk),
        .m_stale       (out_skid_stale),
        .m_waitrequest (ram_waitrequest)
    );

    // Worker dispatch & completion handshake
    assign wrk_valid      = (state == ST_WORKER_ISSUE);
    assign wrk_job_idx    = issue_idx;
    assign wrk_cookie     = d_cookie;
    assign wrk_op_type    = d_op_type;
    assign wrk_flags      = d_flags;
    assign wrk_bg         = d_bg;
    assign wrk_z          = d_z;
    assign wrk_rv         = d_rv;
    assign wrk_e          = d_e;
    assign wrk_ncb        = d_ncb;
    assign wrk_n_filler   = d_n_filler;
    assign wrk_q_m        = d_q_m;
    assign wrk_cb_mode    = d_cb_mode;
    assign wrk_cb_index   = d_cb_index;
    assign wrk_crc_req    = d_crc_req;
    assign wrk_iter_limit = d_iter_limit;
    assign wrk_early_stop = d_early_stop[0];
    assign wrk_src_addr   = d_src_addr[RAM_ADDR_W-1:0];
    assign wrk_dst_addr   = d_dst_addr[RAM_ADDR_W-1:0];
    assign wrk_src_len    = d_src_len;
    assign wrk_dst_len    = d_dst_len;
    assign wrk_abs_cb_id  = d_abs_cb_id;
    assign wrk_harq_id    = d_harq_id;
    assign wrk_ext_words  = {d_ext_w7, d_ext_w6, d_ext_w5, d_ext_w4,
                             d_ext_w3, d_ext_w2, d_ext_w1, d_ext_w0};

    // Accept completed worker in ST_DISPATCH or during anti-deadlock wait in ST_WORKER_ISSUE
    assign wrk_done_ready = ((state == ST_DISPATCH) || ((state == ST_WORKER_ISSUE) && !wrk_ready)) &&
                            !csr_wr_ctrl_reset;

    assign fec_busy = (state != ST_IDLE);
    assign fec_err  = status_err;

    // =========================================================================
    // Dedicated Reset-Free Datapath Registers (d_*, r_v0a_*, r_val_*, copy_buf)
    // Isolates ~1,100 descriptor/validator/copy FFs from csr_wr_ctrl_reset & rst_n
    // (crushes fec_csr_bridge -> u_fec|d_abs_cb_id -1.237 ns path!)
    // =========================================================================
    always_ff @(posedge clk) begin
        if ((state == ST_DESC_RD_WAIT) && eng_ram_readdatavalid) begin
            case (beat_idx[1:0])
                2'd0: begin
                    d_magic    <= ram_rdata_r[31:0];
                    d_version  <= ram_rdata_r[47:32];
                    d_op_type  <= ram_rdata_r[55:48];
                    d_flags    <= ram_rdata_r[63:56];
                    d_cookie   <= ram_rdata_r[127:64];
                    d_src_addr <= ram_rdata_r[191:128];
                    d_dst_addr <= ram_rdata_r[255:192];
                end
                2'd1: begin
                    d_src_len    <= ram_rdata_r[31:0];
                    d_dst_len    <= ram_rdata_r[63:32];
                    d_bg         <= ram_rdata_r[71:64];
                    d_z          <= ram_rdata_r[87:72];
                    d_rv         <= ram_rdata_r[95:88];
                    d_e          <= ram_rdata_r[127:96];
                    d_ncb        <= ram_rdata_r[159:128];
                    d_n_filler   <= ram_rdata_r[175:160];
                    d_q_m        <= ram_rdata_r[183:176];
                    d_res_mode   <= ram_rdata_r[191:184];
                    d_cb_mode    <= ram_rdata_r[199:192];
                    d_cb_index   <= ram_rdata_r[215:200];
                    d_crc_req    <= ram_rdata_r[223:216];
                    d_iter_limit <= ram_rdata_r[239:224];
                    d_early_stop <= ram_rdata_r[247:240];
                    d_res_early  <= ram_rdata_r[255:248];
                end
                2'd2: begin
                    d_abs_cb_id  <= ram_rdata_r[63:0];
                    d_harq_id    <= ram_rdata_r[127:64];
                    d_ext_w0     <= ram_rdata_r[159:128];
                    d_ext_w1     <= ram_rdata_r[191:160];
                    d_ext_w2     <= ram_rdata_r[223:192];
                    d_ext_w3     <= ram_rdata_r[255:224];
                    d_ext_w01_nz <= (ram_rdata_r[191:128] != 64'd0);
                    d_ext_w23_nz <= (ram_rdata_r[255:192] != 64'd0);
                end
                2'd3: begin
                    d_ext_w4      <= ram_rdata_r[31:0];
                    d_ext_w5      <= ram_rdata_r[63:32];
                    d_ext_w6      <= ram_rdata_r[95:64];
                    d_ext_w7      <= ram_rdata_r[127:96];
                    d_ext_w47_nz  <= (ram_rdata_r[127:0] != 128'd0);
                    d_res_tail_nz <= (ram_rdata_r[255:128] != 128'd0);
                end
            endcase
        end

        if (state == ST_DESC_VAL0A) begin
            r_v0a_k_bits    <= v0a_k_bits;
            r_v0a_k_p7      <= v0a_k_bits + 32'd7;
            r_v0a_k_m17     <= v0a_k_bits - 32'd17;
            r_v0a_k_m24     <= v0a_k_bits - 32'd24;
            r_v0a_k_ge24    <= (v0a_k_bits >= 32'd24);
            r_v0a_ncb_max   <= v0a_ncb_max;
            r_v0a_s3        <= v0a_s3;
            r_v0a_s5        <= v0a_s5;
            r_v0a_s7        <= v0a_s7;
            r_val_src_oob   <= v0a_src_oob;
            r_val_dst_oob   <= v0a_dst_oob;
            r_val_early_err <= v0a_early_err;
        end

        if (state == ST_DESC_VAL0B) begin
            r_val_exp_src     <= v0b_exp_src;
            r_val_exp_dst     <= v0b_exp_dst;
            r_val_e_ncb_ok    <= v0b_e_ncb_ok;
            r_val_dst_x3_mode <= v0b_dst_x3_mode;
            r_val_dst_x3_ok   <= v0b_dst_x3_ok;
        end

        if ((state == ST_COPY_RD_WAIT) && eng_ram_readdatavalid) begin
            logic [31:0] base_b;
            base_b = {11'd0, beat_idx, 5'd0};
            for (int b = 0; b < 32; b++) begin
                if ((base_b + b[31:0]) < d_src_len) begin
                    copy_buf[b*8 +: 8] <= ram_rdata_r[b*8 +: 8];
                end else begin
                    copy_buf[b*8 +: 8] <= 8'h00;
                end
            end
        end
    end

    // =========================================================================
    // Main Sequential Logic (CSR + Engine FSM + Staging RAM Arbiter FIFO)
    // =========================================================================
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state              <= ST_IDLE;
            wrk_soft_reset     <= 1'b0;
            harq_scrub_req     <= 1'b0;
            csr_readdata       <= 32'd0;
            csr_readdatavalid  <= 1'b0;
            ctrl_loopback      <= !HAS_EXT_WORKER;
            status_done        <= 1'b0;
            status_err         <= 1'b0;
            desc_base_off      <= 32'd0;
            comp_base_off      <= 32'd0;
            batch_count        <= 32'd0;
            completed_count    <= 32'd0;
            total_ops          <= 64'd0;
            batch_cycles       <= 32'd0;
            last_batch_cycles  <= 32'd0;
            err_code           <= ERR_NONE;
            invalid_desc_count <= 32'd0;
            issue_idx          <= 16'd0;
            beat_idx           <= 16'd0;
            inflight_cnt       <= 8'd0;
            desc_pending       <= 1'b0;
            copy_total_beats   <= 16'd0;
            copy_zero_beat     <= 1'b0;
            c_job_idx          <= 16'd0;
            c_cookie           <= 64'd0;
            c_status           <= `FEC_STATUS_OK;
            c_output_len       <= 32'd0;
            c_crc_result       <= 8'd0;
            c_actual_iters     <= 16'd0;
            c_err_code         <= ERR_NONE;
            c_comp_meta        <= 128'd0;
            arb_rsp_is_wrk     <= 16'd0;
            arb_rsp_stale      <= 16'd0;
            arb_rsp_wptr       <= 4'd0;
            arb_rsp_rptr       <= 4'd0;
            arb_rsp_cnt        <= 5'd0;
            eng_rvalid_r       <= 1'b0;
            wrk_rvalid_r       <= 1'b0;
            batch_cfg_ok_r     <= 1'b0;
        end else begin
            // 1-cycle registered pulses to external worker
            wrk_soft_reset <= csr_wr_ctrl_reset;
            harq_scrub_req <= csr_wr_ctrl_scrub;
            batch_cfg_ok_r <= batch_cfg_ok;

            // 1-cycle registered staging RAM read return (breaks fec_ram_bridge -> u_fec/u_wrk fanout)
            ram_rdata_r  <= ram_readdata;
            eng_rvalid_r <= !csr_wr_ctrl_reset && ram_readdatavalid && (arb_rsp_cnt != 5'd0) &&
                            !arb_rsp_stale[arb_rsp_rptr] && !arb_rsp_is_wrk[arb_rsp_rptr];
            wrk_rvalid_r <= !csr_wr_ctrl_reset && ram_readdatavalid && (arb_rsp_cnt != 5'd0) &&
                            !arb_rsp_stale[arb_rsp_rptr] &&  arb_rsp_is_wrk[arb_rsp_rptr];

            // Track 2-way staging RAM arbiter read responses across soft_reset
            // Always count every read accepted on the Avalon-MM bus so arb_rsp_cnt never desyncs!
            if (ram_read && !ram_waitrequest) begin
                arb_rsp_is_wrk[arb_rsp_wptr] <= out_skid_is_wrk;
                arb_rsp_stale[arb_rsp_wptr]  <= out_skid_stale || csr_wr_ctrl_reset;
                arb_rsp_wptr                 <= arb_rsp_wptr + 4'd1;
            end
            if (ram_readdatavalid && (arb_rsp_cnt != 5'd0)) begin
                arb_rsp_rptr <= arb_rsp_rptr + 4'd1;
            end
            arb_rsp_cnt <= arb_rsp_cnt
                         + {4'd0, (ram_read && !ram_waitrequest)}
                         - {4'd0, (ram_readdatavalid && (arb_rsp_cnt != 5'd0))};

            // 1-cycle registered CSR read response
            csr_readdatavalid <= csr_read;
            if (csr_read) begin
                csr_readdata <= csr_rdata_next;
            end

            // CSR writes
            if (csr_write) begin
                case (csr_address[7:2])
                    6'h02: begin
                        if (csr_byteenable[0]) begin
                            ctrl_loopback <= csr_writedata[2];
                        end
                    end
                    6'h03: begin
                        if (csr_byteenable[0]) begin
                            if (csr_writedata[1]) status_done <= 1'b0;
                            if (csr_writedata[2]) begin
                                status_err <= 1'b0;
                                err_code   <= ERR_NONE;
                            end
                        end
                    end
                    6'h04: begin
                        if (state == ST_IDLE) desc_base_off <= apply_be32(desc_base_off, csr_writedata, csr_byteenable);
                    end
                    6'h05: begin
                        if (state == ST_IDLE) comp_base_off <= apply_be32(comp_base_off, csr_writedata, csr_byteenable);
                    end
                    6'h06: begin
                        if (state == ST_IDLE) batch_count <= apply_be32(batch_count, csr_writedata, csr_byteenable);
                    end
                    default: ;
                endcase
            end

            // Soft reset overrides active FSM immediately
            if (csr_wr_ctrl_reset) begin
                state             <= ST_IDLE;
                status_done       <= 1'b0;
                status_err        <= 1'b0;
                completed_count   <= 32'd0;
                batch_cycles      <= 32'd0;
                last_batch_cycles <= 32'd0;
                err_code          <= ERR_NONE;
                issue_idx         <= 16'd0;
                beat_idx          <= 16'd0;
                inflight_cnt      <= 8'd0;
                desc_pending      <= 1'b0;
                copy_zero_beat    <= 1'b0;
                arb_rsp_stale     <= 16'hFFFF;
            end else begin
                // Active batch cycle profiler (saturating 32-bit @ 250 MHz)
                if (state != ST_IDLE && batch_cycles != 32'hFFFF_FFFF) begin
                    batch_cycles <= batch_cycles + 32'd1;
                end

                case (state)
                    ST_IDLE: begin
                        if (csr_wr_ctrl_start) begin
                            if (batch_cfg_ok_r) begin
                                status_done     <= 1'b0;
                                status_err      <= 1'b0;
                                err_code        <= ERR_NONE;
                                completed_count <= 32'd0;
                                batch_cycles    <= 32'd0;
                                issue_idx       <= 16'd0;
                                beat_idx        <= 16'd0;
                                inflight_cnt    <= 8'd0;
                                desc_pending    <= 1'b0;
                                state           <= ST_DISPATCH;
                            end else begin
                                status_done <= 1'b0;
                                status_err  <= 1'b1;
                                err_code    <= ERR_BAD_BATCH_CFG;
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // Concurrent Multi-Core Dispatch & Completion Drain Hub
                    // ---------------------------------------------------------
                    ST_DISPATCH: begin
                        if (wrk_done) begin
                            // Priority 1: Drain completed worker out-of-order
                            c_job_idx      <= wrk_done_job_idx;
                            c_cookie       <= wrk_done_cookie;
                            c_status       <= wrk_status;
                            c_output_len   <= wrk_output_len;
                            c_crc_result   <= wrk_crc_result;
                            c_actual_iters <= wrk_actual_iters;
                            c_comp_meta    <= wrk_comp_meta;
                            c_err_code     <= ((wrk_status == `FEC_STATUS_OK) ||
                                               (wrk_status == `FEC_STATUS_DECODE_FAILED)) ? ERR_NONE :
                                              ((wrk_err_code != 16'd0) ? wrk_err_code : ERR_WORKER_FAIL);
                            if ((wrk_status != `FEC_STATUS_OK) &&
                                (wrk_status != `FEC_STATUS_DECODE_FAILED)) begin
                                status_err <= 1'b1;
                                err_code   <= (wrk_err_code != 16'd0) ? wrk_err_code : ERR_WORKER_FAIL;
                            end
                            inflight_cnt <= inflight_cnt - 8'd1;
                            beat_idx     <= 16'd0;
                            state        <= ST_COMP_WR_REQ;
                        end else if (desc_pending) begin
                            // Priority 2: Resume already-validated descriptor waiting for wrk_ready
                            state <= ST_WORKER_ISSUE;
                        end else if ({16'd0, issue_idx} < batch_count) begin
                            // Priority 3: Fetch next 128B descriptor
                            if (!ctrl_loopback || (inflight_cnt == 8'd0)) begin
                                beat_idx <= 16'd0;
                                state    <= ST_DESC_RD_REQ;
                            end
                        end else if (inflight_cnt == 8'd0) begin
                            // All descriptors issued and all completions written!
                            last_batch_cycles <= batch_cycles + 32'd1;
                            status_done       <= 1'b1;
                            state             <= ST_IDLE;
                        end
                    end

                    // ---------------------------------------------------------
                    // Fetch 128-byte ABI v1 descriptor (4 x 256-bit beats)
                    // ---------------------------------------------------------
                    ST_DESC_RD_REQ: begin
                        if (!eng_ram_waitrequest) begin
                            state <= ST_DESC_RD_WAIT;
                        end
                    end

                    ST_DESC_RD_WAIT: begin
                        if (eng_ram_readdatavalid) begin
                            if (beat_idx == 16'd3) begin
                                beat_idx <= 16'd0;
                                state    <= ST_DESC_VAL0A;
                            end else begin
                                beat_idx <= beat_idx + 16'd1;
                                state    <= ST_DESC_RD_REQ;
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // Validate ABI v1 Descriptor (3-stage pipelined) & Dispatch
                    // ---------------------------------------------------------
                    ST_DESC_VAL0A: begin
                        state <= ST_DESC_VAL0B;
                    end

                    ST_DESC_VAL0B: begin
                        state <= ST_DESC_VAL1;
                    end

                    ST_DESC_VAL1: begin
                        if (!val_ok) begin
                            c_job_idx          <= issue_idx;
                            c_cookie           <= d_cookie;
                            c_status           <= (val_err == ERR_UNSUPPORTED_OP) ? `FEC_STATUS_UNSUPPORTED
                                                                                  : `FEC_STATUS_INVALID;
                            c_output_len       <= 32'd0;
                            c_crc_result       <= 8'd0;
                            c_actual_iters     <= 16'd0;
                            c_err_code         <= val_err;
                            c_comp_meta        <= 128'd0;
                            status_err         <= 1'b1;
                            err_code           <= val_err;
                            invalid_desc_count <= invalid_desc_count + 32'd1;
                            issue_idx          <= issue_idx + 16'd1;
                            beat_idx           <= 16'd0;
                            state              <= ST_COMP_WR_REQ;
                        end else if (ctrl_loopback) begin
                            c_job_idx   <= issue_idx;
                            c_cookie    <= d_cookie;
                            c_comp_meta <= 128'd0;
                            issue_idx   <= issue_idx + 16'd1;
                            if (d_dst_len == 32'd0) begin
                                c_status       <= `FEC_STATUS_OK;
                                c_output_len   <= 32'd0;
                                c_crc_result   <= 8'd0;
                                c_actual_iters <= 16'd0;
                                c_err_code     <= ERR_NONE;
                                beat_idx       <= 16'd0;
                                state          <= ST_COMP_WR_REQ;
                            end else begin
                                copy_total_beats <= 16'((d_dst_len + 32'd31) >> 5);
                                beat_idx         <= 16'd0;
                                if (d_src_len == 32'd0) begin
                                    copy_zero_beat <= 1'b1;
                                    state          <= ST_COPY_WR_REQ;
                                end else begin
                                    copy_zero_beat <= 1'b0;
                                    state          <= ST_COPY_RD_REQ;
                                end
                            end
                        end else if (HAS_EXT_WORKER) begin
                            state <= ST_WORKER_ISSUE;
                        end else begin
                            c_job_idx      <= issue_idx;
                            c_cookie       <= d_cookie;
                            c_status       <= `FEC_STATUS_UNSUPPORTED;
                            c_output_len   <= 32'd0;
                            c_crc_result   <= 8'd0;
                            c_actual_iters <= 16'd0;
                            c_err_code     <= ERR_UNSUPPORTED_OP;
                            c_comp_meta    <= 128'd0;
                            status_err     <= 1'b1;
                            err_code       <= ERR_UNSUPPORTED_OP;
                            issue_idx      <= issue_idx + 16'd1;
                            beat_idx       <= 16'd0;
                            state          <= ST_COMP_WR_REQ;
                        end
                    end

                    // ---------------------------------------------------------
                    // Built-in 256-bit Loopback / Copy Execution Path
                    // ---------------------------------------------------------
                    ST_COPY_RD_REQ: begin
                        if (!eng_ram_waitrequest) begin
                            state <= ST_COPY_RD_WAIT;
                        end
                    end

                    ST_COPY_RD_WAIT: begin
                        if (eng_ram_readdatavalid) begin
                            copy_zero_beat <= 1'b0;
                            state          <= ST_COPY_WR_REQ;
                        end
                    end

                    ST_COPY_WR_REQ: begin
                        if (!eng_ram_waitrequest) begin
                            if ((beat_idx + 16'd1) == copy_total_beats) begin
                                c_status       <= `FEC_STATUS_OK;
                                c_output_len   <= d_dst_len;
                                c_crc_result   <= 8'd0;
                                c_actual_iters <= 16'd0;
                                c_err_code     <= ERR_NONE;
                                beat_idx       <= 16'd0;
                                state          <= ST_COMP_WR_REQ;
                            end else begin
                                logic [15:0] next_beat;
                                next_beat = beat_idx + 16'd1;
                                beat_idx <= next_beat;
                                if ({11'd0, next_beat, 5'd0} < d_src_len) begin
                                    copy_zero_beat <= 1'b0;
                                    state          <= ST_COPY_RD_REQ;
                                end else begin
                                    copy_zero_beat <= 1'b1;
                                    state          <= ST_COPY_WR_REQ;
                                end
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // External Parallel Worker Dispatch (with Anti-Deadlock Drain!)
                    // ---------------------------------------------------------
                    ST_WORKER_ISSUE: begin
                        if (wrk_ready) begin
                            issue_idx    <= issue_idx + 16'd1;
                            inflight_cnt <= inflight_cnt + 8'd1;
                            desc_pending <= 1'b0;
                            state        <= ST_DISPATCH;
                        end else if (wrk_done) begin
                            // Drain completed worker while waiting for free slot / HARQ hazard clear
                            desc_pending   <= 1'b1;
                            c_job_idx      <= wrk_done_job_idx;
                            c_cookie       <= wrk_done_cookie;
                            c_status       <= wrk_status;
                            c_output_len   <= wrk_output_len;
                            c_crc_result   <= wrk_crc_result;
                            c_actual_iters <= wrk_actual_iters;
                            c_comp_meta    <= wrk_comp_meta;
                            c_err_code     <= ((wrk_status == `FEC_STATUS_OK) ||
                                               (wrk_status == `FEC_STATUS_DECODE_FAILED)) ? ERR_NONE :
                                              ((wrk_err_code != 16'd0) ? wrk_err_code : ERR_WORKER_FAIL);
                            if ((wrk_status != `FEC_STATUS_OK) &&
                                (wrk_status != `FEC_STATUS_DECODE_FAILED)) begin
                                status_err <= 1'b1;
                                err_code   <= (wrk_err_code != 16'd0) ? wrk_err_code : ERR_WORKER_FAIL;
                            end
                            inflight_cnt <= inflight_cnt - 8'd1;
                            beat_idx     <= 16'd0;
                            state        <= ST_COMP_WR_REQ;
                        end
                    end

                    // ---------------------------------------------------------
                    // Write 64-byte ABI v1 Completion (2 x 256-bit beats)
                    // ---------------------------------------------------------
                    ST_COMP_WR_REQ: begin
                        if (!eng_ram_waitrequest) begin
                            if (beat_idx == 16'd0) begin
                                beat_idx <= 16'd1;
                            end else begin
                                completed_count <= completed_count + 32'd1;
                                total_ops       <= total_ops + 64'd1;
                                beat_idx        <= 16'd0;
                                state           <= ST_DISPATCH;
                            end
                        end
                    end

                    default: begin
                        state <= ST_IDLE;
                    end
                endcase
            end
        end
    end

endmodule
