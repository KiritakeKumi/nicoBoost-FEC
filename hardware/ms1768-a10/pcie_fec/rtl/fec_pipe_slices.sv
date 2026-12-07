// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps

// =============================================================================
// fec_pipe_slices.sv
// Zero-bubble, 100%-throughput 2-entry registered pipeline skid slices for
// 250 MHz Arria 10 timing closure (0 combinational logic levels on BOTH forward
// outputs and reverse waitrequest/ready).
// =============================================================================

module fec_avmm_cmd_skid #(
    parameter int ADDR_W            = 17,
    parameter int DATA_W            = 256,
    parameter int BURST_W           = 1,
    parameter bit HARD_FLUSH_ON_RST = 1'b0
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    soft_reset,

    // Upstream Avalon-MM slave command input
    input  logic [ADDR_W-1:0]       s_address,
    input  logic                    s_read,
    input  logic                    s_write,
    input  logic [DATA_W/8-1:0]     s_byteenable,
    input  logic [DATA_W-1:0]       s_writedata,
    input  logic [BURST_W-1:0]      s_burstcount,
    input  logic                    s_is_wrk,
    output logic                    s_waitrequest,

    // Downstream Avalon-MM master command output (100% registered)
    output logic [ADDR_W-1:0]       m_address,
    output logic                    m_read,
    output logic                    m_write,
    output logic [DATA_W/8-1:0]     m_byteenable,
    output logic [DATA_W-1:0]       m_writedata,
    output logic [BURST_W-1:0]      m_burstcount,
    output logic                    m_is_wrk,
    output logic                    m_stale,
    input  logic                    m_waitrequest
);
    localparam int BE_W = DATA_W / 8;

    logic                out_valid;
    logic                out_is_read;
    logic [ADDR_W-1:0]   out_addr;
    logic [BE_W-1:0]     out_be;
    logic [DATA_W-1:0]   out_wdata;
    logic [BURST_W-1:0]  out_burst;
    logic                out_is_wrk;
    logic                out_stale;

    logic                skid_valid;
    logic                skid_is_read;
    logic [ADDR_W-1:0]   skid_addr;
    logic [BE_W-1:0]     skid_be;
    logic [DATA_W-1:0]   skid_wdata;
    logic [BURST_W-1:0]  skid_burst;
    logic                skid_is_wrk;
    logic                skid_stale;

    // Pure-register waitrequest & outputs (0 comb levels across module boundary)
    assign s_waitrequest = skid_valid;
    assign m_address     = out_addr;
    assign m_read        = out_valid &&  out_is_read;
    assign m_write       = out_valid && !out_is_read;
    assign m_byteenable  = out_be;
    assign m_writedata   = out_wdata;
    assign m_burstcount  = out_burst;
    assign m_is_wrk      = out_is_wrk;
    assign m_stale       = out_stale;

    wire s_req  = s_read || s_write;
    wire s_fire = s_req && !skid_valid;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            out_valid    <= 1'b0;
            out_is_read  <= 1'b0;
            out_is_wrk   <= 1'b0;
            out_stale    <= 1'b0;
            skid_valid   <= 1'b0;
            skid_is_read <= 1'b0;
            skid_is_wrk  <= 1'b0;
            skid_stale   <= 1'b0;
        end else if (soft_reset) begin
            skid_valid <= 1'b0;
            if (HARD_FLUSH_ON_RST) begin
                out_valid <= 1'b0;
                out_stale <= 1'b0;
            end else if (out_valid && m_waitrequest) begin
                // Strict Avalon-MM compliance: hold in-flight command while m_waitrequest=1
                out_valid <= 1'b1;
                out_stale <= 1'b1;
            end else begin
                out_valid <= 1'b0;
                out_stale <= 1'b0;
            end
        end else begin
            if (!out_valid) begin
                if (s_fire) begin
                    out_valid   <= 1'b1;
                    out_is_read <= s_read;
                    out_addr    <= s_address;
                    out_be      <= s_byteenable;
                    out_wdata   <= s_writedata;
                    out_burst   <= s_burstcount;
                    out_is_wrk  <= s_is_wrk;
                    out_stale   <= 1'b0;
                end
            end else if (!m_waitrequest) begin
                // Downstream accepted out_* this cycle
                if (skid_valid) begin
                    out_valid   <= 1'b1;
                    out_is_read <= skid_is_read;
                    out_addr    <= skid_addr;
                    out_be      <= skid_be;
                    out_wdata   <= skid_wdata;
                    out_burst   <= skid_burst;
                    out_is_wrk  <= skid_is_wrk;
                    out_stale   <= skid_stale;
                    skid_valid  <= 1'b0;
                end else if (s_fire) begin
                    out_valid   <= 1'b1;
                    out_is_read <= s_read;
                    out_addr    <= s_address;
                    out_be      <= s_byteenable;
                    out_wdata   <= s_writedata;
                    out_burst   <= s_burstcount;
                    out_is_wrk  <= s_is_wrk;
                    out_stale   <= 1'b0;
                end else begin
                    out_valid   <= 1'b0;
                    out_stale   <= 1'b0;
                end
            end else begin
                // Downstream stalled (m_waitrequest==1): buffer 1 beat in skid
                if (s_fire) begin
                    skid_valid   <= 1'b1;
                    skid_is_read <= s_read;
                    skid_addr    <= s_address;
                    skid_be      <= s_byteenable;
                    skid_wdata   <= s_writedata;
                    skid_burst   <= s_burstcount;
                    skid_is_wrk  <= s_is_wrk;
                    skid_stale   <= 1'b0;
                end
            end
        end
    end
endmodule

module fec_axis_skid #(
    parameter int DATA_W = 256
) (
    input  logic              clk,
    input  logic              rst_n,
    input  logic              soft_reset,

    input  logic              s_valid,
    output logic              s_ready,
    input  logic [DATA_W-1:0] s_data,
    input  logic              s_last,

    output logic              m_valid,
    input  logic              m_ready,
    output logic [DATA_W-1:0] m_data,
    output logic              m_last
);
    logic              out_valid;
    logic [DATA_W-1:0] out_data;
    logic              out_last;

    logic              skid_valid;
    logic [DATA_W-1:0] skid_data;
    logic              skid_last;

    assign s_ready = !skid_valid;
    assign m_valid = out_valid;
    assign m_data  = out_data;
    assign m_last  = out_last;

    wire s_fire = s_valid && !skid_valid;

    always_ff @(posedge clk) begin
        if (!rst_n || soft_reset) begin
            out_valid  <= 1'b0;
            out_last   <= 1'b0;
            skid_valid <= 1'b0;
            skid_last  <= 1'b0;
        end else begin
            if (!out_valid) begin
                if (s_fire) begin
                    out_valid <= 1'b1;
                    out_data  <= s_data;
                    out_last  <= s_last;
                end
            end else if (m_ready) begin
                if (skid_valid) begin
                    out_valid  <= 1'b1;
                    out_data   <= skid_data;
                    out_last   <= skid_last;
                    skid_valid <= 1'b0;
                end else if (s_fire) begin
                    out_valid <= 1'b1;
                    out_data  <= s_data;
                    out_last  <= s_last;
                end else begin
                    out_valid <= 1'b0;
                end
            end else begin
                if (s_fire) begin
                    skid_valid <= 1'b1;
                    skid_data  <= s_data;
                    skid_last  <= s_last;
                end
            end
        end
    end
endmodule

// =============================================================================
// fec_avmm_emif_pipe2
// 2-stage registered 512-bit Avalon-MM master command skid + 2-stage registered
// read-return pipeline for cross-die TOP/BOT DDR4 EMIF timing closure at 250 MHz.
// =============================================================================
module fec_avmm_emif_pipe2 #(
    parameter int ADDR_W  = 25,
    parameter int DATA_W  = 512,
    parameter int BURST_W = 7
) (
    input  logic                    clk,
    input  logic                    rst_n,

    // Upstream (from harq_ddr4_mgr)
    input  logic                    s_read,
    input  logic                    s_write,
    input  logic [ADDR_W-1:0]       s_address,
    input  logic [BURST_W-1:0]      s_burstcount,
    input  logic [DATA_W-1:0]       s_writedata,
    input  logic [DATA_W/8-1:0]     s_byteenable,
    output logic                    s_waitrequest,
    output logic [DATA_W-1:0]       s_readdata,
    output logic                    s_readdatavalid,

    // Downstream (to Platform Designer harq_ch{0,1}_bridge)
    output logic                    m_read,
    output logic                    m_write,
    output logic [ADDR_W-1:0]       m_address,
    output logic [BURST_W-1:0]      m_burstcount,
    output logic [DATA_W-1:0]       m_writedata,
    output logic [DATA_W/8-1:0]     m_byteenable,
    input  logic                    m_waitrequest,
    input  logic [DATA_W-1:0]       m_readdata,
    input  logic                    m_readdatavalid
);
    logic                mid_read, mid_write, mid_waitrequest;
    logic [ADDR_W-1:0]   mid_address;
    logic [BURST_W-1:0]  mid_burstcount;
    logic [DATA_W-1:0]   mid_writedata;
    logic [DATA_W/8-1:0] mid_byteenable;
    logic                u0_w, u0_s, u1_w, u1_s;

    fec_avmm_cmd_skid #(
        .ADDR_W            (ADDR_W),
        .DATA_W            (DATA_W),
        .BURST_W           (BURST_W),
        .HARD_FLUSH_ON_RST (1'b0)
    ) u_stage0 (
        .clk           (clk),
        .rst_n         (rst_n),
        .soft_reset    (1'b0),
        .s_address     (s_address),
        .s_read        (s_read),
        .s_write       (s_write),
        .s_byteenable  (s_byteenable),
        .s_writedata   (s_writedata),
        .s_burstcount  (s_burstcount),
        .s_is_wrk      (1'b0),
        .s_waitrequest (s_waitrequest),
        .m_address     (mid_address),
        .m_read        (mid_read),
        .m_write       (mid_write),
        .m_byteenable  (mid_byteenable),
        .m_writedata   (mid_writedata),
        .m_burstcount  (mid_burstcount),
        .m_is_wrk      (u0_w),
        .m_stale       (u0_s),
        .m_waitrequest (mid_waitrequest)
    );

    fec_avmm_cmd_skid #(
        .ADDR_W            (ADDR_W),
        .DATA_W            (DATA_W),
        .BURST_W           (BURST_W),
        .HARD_FLUSH_ON_RST (1'b0)
    ) u_stage1 (
        .clk           (clk),
        .rst_n         (rst_n),
        .soft_reset    (1'b0),
        .s_address     (mid_address),
        .s_read        (mid_read),
        .s_write       (mid_write),
        .s_byteenable  (mid_byteenable),
        .s_writedata   (mid_writedata),
        .s_burstcount  (mid_burstcount),
        .s_is_wrk      (1'b0),
        .s_waitrequest (mid_waitrequest),
        .m_address     (m_address),
        .m_read        (m_read),
        .m_write       (m_write),
        .m_byteenable  (m_byteenable),
        .m_writedata   (m_writedata),
        .m_burstcount  (m_burstcount),
        .m_is_wrk      (u1_w),
        .m_stale       (u1_s),
        .m_waitrequest (m_waitrequest)
    );

    wire _unused_pipe2 = &{1'b0, u0_w, u0_s, u1_w, u1_s};

    // 2-stage registered read return (breaks TOP/BOT rsp_fifo -> u_harq_mgr routing!)
    logic [DATA_W-1:0] rdata_p0, rdata_p1;
    logic              rvalid_p0, rvalid_p1;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            rvalid_p0 <= 1'b0;
            rvalid_p1 <= 1'b0;
        end else begin
            rvalid_p0 <= m_readdatavalid;
            rvalid_p1 <= rvalid_p0;
        end
        rdata_p0 <= m_readdata;
        rdata_p1 <= rdata_p0;
    end

    assign s_readdata      = rdata_p1;
    assign s_readdatavalid = rvalid_p1;
endmodule

// =============================================================================
// fec_avmm_emif_pipe3
// 3-stage registered 512-bit Avalon-MM master command skid + 3-stage registered
// read-return pipeline for longest cross-die TOP DDR4 EMIF run at 250 MHz.
// =============================================================================
module fec_avmm_emif_pipe3 #(
    parameter int ADDR_W  = 25,
    parameter int DATA_W  = 512,
    parameter int BURST_W = 7
) (
    input  logic                    clk,
    input  logic                    rst_n,

    input  logic                    s_read,
    input  logic                    s_write,
    input  logic [ADDR_W-1:0]       s_address,
    input  logic [BURST_W-1:0]      s_burstcount,
    input  logic [DATA_W-1:0]       s_writedata,
    input  logic [DATA_W/8-1:0]     s_byteenable,
    output logic                    s_waitrequest,
    output logic [DATA_W-1:0]       s_readdata,
    output logic                    s_readdatavalid,

    output logic                    m_read,
    output logic                    m_write,
    output logic [ADDR_W-1:0]       m_address,
    output logic [BURST_W-1:0]      m_burstcount,
    output logic [DATA_W-1:0]       m_writedata,
    output logic [DATA_W/8-1:0]     m_byteenable,
    input  logic                    m_waitrequest,
    input  logic [DATA_W-1:0]       m_readdata,
    input  logic                    m_readdatavalid
);
    logic                m0_read, m0_write, m0_waitrequest;
    logic [ADDR_W-1:0]   m0_address;
    logic [BURST_W-1:0]  m0_burstcount;
    logic [DATA_W-1:0]   m0_writedata;
    logic [DATA_W/8-1:0] m0_byteenable;

    logic                m1_read, m1_write, m1_waitrequest;
    logic [ADDR_W-1:0]   m1_address;
    logic [BURST_W-1:0]  m1_burstcount;
    logic [DATA_W-1:0]   m1_writedata;
    logic [DATA_W/8-1:0] m1_byteenable;

    logic                u0_w, u0_s, u1_w, u1_s, u2_w, u2_s;

    fec_avmm_cmd_skid #(
        .ADDR_W            (ADDR_W),
        .DATA_W            (DATA_W),
        .BURST_W           (BURST_W),
        .HARD_FLUSH_ON_RST (1'b0)
    ) u_stage0 (
        .clk           (clk),
        .rst_n         (rst_n),
        .soft_reset    (1'b0),
        .s_address     (s_address),
        .s_read        (s_read),
        .s_write       (s_write),
        .s_byteenable  (s_byteenable),
        .s_writedata   (s_writedata),
        .s_burstcount  (s_burstcount),
        .s_is_wrk      (1'b0),
        .s_waitrequest (s_waitrequest),
        .m_address     (m0_address),
        .m_read        (m0_read),
        .m_write       (m0_write),
        .m_byteenable  (m0_byteenable),
        .m_writedata   (m0_writedata),
        .m_burstcount  (m0_burstcount),
        .m_is_wrk      (u0_w),
        .m_stale       (u0_s),
        .m_waitrequest (m0_waitrequest)
    );

    fec_avmm_cmd_skid #(
        .ADDR_W            (ADDR_W),
        .DATA_W            (DATA_W),
        .BURST_W           (BURST_W),
        .HARD_FLUSH_ON_RST (1'b0)
    ) u_stage1 (
        .clk           (clk),
        .rst_n         (rst_n),
        .soft_reset    (1'b0),
        .s_address     (m0_address),
        .s_read        (m0_read),
        .s_write       (m0_write),
        .s_byteenable  (m0_byteenable),
        .s_writedata   (m0_writedata),
        .s_burstcount  (m0_burstcount),
        .s_is_wrk      (1'b0),
        .s_waitrequest (m0_waitrequest),
        .m_address     (m1_address),
        .m_read        (m1_read),
        .m_write       (m1_write),
        .m_byteenable  (m1_byteenable),
        .m_writedata   (m1_writedata),
        .m_burstcount  (m1_burstcount),
        .m_is_wrk      (u1_w),
        .m_stale       (u1_s),
        .m_waitrequest (m1_waitrequest)
    );

    fec_avmm_cmd_skid #(
        .ADDR_W            (ADDR_W),
        .DATA_W            (DATA_W),
        .BURST_W           (BURST_W),
        .HARD_FLUSH_ON_RST (1'b0)
    ) u_stage2 (
        .clk           (clk),
        .rst_n         (rst_n),
        .soft_reset    (1'b0),
        .s_address     (m1_address),
        .s_read        (m1_read),
        .s_write       (m1_write),
        .s_byteenable  (m1_byteenable),
        .s_writedata   (m1_writedata),
        .s_burstcount  (m1_burstcount),
        .s_is_wrk      (1'b0),
        .s_waitrequest (m1_waitrequest),
        .m_address     (m_address),
        .m_read        (m_read),
        .m_write       (m_write),
        .m_byteenable  (m_byteenable),
        .m_writedata   (m_writedata),
        .m_burstcount  (m_burstcount),
        .m_is_wrk      (u2_w),
        .m_stale       (u2_s),
        .m_waitrequest (m_waitrequest)
    );

    wire _unused_pipe3 = &{1'b0, u0_w, u0_s, u1_w, u1_s, u2_w, u2_s};

    logic [DATA_W-1:0] rdata_p0, rdata_p1, rdata_p2;
    logic              rvalid_p0, rvalid_p1, rvalid_p2;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            rvalid_p0 <= 1'b0;
            rvalid_p1 <= 1'b0;
            rvalid_p2 <= 1'b0;
        end else begin
            rvalid_p0 <= m_readdatavalid;
            rvalid_p1 <= rvalid_p0;
            rvalid_p2 <= rvalid_p1;
        end
        rdata_p0 <= m_readdata;
        rdata_p1 <= rdata_p0;
        rdata_p2 <= rdata_p1;
    end

    assign s_readdata      = rdata_p2;
    assign s_readdatavalid = rvalid_p2;
endmodule
