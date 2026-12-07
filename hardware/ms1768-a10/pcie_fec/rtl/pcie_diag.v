// SPDX-License-Identifier: GPL-3.0-only
// Host-independent PCIe diagnostics for the MS1768 (Catapult v3 Longs Peak) board.
// Sampled into the free-running 100 MHz clk_u59 domain and exposed through
// In-System Sources & Probes (instance ID "PCIE").
//
// Probe word (128 bits):
//   [7:0]    magic: 0xA0 | port number (0xA1 = PCIe#1)
//   [12:8]   LTSSM state (current, 2FF-synchronised)
//   [13]     dlup (data link up)
//   [15:14]  currentspeed (0 = none, 1 = Gen1, 2 = Gen2, 3 = Gen3)
//   [19:16]  lane_act (negotiated width: 1/2/4/8)
//   [20]     PERST# pin level (1 = released / not in reset)
//   [21]     app_nreset_status (1 = HIP application reset released)
//   [22]     coreclkout_hip alive (frequency > 1 MHz)
//   [23]     dlup has been seen at least once since configuration
//   [31:24]  PERST# edge count (saturating)
//   [63:32]  LTSSM "seen" bitmap: bit n set if state n was ever entered
//   [95:64]  coreclkout_hip frequency in kHz (1 ms gate on clk_u59)
//   [127:96] seconds since configuration (clk_u59)
module pcie_diag #(
    parameter [3:0] PORT = 4'd1
) (
    input          clk100,
    input          coreclk,
    input          perst_n,
    input  [4:0]   ltssm,
    input          dlup,
    input  [1:0]   currentspeed,
    input  [3:0]   lane_act,
    input          app_nreset,
    output [127:0] probe
);
    // ---------------- coreclk domain ----------------
    reg [23:0] cc_bin  = 24'd0;
    reg [23:0] cc_gray = 24'd0;
    reg [31:0] seen_cc = 32'd0;
    always @(posedge coreclk) begin
        cc_bin  <= cc_bin + 24'd1;
        cc_gray <= cc_bin ^ (cc_bin >> 1);
        seen_cc[ltssm] <= 1'b1;               // sticky, safe to synchronise bitwise
    end

    // ---------------- clk100 domain -----------------
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg [23:0] g_s1 = 0;
    reg [23:0] g_s2 = 0;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg [45:0] st_s1 = 0;
    reg [45:0] st_s2 = 0;
    always @(posedge clk100) begin
        g_s1  <= cc_gray;  g_s2  <= g_s1;
        st_s1 <= {seen_cc, ltssm, dlup, currentspeed, lane_act, app_nreset, perst_n};
        st_s2 <= st_s1;
    end

    function [23:0] gray2bin(input [23:0] g);
        integer i;
        begin
            gray2bin[23] = g[23];
            for (i = 22; i >= 0; i = i - 1) gray2bin[i] = gray2bin[i+1] ^ g[i];
        end
    endfunction

    reg [16:0] gate = 17'd0;        // 100 000 cycles = 1 ms
    reg [23:0] prev = 24'd0;
    reg [31:0] khz  = 32'd0;
    reg [26:0] sec_div = 27'd0;
    reg [31:0] seconds = 32'd0;
    reg        perst_d = 1'b0;
    reg [7:0]  perst_edges = 8'd0;
    reg        dlup_seen = 1'b0;
    wire [23:0] now = gray2bin(g_s2);

    always @(posedge clk100) begin
        if (gate == 17'd99_999) begin
            gate <= 17'd0;
            khz  <= {8'd0, now - prev};
            prev <= now;
        end else
            gate <= gate + 17'd1;

        if (sec_div == 27'd99_999_999) begin
            sec_div <= 27'd0;
            seconds <= seconds + 32'd1;
        end else begin
            sec_div <= sec_div + 27'd1;
        end

        perst_d <= st_s2[0];
        if (perst_d != st_s2[0] && perst_edges != 8'hFF) perst_edges <= perst_edges + 8'd1;
        if (st_s2[8]) dlup_seen <= 1'b1;
    end

    wire        s_perst  = st_s2[0];
    wire        s_appnr  = st_s2[1];
    wire [3:0]  s_lane   = st_s2[5:2];
    wire [1:0]  s_speed  = st_s2[7:6];
    wire        s_dlup   = st_s2[8];
    wire [4:0]  s_ltssm  = st_s2[13:9];
    assign probe = {seconds, khz, st_s2[45:14], perst_edges, dlup_seen, (khz > 32'd1000),
                    s_appnr, s_perst, s_lane, s_speed, s_dlup, s_ltssm, 4'hA, PORT};
endmodule
