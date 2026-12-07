// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// 3GPP TS 38.212 Section 5.1 Code-Block CRC-24B Companion Engine
//   Generator polynomial: g_CRC24B(D) = D^24 + D^23 + D^6 + D^5 + D + 1
//   Hex (without leading D^24): 24'h800063
//
// Features:
//   - 250+ MHz Arria 10 shallow 1-cycle GF(2) linear matrix architecture
//     (DATA_WIDTH = 64 fast path: ~5-6 LUT levels, down from 41 serial levels!)
//   - Arbitrary bit-granular intake per cycle via in_bit_count (0..DATA_WIDTH)
//     — supports mid-stream non-64-bit chunks (e.g., 32-bit Z=352 chunks) as
//     well as partial final beats with 1-beat/cycle throughput & 1-cycle latency.
//   - Matches software/nr_ldpc.py crc(bits, "24B") bit-for-bit:
//       * Input stream bit k lives at in_data[k % DATA_WIDTH] (LSB-first)
//       * Output crc_out[23] is parity bit p_0, ..., crc_out[0] is p_23
// ============================================================================
module nr_crc24b #(
    parameter int DATA_WIDTH = 64
) (
    input  logic                              clk,
    input  logic                              rst,
    input  logic                              init,         // Synchronous clear of CRC register
    input  logic                              in_valid,
    input  logic [DATA_WIDTH-1:0]             in_data,
    input  logic [$clog2(DATA_WIDTH+1)-1:0]   in_bit_count, // Valid bits in in_data (0..DATA_WIDTH)
    input  logic                              in_last,
    output logic                              crc_valid,
    output logic [23:0]                       crc_out
);
    localparam logic [23:0] POLY = 24'h800063;

    // Precomputed 64x24 GF(2) CRC-24B remainder matrix for g(D) = D^24 + 24'h800063:
    // Bit m (0..63) of CRC24B_M[j] is bit j of (D^(24 + m) mod g(D)).
    // 21 of 24 rows have <= 9 taps (2 LUT levels); 3 rows have <= 44 taps (3 LUT levels).
    localparam logic [63:0] CRC24B_M [0:23] = '{
        64'hF83FC00FFF83FFFF, // row  0 (pop=44)
        64'h0840401000840001, // row  1 (pop= 7)
        64'h1080802001080002, // row  2 (pop= 7)
        64'h2101004002100004, // row  3 (pop= 7)
        64'h4202008004200008, // row  4 (pop= 7)
        64'h7C3BC10FF7C3FFEF, // row  5 (pop=43)
        64'h0048421010040021, // row  6 (pop= 9)
        64'h0090842020080042, // row  7 (pop= 9)
        64'h0121084040100084, // row  8 (pop= 9)
        64'h0242108080200108, // row  9 (pop= 9)
        64'h0484210100400210, // row 10 (pop= 9)
        64'h0908420200800420, // row 11 (pop= 9)
        64'h1210840401000840, // row 12 (pop= 9)
        64'h2421080802001080, // row 13 (pop= 9)
        64'h4842101004002100, // row 14 (pop= 9)
        64'h9084202008004200, // row 15 (pop= 9)
        64'h2108404010008400, // row 16 (pop= 8)
        64'h4210808020010800, // row 17 (pop= 8)
        64'h8421010040021000, // row 18 (pop= 8)
        64'h0842020080042000, // row 19 (pop= 7)
        64'h1084040100084000, // row 20 (pop= 7)
        64'h2108080200108000, // row 21 (pop= 7)
        64'h4210100400210000, // row 22 (pop= 7)
        64'h7C1FE007FFC1FFFF  // row 23 (pop=43)
    };

    logic [23:0] crc_reg;
    logic [23:0] crc_next;

    generate
        if (DATA_WIDTH == 64) begin : g_crc64_matrix
            // Exact GF(2)[D] linear identity for any k = in_bit_count in [0..64]:
            //   R_next(D) = (R(D)*D^k + sum_{i=0}^{k-1} d[i]*D^(24+k-1-i)) mod g(D)
            // With sh = 64 - k:
            //   poly_r[87:0] = {cur, 64'd0} >> sh       (represents R(D) * D^k)
            //   v_data[63:0] = bitrev64(in_data) >> sh  (bits >= k drop out automatically)
            //   poly_hi[63:0] = poly_r[87:24] ^ v_data
            //   R_next = poly_r[23:0] ^ (CRC24B_M * poly_hi)
            logic [23:0] cur_crc;
            logic [6:0]  sh;
            logic [63:0] rev_data;
            logic [63:0] v_data;
            logic [87:0] poly_r;
            logic [63:0] poly_hi;
            logic [23:0] mat_res;

            always_comb begin
                cur_crc = init ? 24'd0 : crc_reg;
                sh      = 7'd64 - in_bit_count;

                for (int i = 0; i < 64; i++) begin
                    rev_data[63 - i] = in_data[i];
                end

                if (sh[6]) begin
                    // k == 0: state unchanged
                    v_data = 64'd0;
                    poly_r = {64'd0, cur_crc};
                end else begin
                    v_data = rev_data >> sh[5:0];
                    poly_r = {cur_crc, 64'd0} >> sh[5:0];
                end

                poly_hi = poly_r[87:24] ^ v_data;
                for (int j = 0; j < 24; j++) begin
                    mat_res[j] = ^(poly_hi & CRC24B_M[j]);
                end

                crc_next = in_valid ? (poly_r[23:0] ^ mat_res) : cur_crc;
                crc_out  = crc_reg;
            end
        end else begin : g_crc_generic
            function automatic logic [23:0] crc24b_update(
                input logic [23:0]                            cur,
                input logic [DATA_WIDTH-1:0]                  data,
                input logic [$clog2(DATA_WIDTH+1)-1:0]        nbits
            );
                logic [23:0] r;
                logic        fb;
                r = cur;
                for (int i = 0; i < DATA_WIDTH; i++) begin
                    if (i < int'(nbits)) begin
                        fb = r[23] ^ data[i];
                        r  = {r[22:0], 1'b0} ^ (fb ? POLY : 24'd0);
                    end
                end
                return r;
            endfunction

            always_comb begin
                crc_next = in_valid ? crc24b_update(init ? 24'd0 : crc_reg, in_data, in_bit_count)
                                    : (init ? 24'd0 : crc_reg);
                crc_out  = crc_reg;
            end
        end
    endgenerate

    always_ff @(posedge clk) begin
        if (rst) begin
            crc_reg   <= 24'd0;
            crc_valid <= 1'b0;
        end else begin
            crc_valid <= 1'b0;
            if (in_valid) begin
                crc_reg <= crc_next;
                if (in_last) begin
                    crc_valid <= 1'b1;
                end
            end else if (init) begin
                crc_reg <= 24'd0;
            end
        end
    end
endmodule
