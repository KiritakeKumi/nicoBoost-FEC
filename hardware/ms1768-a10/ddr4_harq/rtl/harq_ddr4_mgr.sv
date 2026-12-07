// SPDX-License-Identifier: GPL-3.0-only
`timescale 1ns/1ps
// ============================================================================
// MS1768 Arria 10 Dual-Channel DDR4-2133 HARQ Context Manager
// (250 MHz Core Clock, Zero DSPs, 131,072 x 32 KiB Slots = 4 GiB)
// ============================================================================
// Normative Architecture: hardware/ms1768-a10/ddr4_harq/ARCHITECTURE.md
//   - Dual-channel zero-logic slot striping:
//       * ch_sel        = absolute_cb_id[0]       (0 = TOP/ch0, 1 = BOT/ch1)
//       * local_slot_id = absolute_cb_id[16:1]    (65,536 slots/channel = 2 GiB)
//       * amm_address   = {local_slot_id[15:0], word_offset[8:0]} (25-bit word addr)
//   - 512-bit (64-byte) Avalon-MM burst masters (max burstcount = 64 = 4 KiB,
//     row-aligned inside 8 KiB DDR4 pages, amm_byteenable ALWAYS 64'hFFFF...FFFF
//     to avoid EMIF internal ECC read-modify-write penalties)
//   - 256-bit <-> 512-bit streaming LLR packer/unpacker connecting directly to
//     nr_rate_dematcher.sv (32 signed int8 LLRs/beat <-> 64 LLRs/EMIF beat,
//     zero-padding tail bytes >= n_llrs)
//   - On-chip Validity Bitmap (2,048 x 64b = 8 M20K, 8.2 us hardware scrub on
//     reset / SCRUB_ALL) + Owner Tag Table (131,072 x 8b = 52 M20K, 1R/1W)
//   - Enforces HARQ-003 (zero-read RV0 fast path) & HARQ-004 (cross-owner tag
//     isolation & CLEAR_SLOT / flags_clear_ctx semantics)
//   - Clean 1R/1W synchronous M20K-friendly RAMs (no async reads, no sync reset
//     on memory arrays or wide 512-bit datapath registers)
// ============================================================================
module harq_ddr4_mgr #(
    parameter int SLOT_ADDR_W  = 17,     // 2^17 = 131,072 slots (4 GiB dual DDR4)
    parameter int TAG_W        = 8,      // Owner tag bits per slot (maps harq_id[TAG_W-1:0])
    parameter int STREAM_W     = 256,    // 32 signed int8 LLRs per beat
    parameter int EMIF_W       = 512,    // 64 signed int8 LLRs per EMIF beat
    parameter int EMIF_ADDR_W  = 25,     // 2^25 x 64 B = 2 GiB per channel
    parameter int MAX_BURST    = 64,     // 64 x 64 B = 4 KiB row-aligned bursts
    parameter int MAX_N_LLRS   = 32768   // 32 KiB per OCUDU HARQ slot
) (
    input  logic                    clk,
    input  logic                    rst,

    // Control / Job Interface (from FEC decoder worker / ABI v1 descriptor)
    input  logic                    job_valid,
    output logic                    job_ready,
    input  logic [1:0]              job_op,           // 0=READ_COMBINE_IN, 1=WRITE_COMBINE_OUT, 2=CLEAR_SLOT, 3=SCRUB_ALL
    input  logic [SLOT_ADDR_W-1:0]  absolute_cb_id,
    input  logic [15:0]             harq_id,
    input  logic [15:0]             n_llrs,           // 1..25344 bytes (up to 32768)
    input  logic                    flags_combine_in,
    input  logic                    flags_clear_ctx,
    output logic                    job_done,
    output logic                    job_err,
    output logic                    slot_was_valid,   // 1 = existing valid slot read on harq_rd; 0 = RV0 fast path / cleared
    output logic                    scrub_busy,

    // 256-bit Streaming LLR Read Output (Combine-In -> nr_rate_dematcher.harq_in_*)
    output logic                    harq_rd_valid,
    input  logic                    harq_rd_ready,
    output logic [STREAM_W-1:0]     harq_rd_data,
    output logic                    harq_rd_last,

    // 256-bit Streaming LLR Write Input (Combine-Out <- nr_rate_dematcher.harq_out_*)
    input  logic                    harq_wr_valid,
    output logic                    harq_wr_ready,
    input  logic [STREAM_W-1:0]     harq_wr_data,
    input  logic                    harq_wr_last,

    // Channel 0 Avalon-MM Master (TOP DDR4-2133, even absolute_cb_id)
    output logic                    ch0_amm_read,
    output logic                    ch0_amm_write,
    output logic [EMIF_ADDR_W-1:0]  ch0_amm_address,
    output logic [6:0]              ch0_amm_burstcount,
    output logic [EMIF_W-1:0]       ch0_amm_writedata,
    output logic [EMIF_W/8-1:0]     ch0_amm_byteenable,
    input  logic                    ch0_amm_waitrequest,
    input  logic [EMIF_W-1:0]       ch0_amm_readdata,
    input  logic                    ch0_amm_readdatavalid,

    // Channel 1 Avalon-MM Master (BOT DDR4-2133, odd absolute_cb_id)
    output logic                    ch1_amm_read,
    output logic                    ch1_amm_write,
    output logic [EMIF_ADDR_W-1:0]  ch1_amm_address,
    output logic [6:0]              ch1_amm_burstcount,
    output logic [EMIF_W-1:0]       ch1_amm_writedata,
    output logic [EMIF_W/8-1:0]     ch1_amm_byteenable,
    input  logic                    ch1_amm_waitrequest,
    input  logic [EMIF_W-1:0]       ch1_amm_readdata,
    input  logic                    ch1_amm_readdatavalid,

    // Diagnostic / Performance Telemetry Counters (BAR2 CSRs)
    output logic [31:0]             rd_beats,
    output logic [31:0]             wr_beats,
    output logic [31:0]             ch0_rd_beats,
    output logic [31:0]             ch1_rd_beats,
    output logic [31:0]             ch0_wr_beats,
    output logic [31:0]             ch1_wr_beats,
    output logic [31:0]             fast_path_hits,
    output logic [31:0]             combine_hits,
    output logic [31:0]             isolation_clears
);
    // Job operation codes
    localparam logic [1:0] OP_READ_COMBINE_IN  = 2'd0;
    localparam logic [1:0] OP_WRITE_COMBINE_OUT = 2'd1;
    localparam logic [1:0] OP_CLEAR_SLOT       = 2'd2;
    localparam logic [1:0] OP_SCRUB_ALL        = 2'd3;

    // Derived geometry
    localparam int NUM_SLOTS        = (1 << SLOT_ADDR_W);            // 131,072
    localparam int VMAP_W           = 64;                            // 64 valid bits per word
    localparam int VMAP_LOG2        = 6;
    localparam int VMAP_AW          = SLOT_ADDR_W - VMAP_LOG2;       // 11 (2,048 words)
    localparam int VMAP_DEPTH       = (1 << VMAP_AW);                // 2,048
    localparam int LOCAL_SLOT_W     = SLOT_ADDR_W - 1;               // 16
    localparam int WORD_OFF_W       = 9;                             // 512 EMIF words = 32 KiB
    localparam int STREAM_BYTES     = STREAM_W / 8;                  // 32
    localparam int EMIF_BYTES       = EMIF_W / 8;                    // 64
    localparam int FIFO_AW          = 7;                             // 128-entry 512-bit FIFOs (2x MAX_BURST)
    localparam int FIFO_DEPTH       = (1 << FIFO_AW);                // 128

    // ------------------------------------------------------------------------
    // FSM & Latched Job Registers
    // ------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_SCRUB       = 4'd0,
        ST_IDLE        = 4'd1,
        ST_LOOKUP_ADDR = 4'd7,
        ST_LOOKUP_RD   = 4'd2,
        ST_LOOKUP_CHK  = 4'd8,
        ST_LOOKUP_EVAL = 4'd3,
        ST_READ_RUN    = 4'd4,
        ST_WRITE_RUN   = 4'd5,
        ST_META_COMMIT = 4'd6
    } state_t;

    state_t state;

    logic                   scrub_from_job;
    logic [VMAP_AW-1:0]     scrub_addr;

    logic [1:0]             op_reg;
    (* maxfan = 16 *) logic [SLOT_ADDR_W-1:0] slot_reg;
    logic                   ch_reg;
    logic [LOCAL_SLOT_W-1:0] local_slot_reg;
    logic [TAG_W-1:0]       tag_reg;
    logic [15:0]            n_llrs_reg;
    logic                   comb_in_reg;
    logic                   clear_ctx_reg;
    logic [9:0]             num_emif_words_reg;    // 1..512
    logic [10:0]            num_stream_beats_reg;  // 1..1024
    logic [5:0]             last_stream_bytes_reg; // 1..32 valid bytes in final stream beat
    logic                   slot_valid_reg;

    // ------------------------------------------------------------------------
    // On-Chip Validity Bitmap (2,048 x 64b = 8 M20K) & Owner Tag (131K x 8b = 52 M20K)
    // Simple Dual-Port 1R/1W Synchronous RAMs (NO sync reset)
    // ------------------------------------------------------------------------
    logic                  vmap_wr_en;
    logic [VMAP_AW-1:0]    vmap_wr_addr;
    logic [VMAP_W-1:0]     vmap_wr_data;
    logic [VMAP_AW-1:0]    vmap_rd_addr;
    logic [VMAP_W-1:0]     vmap_rd_data;

    (* ramstyle = "M20K, no_rw_check" *) logic [VMAP_W-1:0] vmap_mem [0:VMAP_DEPTH-1];
    always_ff @(posedge clk) begin
        if (vmap_wr_en) begin
            vmap_mem[vmap_wr_addr] <= vmap_wr_data;
        end
        vmap_rd_data <= vmap_mem[vmap_rd_addr];
    end

    logic                   tag_wr_en;
    logic [SLOT_ADDR_W-1:0] tag_wr_addr;
    logic [TAG_W-1:0]       tag_wr_data;
    logic [SLOT_ADDR_W-1:0] tag_rd_addr;
    logic [TAG_W-1:0]       tag_rd_data;

    (* ramstyle = "M20K, no_rw_check" *) logic [TAG_W-1:0] tag_mem [0:NUM_SLOTS-1];
    always_ff @(posedge clk) begin
        if (tag_wr_en) begin
            tag_mem[tag_wr_addr] <= tag_wr_data;
        end
        tag_rd_data <= tag_mem[tag_rd_addr];
    end

    // (* preserve *) fabric FF stage breaking 16-deep tag_mem M20K cascade Tco
    (* preserve *) logic [VMAP_W-1:0] vmap_rd_pipe; // No sync reset
    (* preserve *) logic [TAG_W-1:0]  tag_rd_pipe;  // No sync reset

    logic [VMAP_W-1:0] vmap_word_latched;
    logic              cur_valid_r;
    logic              tag_match_r;
    logic              meta_set_valid;
    logic              meta_write_tag;

    // ------------------------------------------------------------------------
    // 512-bit Synchronous Read FIFO & Write Burst FIFO (128 x 512b = 16 M20K each)
    // Simple Dual-Port 1R/1W Synchronous RAMs (NO sync reset)
    // ------------------------------------------------------------------------
    // Read FIFO (EMIF readdata -> 512b-to-256b unpacker)
    logic               rd_fifo_push;
    logic [EMIF_W-1:0]  rd_fifo_wdata;
    logic               rd_fifo_pop;
    logic [EMIF_W-1:0]  rd_fifo_rdata;
    logic [FIFO_AW:0]   rd_fifo_wptr;
    logic [FIFO_AW:0]   rd_fifo_rptr;
    logic [FIFO_AW:0]   rd_fifo_count;
    logic               rd_fifo_empty;

    (* ramstyle = "M20K, no_rw_check" *) logic [EMIF_W-1:0] rd_fifo_mem [0:FIFO_DEPTH-1];
    logic [FIFO_AW-1:0] rd_fifo_raddr_next;
    always_ff @(posedge clk) begin
        if (rd_fifo_push) begin
            rd_fifo_mem[rd_fifo_wptr[FIFO_AW-1:0]] <= rd_fifo_wdata;
        end
        rd_fifo_rdata <= rd_fifo_mem[rd_fifo_raddr_next];
    end

    // Write FIFO (256b-to-512b packer -> EMIF burst write master)
    logic               wr_fifo_push;
    logic [EMIF_W-1:0]  wr_fifo_wdata;
    logic               wr_fifo_pop;
    logic [EMIF_W-1:0]  wr_fifo_rdata;
    logic [FIFO_AW:0]   wr_fifo_wptr;
    logic [FIFO_AW:0]   wr_fifo_rptr;
    logic [FIFO_AW:0]   wr_fifo_count;
    logic               wr_fifo_full;

    (* ramstyle = "M20K, no_rw_check" *) logic [EMIF_W-1:0] wr_fifo_mem [0:FIFO_DEPTH-1];
    logic [FIFO_AW-1:0] wr_fifo_raddr_next;
    always_ff @(posedge clk) begin
        if (wr_fifo_push) begin
            wr_fifo_mem[wr_fifo_wptr[FIFO_AW-1:0]] <= wr_fifo_wdata;
        end
        wr_fifo_rdata <= wr_fifo_mem[wr_fifo_raddr_next];
    end

    // ------------------------------------------------------------------------
    // Read Path State (Avalon-MM Read Master + 512b->256b Unpacker)
    // ------------------------------------------------------------------------
    logic [WORD_OFF_W:0] rd_cmd_word_off;    // 0..512
    logic [9:0]          rd_cmd_words_rem;   // 0..512
    logic                rd_cmd_active;
    logic [WORD_OFF_W-1:0] rd_cmd_addr_reg;
    logic [6:0]          rd_cmd_burst_reg;
    logic [FIFO_AW:0]    rd_emif_pending;    // In-flight EMIF beats not yet returned

    // 512->256 unpacker registers
    logic                rd_word_valid;
    logic                rd_half_sel;        // 0 = lower [255:0], 1 = upper [511:256]
    logic [EMIF_W-1:0]   rd_word_buf;        // No sync reset
    logic [10:0]         rd_stream_sent;
    logic                rd_fifo_rd_pending;

    // ------------------------------------------------------------------------
    // Write Path State (256b->512b Packer + Avalon-MM Write Burst Master)
    // ------------------------------------------------------------------------
    logic [10:0]         wr_stream_rcvd;
    logic                wr_pack_have_lo;
    logic [STREAM_W-1:0] wr_pack_lo_buf;     // No sync reset
    logic                wr_pack_done;

    logic [WORD_OFF_W:0] wr_cmd_word_off;    // 0..512
    logic [9:0]          wr_cmd_words_rem;   // 0..512
    logic                wr_burst_active;
    logic [WORD_OFF_W-1:0] wr_burst_addr_reg;
    logic [6:0]          wr_burst_len_reg;
    logic [6:0]          wr_burst_beats_rem;
    logic [EMIF_W-1:0]   wr_out_word_reg;    // Registered EMIF writedata (no sync reset)
    logic                wr_fifo_prefetch;   // 1-cycle sync RAM prefetch before burst starts

    // ------------------------------------------------------------------------
    // Channel Muxed Avalon-MM Helper Signals
    // ------------------------------------------------------------------------
    logic                sel_waitrequest;
    logic [EMIF_W-1:0]   sel_readdata;
    logic                sel_readdatavalid;
    logic                amm_rd_req;
    logic                amm_wr_req;
    logic [EMIF_ADDR_W-1:0] amm_addr_mux;
    logic [6:0]          amm_burst_mux;
    logic                amm_rd_fire;
    logic                amm_wr_fire;

    // Combinational helpers
    logic                job_params_ok;
    logic [9:0]          job_emif_words;
    logic [10:0]         job_stream_beats;
    logic [5:0]          job_last_bytes;
    logic [FIFO_AW:0]    rd_reserved;
    logic [FIFO_AW:0]    rd_free_slots;
    logic [6:0]          rd_next_burst;
    logic [6:0]          wr_next_burst;
    logic [STREAM_W-1:0] rd_half_raw;
    logic [STREAM_W-1:0] rd_half_masked;
    logic [STREAM_W-1:0] wr_in_masked;
    logic                rd_stream_fire;
    logic                rd_need_new_word;
    logic                wr_stream_fire;
    logic                wr_push_pair;
    logic                wr_push_odd_last;

    always_comb begin
        // --------------------------------------------------------------------
        // Job parameter validation & geometry (0 DSPs)
        // --------------------------------------------------------------------
        job_emif_words   = (n_llrs + 16'd63) >> 6;
        job_stream_beats = (n_llrs + 16'd31) >> 5;
        job_last_bytes   = (n_llrs[4:0] == 5'd0) ? 6'd32 : {1'b0, n_llrs[4:0]};

        if (job_op == OP_CLEAR_SLOT || job_op == OP_SCRUB_ALL) begin
            job_params_ok = 1'b1;
        end else if (flags_clear_ctx) begin
            job_params_ok = 1'b1;
        end else begin
            job_params_ok = (n_llrs != 16'd0) && (n_llrs <= MAX_N_LLRS[15:0]);
        end

        scrub_busy     = (state == ST_SCRUB);
        job_ready      = (state == ST_IDLE);
        slot_was_valid = slot_valid_reg;

        // --------------------------------------------------------------------
        // Validity Bitmap & Owner Tag RAM control (pure FF slot_reg -> 0 LUTs!)
        // --------------------------------------------------------------------
        vmap_rd_addr = slot_reg[SLOT_ADDR_W-1:VMAP_LOG2];
        tag_rd_addr  = slot_reg;

        vmap_wr_en   = 1'b0;
        vmap_wr_addr = '0;
        vmap_wr_data = '0;
        tag_wr_en    = 1'b0;
        tag_wr_addr  = slot_reg;
        tag_wr_data  = tag_reg;

        if (state == ST_SCRUB) begin
            vmap_wr_en   = 1'b1;
            vmap_wr_addr = scrub_addr;
            vmap_wr_data = {VMAP_W{1'b0}};
        end else if (state == ST_META_COMMIT) begin
            vmap_wr_en   = 1'b1;
            vmap_wr_addr = slot_reg[SLOT_ADDR_W-1:VMAP_LOG2];
            vmap_wr_data = vmap_word_latched;
            vmap_wr_data[slot_reg[VMAP_LOG2-1:0]] = meta_set_valid;
            tag_wr_en    = meta_write_tag;
        end

        // --------------------------------------------------------------------
        // Channel Selection & Avalon-MM Master Outputs
        // --------------------------------------------------------------------
        sel_waitrequest   = ch_reg ? ch1_amm_waitrequest   : ch0_amm_waitrequest;
        sel_readdata      = ch_reg ? ch1_amm_readdata      : ch0_amm_readdata;
        sel_readdatavalid = ch_reg ? ch1_amm_readdatavalid : ch0_amm_readdatavalid;

        amm_rd_req = (state == ST_READ_RUN) && rd_cmd_active;
        amm_wr_req = (state == ST_WRITE_RUN) && wr_burst_active;

        amm_rd_fire = amm_rd_req && !sel_waitrequest;
        amm_wr_fire = amm_wr_req && !sel_waitrequest;

        // Exact 25-bit EMIF word address: {local_slot_id[15:0], word_offset[8:0]}
        amm_addr_mux = '0;
        if (state == ST_READ_RUN) begin
            amm_addr_mux[LOCAL_SLOT_W + WORD_OFF_W - 1 : 0] = {local_slot_reg, rd_cmd_addr_reg};
            amm_burst_mux = rd_cmd_burst_reg;
        end else begin
            amm_addr_mux[LOCAL_SLOT_W + WORD_OFF_W - 1 : 0] = {local_slot_reg, wr_burst_addr_reg};
            amm_burst_mux = wr_burst_len_reg;
        end

        // Drive Channel 0 (TOP) and Channel 1 (BOT) Avalon-MM buses
        ch0_amm_read       = (!ch_reg) && amm_rd_req;
        ch0_amm_write      = (!ch_reg) && amm_wr_req;
        ch0_amm_address    = amm_addr_mux;
        ch0_amm_burstcount = amm_burst_mux;
        ch0_amm_writedata  = wr_out_word_reg;
        ch0_amm_byteenable = {EMIF_BYTES{1'b1}}; // ALWAYS full 64-byte enable (zero ECC RMW!)

        ch1_amm_read       = ch_reg && amm_rd_req;
        ch1_amm_write      = ch_reg && amm_wr_req;
        ch1_amm_address    = amm_addr_mux;
        ch1_amm_burstcount = amm_burst_mux;
        ch1_amm_writedata  = wr_out_word_reg;
        ch1_amm_byteenable = {EMIF_BYTES{1'b1}}; // ALWAYS full 64-byte enable (zero ECC RMW!)

        // --------------------------------------------------------------------
        // Read FIFO & 512b -> 256b Streaming Unpacker Control
        // --------------------------------------------------------------------
        rd_fifo_count = rd_fifo_wptr - rd_fifo_rptr;
        rd_fifo_empty = (rd_fifo_count == '0);
        rd_reserved   = rd_fifo_count + rd_emif_pending;
        rd_free_slots = FIFO_DEPTH[FIFO_AW:0] - rd_reserved;
        rd_next_burst = (rd_cmd_words_rem >= MAX_BURST[9:0]) ? MAX_BURST[6:0] : rd_cmd_words_rem[6:0];

        rd_fifo_push  = (state == ST_READ_RUN) && sel_readdatavalid;
        rd_fifo_wdata = sel_readdata;

        harq_rd_valid = (state == ST_READ_RUN) && rd_word_valid;
        harq_rd_last  = harq_rd_valid && ((rd_stream_sent + 11'd1) == num_stream_beats_reg);
        rd_half_raw   = rd_half_sel ? rd_word_buf[EMIF_W-1:STREAM_W] : rd_word_buf[STREAM_W-1:0];

        // Clean zero-mask for tail bytes >= n_llrs on final beat
        rd_half_masked = rd_half_raw;
        if (harq_rd_last) begin
            for (int b = 0; b < STREAM_BYTES; b++) begin
                if (b >= int'(last_stream_bytes_reg)) begin
                    rd_half_masked[b*8 +: 8] = 8'd0;
                end
            end
        end
        harq_rd_data = rd_half_masked;

        rd_stream_fire   = harq_rd_valid && harq_rd_ready;
        rd_need_new_word = (!rd_word_valid) ||
                           (rd_stream_fire && (rd_half_sel || harq_rd_last));
        rd_fifo_pop      = (state == ST_READ_RUN) && !rd_fifo_empty &&
                           !rd_fifo_rd_pending && rd_need_new_word &&
                           !(rd_stream_fire && harq_rd_last);
        rd_fifo_raddr_next = rd_fifo_rptr[FIFO_AW-1:0];

        // --------------------------------------------------------------------
        // Write FIFO & 256b -> 512b Streaming Packer Control
        // --------------------------------------------------------------------
        wr_fifo_count = wr_fifo_wptr - wr_fifo_rptr;
        wr_fifo_full  = (wr_fifo_count >= (FIFO_DEPTH[FIFO_AW:0] - 8'd2));
        wr_next_burst = (wr_cmd_words_rem >= MAX_BURST[9:0]) ? MAX_BURST[6:0] : wr_cmd_words_rem[6:0];

        harq_wr_ready  = (state == ST_WRITE_RUN) && !wr_pack_done && !wr_fifo_full;
        wr_stream_fire = harq_wr_valid && harq_wr_ready;

        // Clean zero-mask for tail bytes >= n_llrs on final incoming stream beat
        wr_in_masked = harq_wr_data;
        if ((wr_stream_rcvd + 11'd1) == num_stream_beats_reg) begin
            for (int b = 0; b < STREAM_BYTES; b++) begin
                if (b >= int'(last_stream_bytes_reg)) begin
                    wr_in_masked[b*8 +: 8] = 8'd0;
                end
            end
        end

        wr_push_pair     = wr_stream_fire && wr_pack_have_lo;
        wr_push_odd_last = wr_stream_fire && !wr_pack_have_lo &&
                           ((wr_stream_rcvd + 11'd1) == num_stream_beats_reg);
        wr_fifo_push     = wr_push_pair || wr_push_odd_last;
        wr_fifo_wdata    = wr_push_pair ? {wr_in_masked, wr_pack_lo_buf}
                                        : {{STREAM_W{1'b0}}, wr_in_masked};

        // Write FIFO pop: prefetch 1st word before asserting amm_write, then advance on amm_wr_fire
        wr_fifo_pop = (state == ST_WRITE_RUN) &&
                      (wr_fifo_prefetch ||
                       (amm_wr_fire && (wr_burst_beats_rem > 7'd1)));
        wr_fifo_raddr_next = wr_fifo_pop ? (wr_fifo_rptr[FIFO_AW-1:0] + 1'b1)
                                         : wr_fifo_rptr[FIFO_AW-1:0];
    end

    // ------------------------------------------------------------------------
    // Wide Datapath Registers (NO synchronous reset)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (state == ST_LOOKUP_RD) begin
            vmap_rd_pipe <= vmap_rd_data;
            tag_rd_pipe  <= tag_rd_data;
        end
        if (rd_fifo_rd_pending) begin
            rd_word_buf <= rd_fifo_rdata;
        end
        if (wr_stream_fire && !wr_pack_have_lo) begin
            wr_pack_lo_buf <= wr_in_masked;
        end
        if (wr_fifo_prefetch || (amm_wr_fire && (wr_burst_beats_rem > 7'd1))) begin
            wr_out_word_reg <= wr_fifo_rdata;
        end
    end

    // ------------------------------------------------------------------------
    // Main Control FSM & Telemetry Counters
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state                 <= ST_SCRUB;
            scrub_from_job        <= 1'b0;
            scrub_addr            <= '0;
            job_done              <= 1'b0;
            job_err               <= 1'b0;
            slot_valid_reg        <= 1'b0;
            op_reg                <= OP_READ_COMBINE_IN;
            slot_reg              <= '0;
            ch_reg                <= 1'b0;
            local_slot_reg        <= '0;
            tag_reg               <= '0;
            n_llrs_reg            <= 16'd0;
            comb_in_reg           <= 1'b0;
            clear_ctx_reg         <= 1'b0;
            num_emif_words_reg    <= 10'd0;
            num_stream_beats_reg  <= 11'd0;
            last_stream_bytes_reg <= 6'd0;
            vmap_word_latched     <= '0;
            cur_valid_r           <= 1'b0;
            tag_match_r           <= 1'b0;
            meta_set_valid        <= 1'b0;
            meta_write_tag        <= 1'b0;
            rd_fifo_wptr          <= '0;
            rd_fifo_rptr          <= '0;
            wr_fifo_wptr          <= '0;
            wr_fifo_rptr          <= '0;
            rd_cmd_word_off       <= '0;
            rd_cmd_words_rem      <= 10'd0;
            rd_cmd_active         <= 1'b0;
            rd_cmd_addr_reg       <= '0;
            rd_cmd_burst_reg      <= 7'd0;
            rd_emif_pending       <= '0;
            rd_word_valid         <= 1'b0;
            rd_half_sel           <= 1'b0;
            rd_stream_sent        <= 11'd0;
            rd_fifo_rd_pending    <= 1'b0;
            wr_stream_rcvd        <= 11'd0;
            wr_pack_have_lo       <= 1'b0;
            wr_pack_done          <= 1'b0;
            wr_cmd_word_off       <= '0;
            wr_cmd_words_rem      <= 10'd0;
            wr_burst_active       <= 1'b0;
            wr_burst_addr_reg     <= '0;
            wr_burst_len_reg      <= 7'd0;
            wr_burst_beats_rem    <= 7'd0;
            wr_fifo_prefetch      <= 1'b0;
            rd_beats              <= 32'd0;
            wr_beats              <= 32'd0;
            ch0_rd_beats          <= 32'd0;
            ch1_rd_beats          <= 32'd0;
            ch0_wr_beats          <= 32'd0;
            ch1_wr_beats          <= 32'd0;
            fast_path_hits        <= 32'd0;
            combine_hits          <= 32'd0;
            isolation_clears      <= 32'd0;
        end else begin
            job_done         <= 1'b0;
            job_err          <= 1'b0;
            wr_fifo_prefetch <= 1'b0;

            // Read/Write FIFO pointer updates
            if (rd_fifo_push) begin
                rd_fifo_wptr <= rd_fifo_wptr + 1'b1;
                rd_beats     <= rd_beats + 32'd1;
                if (ch_reg) ch1_rd_beats <= ch1_rd_beats + 32'd1;
                else        ch0_rd_beats <= ch0_rd_beats + 32'd1;
            end
            if (rd_fifo_pop) begin
                rd_fifo_rptr <= rd_fifo_rptr + 1'b1;
            end
            rd_fifo_rd_pending <= rd_fifo_pop;

            if (wr_fifo_push) begin
                wr_fifo_wptr <= wr_fifo_wptr + 1'b1;
            end
            if (wr_fifo_pop) begin
                wr_fifo_rptr <= wr_fifo_rptr + 1'b1;
            end
            if (amm_wr_fire) begin
                wr_beats <= wr_beats + 32'd1;
                if (ch_reg) ch1_wr_beats <= ch1_wr_beats + 32'd1;
                else        ch0_wr_beats <= ch0_wr_beats + 32'd1;
            end

            // Track in-flight EMIF read beats
            case ({amm_rd_fire, rd_fifo_push})
                2'b10:   rd_emif_pending <= rd_emif_pending + {1'b0, rd_cmd_burst_reg};
                2'b01:   rd_emif_pending <= rd_emif_pending - 1'b1;
                2'b11:   rd_emif_pending <= rd_emif_pending + {1'b0, rd_cmd_burst_reg} - 1'b1;
                default: ;
            endcase

            case (state)
                // ------------------------------------------------------------
                // Hardware Reset / Software SCRUB_ALL Validity Sweep (2,048 cyc)
                // ------------------------------------------------------------
                ST_SCRUB: begin
                    if (scrub_addr == {VMAP_AW{1'b1}}) begin
                        if (scrub_from_job) begin
                            job_done       <= 1'b1;
                            slot_valid_reg <= 1'b0;
                            scrub_from_job <= 1'b0;
                        end
                        state <= ST_IDLE;
                    end else begin
                        scrub_addr <= scrub_addr + 1'b1;
                    end
                end

                // ------------------------------------------------------------
                // Idle: Accept Job & Launch On-Chip Validity/Tag Lookup
                // ------------------------------------------------------------
                ST_IDLE: begin
                    rd_fifo_wptr       <= '0;
                    rd_fifo_rptr       <= '0;
                    wr_fifo_wptr       <= '0;
                    wr_fifo_rptr       <= '0;
                    rd_emif_pending    <= '0;
                    rd_cmd_active      <= 1'b0;
                    rd_word_valid      <= 1'b0;
                    rd_fifo_rd_pending <= 1'b0;
                    wr_burst_active    <= 1'b0;
                    wr_pack_have_lo    <= 1'b0;
                    wr_pack_done       <= 1'b0;

                    if (job_valid) begin
                        if (!job_params_ok) begin
                            job_done       <= 1'b1;
                            job_err        <= 1'b1;
                            slot_valid_reg <= 1'b0;
                        end else if (job_op == OP_SCRUB_ALL) begin
                            scrub_addr     <= '0;
                            scrub_from_job <= 1'b1;
                            state          <= ST_SCRUB;
                        end else begin
                            op_reg                <= job_op;
                            slot_reg              <= absolute_cb_id;
                            ch_reg                <= absolute_cb_id[0];
                            local_slot_reg        <= absolute_cb_id[SLOT_ADDR_W-1:1];
                            tag_reg               <= harq_id[TAG_W-1:0];
                            n_llrs_reg            <= n_llrs;
                            comb_in_reg           <= flags_combine_in;
                            clear_ctx_reg         <= flags_clear_ctx;
                            num_emif_words_reg    <= job_emif_words;
                            num_stream_beats_reg  <= job_stream_beats;
                            last_stream_bytes_reg <= job_last_bytes;
                            // Pure registered slot_reg drives vmap_mem & tag_mem in ST_LOOKUP_ADDR;
                            // register M20K outputs into fabric FFs in ST_LOOKUP_RD before eval!
                            state                 <= ST_LOOKUP_ADDR;
                        end
                    end
                end

                // ------------------------------------------------------------
                // Pipeline Stage 0: Present Pure FF slot_reg to M20K Read Ports
                // ------------------------------------------------------------
                ST_LOOKUP_ADDR: begin
                    state <= ST_LOOKUP_RD;
                end

                // ------------------------------------------------------------
                // Pipeline Stage 1: Register M20K Cascade Outputs (0 LUTs after M20K!)
                // ------------------------------------------------------------
                ST_LOOKUP_RD: begin
                    state <= ST_LOOKUP_CHK;
                end

                // ------------------------------------------------------------
                // Pipeline Stage 2: Extract 1-bit cur_valid & tag_match (<=3 LUTs!)
                // ------------------------------------------------------------
                ST_LOOKUP_CHK: begin
                    cur_valid_r       <= vmap_rd_pipe[slot_reg[VMAP_LOG2-1:0]];
                    tag_match_r       <= (tag_rd_pipe == tag_reg);
                    vmap_word_latched <= vmap_rd_pipe;
                    state             <= ST_LOOKUP_EVAL;
                end

                // ------------------------------------------------------------
                // Evaluate Validity Bitmap & Owner Tag (HARQ-003 / HARQ-004)
                // ------------------------------------------------------------
                ST_LOOKUP_EVAL: begin
                    logic cur_valid;
                    logic tag_match;
                    cur_valid = cur_valid_r;
                    tag_match = tag_match_r;

                    case (op_reg)
                        OP_CLEAR_SLOT: begin
                            slot_valid_reg   <= cur_valid;
                            meta_set_valid   <= 1'b0;
                            meta_write_tag   <= 1'b0;
                            isolation_clears <= isolation_clears + 32'd1;
                            state            <= ST_META_COMMIT;
                        end

                        OP_READ_COMBINE_IN: begin
                            if (clear_ctx_reg) begin
                                slot_valid_reg   <= 1'b0;
                                meta_set_valid   <= 1'b0;
                                meta_write_tag   <= 1'b0;
                                isolation_clears <= isolation_clears + 32'd1;
                                state            <= ST_META_COMMIT;
                            end else if (!comb_in_reg || !cur_valid) begin
                                // Zero-read RV0 fast path: skip DDR4 read completely!
                                slot_valid_reg <= 1'b0;
                                fast_path_hits <= fast_path_hits + 32'd1;
                                job_done       <= 1'b1;
                                state          <= ST_IDLE;
                            end else if (!tag_match) begin
                                // Cross-owner isolation violation: clear stale slot, zero leakage!
                                slot_valid_reg   <= 1'b0;
                                meta_set_valid   <= 1'b0;
                                meta_write_tag   <= 1'b0;
                                isolation_clears <= isolation_clears + 32'd1;
                                state            <= ST_META_COMMIT;
                            end else begin
                                // Valid combine-in hit -> stream from DDR4!
                                slot_valid_reg   <= 1'b1;
                                combine_hits     <= combine_hits + 32'd1;
                                rd_cmd_word_off  <= '0;
                                rd_cmd_words_rem <= num_emif_words_reg;
                                rd_cmd_active    <= 1'b0;
                                rd_word_valid    <= 1'b0;
                                rd_half_sel      <= 1'b0;
                                rd_stream_sent   <= 11'd0;
                                state            <= ST_READ_RUN;
                            end
                        end

                        OP_WRITE_COMBINE_OUT: begin
                            if (clear_ctx_reg) begin
                                // ABI v1 clear semantics: invalidate slot, do not retain stale data
                                slot_valid_reg   <= 1'b0;
                                meta_set_valid   <= 1'b0;
                                meta_write_tag   <= 1'b0;
                                isolation_clears <= isolation_clears + 32'd1;
                                state            <= ST_META_COMMIT;
                            end else begin
                                slot_valid_reg     <= cur_valid;
                                wr_stream_rcvd     <= 11'd0;
                                wr_pack_have_lo    <= 1'b0;
                                wr_pack_done       <= 1'b0;
                                wr_cmd_word_off    <= '0;
                                wr_cmd_words_rem   <= num_emif_words_reg;
                                wr_burst_active    <= 1'b0;
                                wr_burst_beats_rem <= 7'd0;
                                state              <= ST_WRITE_RUN;
                            end
                        end

                        default: state <= ST_IDLE;
                    endcase
                end

                // ------------------------------------------------------------
                // Streaming DDR4 Read Burst Master + 512b -> 256b Unpacker
                // ------------------------------------------------------------
                ST_READ_RUN: begin
                    // 1. Issue row-aligned 64-beat read bursts when FIFO space reserved
                    if (rd_cmd_active) begin
                        if (amm_rd_fire) begin
                            rd_cmd_word_off  <= rd_cmd_word_off + {3'd0, rd_cmd_burst_reg};
                            rd_cmd_words_rem <= rd_cmd_words_rem - {3'd0, rd_cmd_burst_reg};
                            rd_cmd_active    <= 1'b0;
                        end
                    end else if ((rd_cmd_words_rem != 10'd0) &&
                                 (rd_free_slots >= {1'b0, rd_next_burst})) begin
                        rd_cmd_addr_reg  <= rd_cmd_word_off[WORD_OFF_W-1:0];
                        rd_cmd_burst_reg <= rd_next_burst;
                        rd_cmd_active    <= 1'b1;
                    end

                    // 2. 512b -> 256b streaming unpacker
                    if (rd_fifo_rd_pending) begin
                        rd_word_valid <= 1'b1;
                        rd_half_sel   <= 1'b0;
                    end else if (rd_stream_fire) begin
                        if (harq_rd_last) begin
                            rd_word_valid <= 1'b0;
                        end else if (!rd_half_sel) begin
                            rd_half_sel <= 1'b1;
                        end else begin
                            rd_word_valid <= 1'b0;
                        end
                    end

                    if (rd_stream_fire) begin
                        rd_stream_sent <= rd_stream_sent + 11'd1;
                        if (harq_rd_last) begin
                            job_done <= 1'b1;
                            state    <= ST_IDLE;
                        end
                    end
                end

                // ------------------------------------------------------------
                // 256b -> 512b Packer + Store-and-Forward 4 KiB Write Burst Master
                // ------------------------------------------------------------
                ST_WRITE_RUN: begin
                    // 1. Upstream 256b -> 512b packer
                    if (wr_stream_fire) begin
                        wr_stream_rcvd <= wr_stream_rcvd + 11'd1;
                        if ((wr_stream_rcvd + 11'd1) == num_stream_beats_reg) begin
                            wr_pack_have_lo <= 1'b0;
                            wr_pack_done    <= 1'b1;
                        end else begin
                            wr_pack_have_lo <= ~wr_pack_have_lo;
                        end
                    end

                    // 2. Store-and-forward Avalon-MM 64-beat write burst engine
                    if (wr_fifo_prefetch) begin
                        // First beat of burst latched into wr_out_word_reg on this edge
                        wr_burst_active <= 1'b1;
                    end else if (wr_burst_active) begin
                        if (amm_wr_fire) begin
                            if (wr_burst_beats_rem == 7'd1) begin
                                wr_burst_active  <= 1'b0;
                                wr_cmd_word_off  <= wr_cmd_word_off + {3'd0, wr_burst_len_reg};
                                wr_cmd_words_rem <= wr_cmd_words_rem - {3'd0, wr_burst_len_reg};
                                if (wr_cmd_words_rem == {3'd0, wr_burst_len_reg}) begin
                                    // All DDR4 write beats accepted -> commit valid + owner tag!
                                    meta_set_valid <= 1'b1;
                                    meta_write_tag <= 1'b1;
                                    state          <= ST_META_COMMIT;
                                end
                            end else begin
                                wr_burst_beats_rem <= wr_burst_beats_rem - 7'd1;
                            end
                        end
                    end else if ((wr_cmd_words_rem != 10'd0) &&
                                 (wr_fifo_count >= {1'b0, wr_next_burst})) begin
                        // Full burst is buffered in wr_fifo -> prefetch word 0 and launch!
                        wr_burst_addr_reg  <= wr_cmd_word_off[WORD_OFF_W-1:0];
                        wr_burst_len_reg   <= wr_next_burst;
                        wr_burst_beats_rem <= wr_next_burst;
                        wr_fifo_prefetch   <= 1'b1;
                    end
                end

                // ------------------------------------------------------------
                // Commit Updated Validity Bit (& Owner Tag) to On-Chip M20K
                // ------------------------------------------------------------
                ST_META_COMMIT: begin
                    job_done <= 1'b1;
                    state    <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
