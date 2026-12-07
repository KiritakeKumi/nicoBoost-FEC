// SPDX-License-Identifier: GPL-3.0-only
// Copyright (c) 2026 nicoBoost-FEC Contributors
// Offline Unit Tests for liba10fec (ABI v1 packing, HARQ CSR parsing, batch chunking,
// DMA ring safe-init & drain-to-zero, MSB-first bit helpers).
// Requires NO PCIe hardware or root privileges.

#define _GNU_SOURCE
#include "liba10fec.h"

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg)                                                           \
    do {                                                                           \
        if (!(cond)) {                                                             \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));      \
            g_fail++;                                                              \
            return;                                                                \
        }                                                                          \
    } while (0)

static void test_abi_wire_offsets(void) {
    CHECK(sizeof(struct a10fec_desc_v1) == 128u, "desc size == 128");
    CHECK(sizeof(struct a10fec_comp_v1) == 64u, "comp size == 64");

    CHECK(offsetof(struct a10fec_desc_v1, magic)           == 0u,  "desc.magic == 0");
    CHECK(offsetof(struct a10fec_desc_v1, version)         == 4u,  "desc.version == 4");
    CHECK(offsetof(struct a10fec_desc_v1, op_type)         == 6u,  "desc.op_type == 6");
    CHECK(offsetof(struct a10fec_desc_v1, flags)           == 7u,  "desc.flags == 7");
    CHECK(offsetof(struct a10fec_desc_v1, cookie)          == 8u,  "desc.cookie == 8");
    CHECK(offsetof(struct a10fec_desc_v1, src_addr)        == 16u, "desc.src_addr == 16");
    CHECK(offsetof(struct a10fec_desc_v1, dst_addr)        == 24u, "desc.dst_addr == 24");
    CHECK(offsetof(struct a10fec_desc_v1, src_length)      == 32u, "desc.src_length == 32");
    CHECK(offsetof(struct a10fec_desc_v1, dst_length)      == 36u, "desc.dst_length == 36");
    CHECK(offsetof(struct a10fec_desc_v1, bg)              == 40u, "desc.bg == 40");
    CHECK(offsetof(struct a10fec_desc_v1, z)               == 41u, "desc.z == 41");
    CHECK(offsetof(struct a10fec_desc_v1, rv)              == 43u, "desc.rv == 43");
    CHECK(offsetof(struct a10fec_desc_v1, e)               == 44u, "desc.e == 44");
    CHECK(offsetof(struct a10fec_desc_v1, ncb)             == 48u, "desc.ncb == 48");
    CHECK(offsetof(struct a10fec_desc_v1, n_filler)        == 52u, "desc.n_filler == 52");
    CHECK(offsetof(struct a10fec_desc_v1, q_m)             == 54u, "desc.q_m == 54");
    CHECK(offsetof(struct a10fec_desc_v1, reserved_mode)   == 55u, "desc.reserved_mode == 55");
    CHECK(offsetof(struct a10fec_desc_v1, cb_mode)         == 56u, "desc.cb_mode == 56");
    CHECK(offsetof(struct a10fec_desc_v1, cb_index)        == 57u, "desc.cb_index == 57");
    CHECK(offsetof(struct a10fec_desc_v1, crc_request)     == 59u, "desc.crc_request == 59");
    CHECK(offsetof(struct a10fec_desc_v1, iteration_limit) == 60u, "desc.iteration_limit == 60");
    CHECK(offsetof(struct a10fec_desc_v1, early_stop)      == 62u, "desc.early_stop == 62");
    CHECK(offsetof(struct a10fec_desc_v1, reserved_early)  == 63u, "desc.reserved_early == 63");
    CHECK(offsetof(struct a10fec_desc_v1, absolute_cb_id)  == 64u, "desc.absolute_cb_id == 64");
    CHECK(offsetof(struct a10fec_desc_v1, harq_id)         == 72u, "desc.harq_id == 72");
    CHECK(offsetof(struct a10fec_desc_v1, reserved_tail)   == 80u, "desc.reserved_tail == 80");

    CHECK(offsetof(struct a10fec_comp_v1, magic)             == 0u,  "comp.magic == 0");
    CHECK(offsetof(struct a10fec_comp_v1, version)           == 4u,  "comp.version == 4");
    CHECK(offsetof(struct a10fec_comp_v1, status)            == 6u,  "comp.status == 6");
    CHECK(offsetof(struct a10fec_comp_v1, reserved)          == 7u,  "comp.reserved == 7");
    CHECK(offsetof(struct a10fec_comp_v1, cookie)            == 8u,  "comp.cookie == 8");
    CHECK(offsetof(struct a10fec_comp_v1, output_length)     == 16u, "comp.output_length == 16");
    CHECK(offsetof(struct a10fec_comp_v1, crc_result)        == 20u, "comp.crc_result == 20");
    CHECK(offsetof(struct a10fec_comp_v1, actual_iterations) == 21u, "comp.actual_iterations == 21");
    CHECK(offsetof(struct a10fec_comp_v1, error_code)        == 23u, "comp.error_code == 23");
    CHECK(offsetof(struct a10fec_comp_v1, error_message)     == 25u, "comp.error_message == 25");
    CHECK(offsetof(struct a10fec_comp_v1, reserved_tail)     == 57u, "comp.reserved_tail == 57");

    // Verify BAR2 HARQ CSR addresses match fec_avmm_engine.sv (0x13C..0x14C)
    CHECK(A10FEC_CSR_HARQ_STATUS           == 0x13Cu, "CSR HARQ_STATUS == 0x13C");
    CHECK(A10FEC_CSR_HARQ_FAST_PATH_HITS   == 0x140u, "CSR HARQ_FAST_PATH_HITS == 0x140");
    CHECK(A10FEC_CSR_HARQ_CH0_BEATS        == 0x144u, "CSR HARQ_CH0_BEATS == 0x144");
    CHECK(A10FEC_CSR_HARQ_CH1_BEATS        == 0x148u, "CSR HARQ_CH1_BEATS == 0x148");
    CHECK(A10FEC_CSR_HARQ_ISOLATION_CLEARS == 0x14Cu, "CSR HARQ_ISOLATION_CLEARS == 0x14C");
    CHECK(A10FEC_CTRL_HARQ_SCRUB           == (1u << 3), "FEC_CTRL[3] == HARQ_SCRUB");

    g_pass++;
}

static void test_harq_status_parsing(void) {
    // Construct Phase 3B BAR2 0x13C word:
    //   top_cal_ok=1, bot_cal_ok=1, scrub_done=1, has_harq=1, num_dec_cores=4, combine_hits=0x1234
    uint32_t raw_status = A10FEC_HARQ_TOP_CAL_OK | A10FEC_HARQ_BOT_CAL_OK |
                          A10FEC_HARQ_SCRUB_DONE | A10FEC_HARQ_CAP_BIT |
                          (4u << 8) | (0x1234u << 16);
    uint32_t ch0_beats  = (0x0198u << 16) | 0x0080u; // wr=408, rd=128
    uint32_t ch1_beats  = (0x0200u << 16) | 0x00C0u; // wr=512, rd=192

    a10fec_harq_status_t st;
    a10fec_parse_harq_status(raw_status, 98765u, ch0_beats, ch1_beats, 42u, &st);

    CHECK(st.raw_status == raw_status, "raw_status preserved");
    CHECK(st.has_harq && st.top_cal_ok && st.bot_cal_ok && st.scrub_done, "healthy DDR4 HARQ flags");
    CHECK(!st.top_cal_fail && !st.bot_cal_fail && !st.top_ecc_irq && !st.bot_ecc_irq, "no fail/ECC flags");
    CHECK(st.num_dec_cores == 4u, "num_dec_cores == 4");
    CHECK(st.combine_hits == 0x1234u, "combine_hits == 0x1234");
    CHECK(st.fast_path_hits == 98765u, "fast_path_hits == 98765");
    CHECK(st.ch0_rd_beats == 0x0080u && st.ch0_wr_beats == 0x0198u, "ch0 rd/wr beats");
    CHECK(st.ch1_rd_beats == 0x00C0u && st.ch1_wr_beats == 0x0200u, "ch1 rd/wr beats");
    CHECK(st.isolation_clears == 42u, "isolation_clears == 42");

    // Verify failure & ECC bits decode cleanly
    uint32_t fail_raw = A10FEC_HARQ_TOP_CAL_FAIL | A10FEC_HARQ_BOT_CAL_FAIL |
                        A10FEC_HARQ_TOP_ECC_IRQ | A10FEC_HARQ_BOT_ECC_IRQ;
    a10fec_parse_harq_status(fail_raw, 0u, 0u, 0u, 0u, &st);
    CHECK(!st.has_harq && !st.top_cal_ok && !st.bot_cal_ok && !st.scrub_done, "uncalibrated flags");
    CHECK(st.top_cal_fail && st.bot_cal_fail && st.top_ecc_irq && st.bot_ecc_irq, "fail/ECC bits set");

    g_pass++;
}

static void test_lifting_sizes_and_geometry(void) {
    static const uint16_t valid_z[51] = {
        2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 18, 20, 22, 24, 26,
        28, 30, 32, 36, 40, 44, 48, 52, 56, 60, 64, 72, 80, 88, 96, 104, 112, 120,
        128, 144, 160, 176, 192, 208, 224, 240, 256, 288, 320, 352, 384
    };
    unsigned count_valid = 0u;
    for (uint16_t z = 0u; z <= 512u; z++) {
        if (a10fec_is_valid_z(z)) {
            count_valid++;
        }
    }
    CHECK(count_valid == 51u, "exact 51 valid lifting sizes in 0..512");

    for (unsigned i = 0u; i < 51u; i++) {
        uint16_t z = valid_z[i];
        CHECK(a10fec_is_valid_z(z), "listed Z must be valid");
        CHECK(a10fec_k_bits(1u, z) == 22u * z, "BG1 K == 22*Z");
        CHECK(a10fec_k_bits(2u, z) == 10u * z, "BG2 K == 10*Z");
        CHECK(a10fec_n_short_bits(1u, z) == 66u * z, "BG1 N_short == 66*Z");
        CHECK(a10fec_n_short_bits(2u, z) == 50u * z, "BG2 N_short == 50*Z");
    }

    CHECK(!a10fec_is_valid_z(0u), "Z=0 invalid");
    CHECK(!a10fec_is_valid_z(1u), "Z=1 invalid");
    CHECK(!a10fec_is_valid_z(17u), "Z=17 invalid");
    CHECK(!a10fec_is_valid_z(383u), "Z=383 invalid");
    CHECK(!a10fec_is_valid_z(385u), "Z=385 invalid");
    CHECK(a10fec_k_bits(3u, 384u) == 0u, "BG3 K == 0");

    g_pass++;
}

static void test_encode_desc_packing(void) {
    struct a10fec_desc_v1 d;
    uint8_t dummy_src[1056] = {0};
    uint8_t dummy_dst[4096] = {0};

    a10fec_encode_params_t p = {
        .bg          = 1u,
        .z           = 384u,
        .rv          = 0u,
        .q_m         = 1u,
        .n_filler    = 0u,
        .e_bits      = 0u,
        .ncb         = 0u,
        .crc_request = A10FEC_CRC_NONE,
        .cb_index    = 7u,
        .src         = dummy_src,
        .src_len     = 1056u,
        .dst         = dummy_dst,
        .dst_cap     = 3168u,
    };
    memset(&d, 0xAA, sizeof(d));
    CHECK(a10fec_fill_encode_desc(&d, &p, 0x123456789ABCDEF0ull, 0x100u, 0x1000u) == 0,
          "valid raw BG1 Z=384 encode desc");
    CHECK(d.magic == A10FEC_DESC_MAGIC, "desc magic");
    CHECK(d.version == A10FEC_PROTO_VER, "desc version");
    CHECK(d.op_type == A10FEC_OP_LDPC_ENCODE, "desc op_type");
    CHECK(d.cookie == 0x123456789ABCDEF0ull, "desc cookie");
    CHECK(d.src_length == 1056u && d.dst_length == 3168u, "desc lengths");
    CHECK(d.e == 25344u && d.ncb == 25344u, "shorthand e & ncb resolved to 66*384");
    CHECK(d.cb_mode == A10FEC_CB_MODE_CB && d.cb_index == 7u, "cb mode & index");
    CHECK(d.reserved_mode == 0u && d.reserved_early == 0u, "reserved bytes zero");
    for (unsigned i = 0u; i < sizeof(d.reserved_tail); i++) {
        CHECK(d.reserved_tail[i] == 0u, "reserved_tail zero");
    }

    a10fec_encode_params_t p2 = p;
    p2.rv          = 2u;
    p2.q_m         = 6u;
    p2.n_filler    = 16u;
    p2.e_bits      = 12000u;
    p2.crc_request = A10FEC_CRC_ATTACH_24B;
    p2.src_len     = (8448u - 16u - 24u + 7u) / 8u;
    p2.dst_cap     = 1500u;
    CHECK(a10fec_fill_encode_desc(&d, &p2, 42ull, 0x200u, 0x800u) == 0, "valid full-chain encode desc");
    CHECK(d.src_length == 1051u && d.dst_length == 1500u, "full-chain src/dst len");
    CHECK(d.crc_request == A10FEC_CRC_ATTACH_24B && d.n_filler == 16u, "crc & filler");

    a10fec_encode_params_t bad = p;
    bad.z = 17u;
    CHECK(a10fec_fill_encode_desc(&d, &bad, 1ull, 0x100u, 0x1000u) == -EINVAL, "reject invalid Z");

    bad = p; bad.q_m = 3u;
    CHECK(a10fec_fill_encode_desc(&d, &bad, 1ull, 0x100u, 0x1000u) == -EINVAL, "reject q_m=3");

    bad = p; bad.q_m = 6u; bad.e_bits = 100u;
    CHECK(a10fec_fill_encode_desc(&d, &bad, 1ull, 0x100u, 0x1000u) == -EINVAL, "reject E % q_m != 0");

    bad = p; bad.crc_request = A10FEC_CRC_CHECK_24B;
    CHECK(a10fec_fill_encode_desc(&d, &bad, 1ull, 0x100u, 0x1000u) == -EINVAL, "reject CHECK_24B on encode");

    bad = p; bad.src_len = 1055u;
    CHECK(a10fec_fill_encode_desc(&d, &bad, 1ull, 0x100u, 0x1000u) == -EINVAL, "reject wrong src_len");

    bad = p; bad.dst_cap = 3167u;
    CHECK(a10fec_fill_encode_desc(&d, &bad, 1ull, 0x100u, 0x1000u) == -EINVAL, "reject small dst_cap");

    CHECK(a10fec_fill_encode_desc(&d, &p, 1ull, 0x120u, 0x1000u) == -EINVAL, "reject unaligned src_off");
    CHECK(a10fec_fill_encode_desc(&d, &p, 1ull, 0x0u, 0x1000u) == -EINVAL, "reject zero src_off");

    g_pass++;
}

static void test_decode_desc_packing_and_harq_flags(void) {
    struct a10fec_desc_v1 d;
    int8_t  llrs[25344] = {0};
    uint8_t out[1056]   = {0};

    // 1. HARQ combine-in BG1 Z=384 CHECK_24B (with even/odd DDR4 channel striping IDs)
    a10fec_decode_params_t p = {
        .bg              = 1u,
        .z               = 384u,
        .rv              = 2u,
        .q_m             = 6u,
        .n_filler        = 0u,
        .e_bits          = 12672u,
        .ncb             = 25344u,
        .crc_request     = A10FEC_CRC_CHECK_24B,
        .iteration_limit = 10u,
        .early_stop      = 1u,
        .flags           = A10FEC_DESC_FLAG_HARQ_COMBINE_IN,
        .cb_index        = 3u,
        .absolute_cb_id  = 131071ull, // max 17-bit slot (BOT DDR4 ch1)
        .harq_id         = 0xABull,
        .llrs            = llrs,
        .dst             = out,
        .dst_cap         = 1056u,
    };
    memset(&d, 0x55, sizeof(d));
    CHECK(a10fec_fill_decode_desc(&d, &p, 0xBEEFull, 0x100u, 0x7000u) == 0, "valid BG1 Z=384 decode desc");
    CHECK(d.op_type == A10FEC_OP_LDPC_DECODE, "decode op_type");
    CHECK(d.src_length == 12672u, "decode src_length == E bytes");
    CHECK(d.dst_length == 1056u, "CHECK_24B dst_length == (K-filler+7)/8");
    CHECK(d.cb_mode == A10FEC_CB_MODE_CB, "decode cb_mode == CB");
    CHECK(d.flags == A10FEC_DESC_FLAG_HARQ_COMBINE_IN, "decode HARQ combine-in flag");
    CHECK(d.iteration_limit == 10u && d.early_stop == 1u, "decode iter & early_stop");
    CHECK(d.absolute_cb_id == 131071ull && d.harq_id == 0xABull, "decode HARQ slot & tag");
    CHECK(d.reserved_mode == 0u && d.reserved_early == 0u, "decode reserved zero");

    // 2. CRC_DROP_24B: Phase 3B fec_avmm_engine expects dst_length == (K' - 24 + 7) / 8!
    a10fec_decode_params_t p_drop = p;
    p_drop.crc_request = A10FEC_CRC_DROP_24B;
    p_drop.flags       = A10FEC_DESC_FLAG_HARQ_CLEAR;
    p_drop.dst_cap     = 1053u;
    CHECK(a10fec_fill_decode_desc(&d, &p_drop, 1ull, 0x100u, 0x7000u) == 0, "valid DROP_24B + HARQ_CLEAR");
    CHECK(d.dst_length == 1053u, "Phase 3B DROP_24B dst_length == (K'-24+7)/8");
    CHECK(d.flags == A10FEC_DESC_FLAG_HARQ_CLEAR, "HARQ_CLEAR flag set");

    // 3. Error cases
    a10fec_decode_params_t bad = p;
    bad.crc_request = A10FEC_CRC_ATTACH_24B;
    CHECK(a10fec_fill_decode_desc(&d, &bad, 1ull, 0x100u, 0x7000u) == -EINVAL, "reject ATTACH_24B on decode");

    bad = p; bad.flags = 0x04u;
    CHECK(a10fec_fill_decode_desc(&d, &bad, 1ull, 0x100u, 0x7000u) == -EINVAL, "reject reserved flag bit");

    bad = p; bad.early_stop = 2u;
    CHECK(a10fec_fill_decode_desc(&d, &bad, 1ull, 0x100u, 0x7000u) == -EINVAL, "reject early_stop=2");

    bad = p; bad.iteration_limit = 64u;
    CHECK(a10fec_fill_decode_desc(&d, &bad, 1ull, 0x100u, 0x7000u) == -EINVAL, "reject iteration_limit > 63");

    bad = p; bad.e_bits = 0u;
    CHECK(a10fec_fill_decode_desc(&d, &bad, 1ull, 0x100u, 0x7000u) == -EINVAL, "reject e_bits=0");

    bad = p; bad.q_m = 2u; bad.e_bits = 65538u; // exceeds nr_rate_dematcher MAX_E = 65536
    CHECK(a10fec_fill_decode_desc(&d, &bad, 1ull, 0x100u, 0x7000u) == -ENOTSUP, "reject e_bits > 65536 with -ENOTSUP");

    bad = p; bad.dst_cap = 1055u;
    CHECK(a10fec_fill_decode_desc(&d, &bad, 1ull, 0x100u, 0x7000u) == -EINVAL, "reject small dst_cap");

    bad = p_drop; bad.dst_cap = 1052u;
    CHECK(a10fec_fill_decode_desc(&d, &bad, 1ull, 0x100u, 0x7000u) == -EINVAL, "reject small DROP_24B dst_cap");

    g_pass++;
}

static void test_batch_layout_and_auto_chunking(void) {
    const uint32_t staging_bytes = 131072u; // 128 KiB
    const uint32_t max_batch     = 256u;

    // 1. Single BG1 Z=384 decode: 25344 B input LLRs -> 1056 B decoded output
    a10fec_batch_item_size_t dec1 = { .src_bytes = 25344u, .dst_bytes = 1056u };
    a10fec_batch_layout_t    lay;
    uint32_t src_off = 0u, dst_off = 0u;
    CHECK(a10fec_plan_batch_layout(&dec1, 1u, staging_bytes, max_batch, &lay, &src_off, &dst_off) == 0,
          "single BG1 Z=384 decode fits");
    CHECK(lay.desc_off == 0u, "desc_off == 0");
    CHECK(src_off == 128u && (src_off % 64u) == 0u, "src aligned to 64B right after 128B desc");
    CHECK((lay.comp_off % 64u) == 0u && lay.comp_off >= src_off + dec1.src_bytes, "comp after src");
    CHECK((dst_off % 64u) == 0u && dst_off >= lay.comp_off + 64u, "dst after comp");
    CHECK(lay.rd_bytes <= 25600u && (lay.rd_bytes % 32u) == 0u, "RD DMA minimal (desc+src only)");
    CHECK(lay.wr_off == lay.comp_off, "WR DMA starts at comp_off");
    CHECK(lay.wr_bytes <= 1216u && (lay.wr_bytes % 32u) == 0u, "WR DMA tiny (comp+dst only, no src!)");
    CHECK(lay.total_end <= staging_bytes, "fits in 128 KiB");

    // 2. 8x BG1 Z=384 R=0.67 decode (12672 B -> 1053 B) fits in ONE 128 KiB batch!
    a10fec_batch_item_size_t dec8[8];
    uint32_t src8[8], dst8[8];
    for (unsigned i = 0u; i < 8u; i++) {
        dec8[i].src_bytes = 12672u;
        dec8[i].dst_bytes = 1053u;
    }
    uint32_t chunk = 0u;
    CHECK(a10fec_next_batch_chunk(dec8, 8u, staging_bytes, max_batch, &chunk, &lay, src8, dst8) == 0,
          "8x BG1 Z=384 R=0.67 fits");
    CHECK(chunk == 8u, "all 8 CBs fit in ONE staging batch");
    CHECK(lay.total_end <= staging_bytes, "8x decode total_end <= 128 KiB");

    // 3. 6x BG1 Z=384 low-rate R=0.33 decode (25344 B -> 1053 B): >128 KiB total -> auto-chunks into 4 + 2!
    a10fec_batch_item_size_t dec6[6];
    uint32_t src6[6], dst6[6];
    for (unsigned i = 0u; i < 6u; i++) {
        dec6[i].src_bytes = 25344u;
        dec6[i].dst_bytes = 1053u;
    }
    uint32_t idx = 0u;
    uint32_t chunks[4] = {0};
    unsigned nchunks = 0u;
    while (idx < 6u) {
        CHECK(a10fec_next_batch_chunk(&dec6[idx], 6u - idx, staging_bytes, max_batch,
                                      &chunk, &lay, src6, dst6) == 0,
              "auto-chunk succeeds");
        CHECK(chunk >= 1u && lay.total_end <= staging_bytes, "chunk valid & within 128 KiB");
        chunks[nchunks++] = chunk;
        idx += chunk;
    }
    CHECK(nchunks == 2u && chunks[0] == 4u && chunks[1] == 2u, "6x 25KiB CBs chunk cleanly into 4 + 2");

    // 4. 32x BG1 Z=384 raw encode (1056 B -> 3168 B) auto-chunks into 24 + 8 (or maximal prefix + tail)
    a10fec_batch_item_size_t enc32[32];
    uint32_t src32[32], dst32[32];
    for (unsigned i = 0u; i < 32u; i++) {
        enc32[i].src_bytes = 1056u;
        enc32[i].dst_bytes = 3168u;
    }
    idx = 0u;
    nchunks = 0u;
    while (idx < 32u) {
        CHECK(a10fec_next_batch_chunk(&enc32[idx], 32u - idx, staging_bytes, max_batch,
                                      &chunk, &lay, src32, dst32) == 0,
              "32x encode auto-chunk succeeds");
        CHECK(chunk > 0u && lay.total_end <= staging_bytes, "encode chunk fits");
        idx += chunk;
        nchunks++;
    }
    CHECK(idx == 32u && nchunks == 2u, "32x BG1 Z=384 encode finishes in 2 sub-batches");

    // 5. Single oversized item (> staging_bytes) returns -ENOSPC cleanly
    a10fec_batch_item_size_t huge = { .src_bytes = 140000u, .dst_bytes = 1056u };
    CHECK(a10fec_next_batch_chunk(&huge, 1u, staging_bytes, max_batch, &chunk, &lay, &src_off, &dst_off) == -ENOSPC,
          "oversized single item returns -ENOSPC");

    // 6. Exceeding max_batch clamps chunk cleanly to max_batch
    CHECK(a10fec_next_batch_chunk(enc32, 32u, staging_bytes, 8u, &chunk, &lay, src32, dst32) == 0,
          "chunk respects max_batch=8");
    CHECK(chunk == 8u, "chunk clamped to max_batch=8");

    g_pass++;
}

static void test_dma_ring_safe_init_and_drain(void) {
    uint8_t tbl[0x2000u];
    memset(tbl, 0xFF, sizeof(tbl));

    const uint64_t safe_phys = 0x0001D0604000ull; // > 4 GiB 48-bit Qualcomm SC8280XP phys addr
    a10fec_init_desc_table_mem(tbl, safe_phys, 0ull);

    const uint32_t *st   = (const uint32_t *)tbl;
    const uint32_t *desc = (const uint32_t *)(tbl + 0x200u);
    for (unsigned id = 0u; id < A10FEC_NDESC_TBL; id++) {
        const uint32_t *e = desc + id * 8u;
        CHECK(st[id] == 0u, "status word cleared");
        CHECK(e[0] == (uint32_t)(safe_phys & 0xFFFFFFFFu), "safe src lo");
        CHECK(e[1] == (uint32_t)(safe_phys >> 32), "safe src hi (48-bit)");
        CHECK(e[2] == 0u && e[3] == 0u, "safe dst");
        CHECK(e[4] == (1u | (id << 18)), "1 dword + descriptor ID");
        CHECK(e[5] == 0u && e[6] == 0u && e[7] == 0u, "reserved desc words zero");
    }

    CHECK(a10fec_prepare_drain_descs_mem(tbl, 0u, safe_phys, 0ull) == 0u, "drain from 0 -> 0 descs");

    ((uint32_t *)tbl)[4] = 1u;
    ((uint32_t *)tbl)[5] = 0xDEADBEEFu;
    ((uint32_t *)tbl)[127] = 0xDEADBEEFu;
    uint32_t drained = a10fec_prepare_drain_descs_mem(tbl, 5u, safe_phys, 0x40ull);
    CHECK(drained == 123u, "drain from 5 prepares 123 descriptors");
    CHECK(((const uint32_t *)tbl)[4] == 1u, "prior slot 4 untouched");
    CHECK(((const uint32_t *)tbl)[5] == 0u && ((const uint32_t *)tbl)[127] == 0u, "drain slots status cleared");
    CHECK((desc + 127u * 8u)[4] == (1u | (127u << 18)), "last drain slot ID == 127");
    CHECK((desc + 127u * 8u)[2] == 0x40u, "last drain slot dst updated");

    CHECK(a10fec_prepare_drain_descs_mem(tbl, 127u, safe_phys, 0ull) == 1u, "drain from 127 -> 1 desc");

    g_pass++;
}

static void test_msb_bit_pack_unpack(void) {
    const uint8_t packed2[2] = { 0xA5u, 0x3Cu };
    const uint8_t exp16[16]  = { 1, 0, 1, 0, 0, 1, 0, 1, 0, 0, 1, 1, 1, 1, 0, 0 };
    uint8_t got[32];

    a10fec_unpack_msb_bits(got, packed2, 0u, 16u);
    CHECK(memcmp(got, exp16, 16u) == 0, "aligned 16-bit MSB unpack");

    for (uint32_t off = 0u; off < 16u; off++) {
        for (uint32_t len = 1u; off + len <= 16u; len++) {
            memset(got, 0xCC, sizeof(got));
            a10fec_unpack_msb_bits(got, packed2, off, len);
            CHECK(memcmp(got, exp16 + off, len) == 0, "sub-slice MSB unpack");
            CHECK(got[len] == 0xCCu, "unpack must not overrun output");
        }
    }

    static const uint32_t lengths[4] = { 13u, 44u, 132u, 25344u };
    uint8_t *bits_in  = (uint8_t *)malloc(25344u);
    uint8_t *bits_out = (uint8_t *)malloc(25344u);
    uint8_t *packed   = (uint8_t *)malloc(3168u);
    CHECK(bits_in && bits_out && packed, "alloc bit buffers");

    uint32_t s = 0x13579BDFu;
    for (uint32_t i = 0u; i < 25344u; i++) {
        s = s * 1664525u + 1013904223u;
        bits_in[i] = (uint8_t)((s >> 31) & 1u);
    }
    for (unsigned t = 0u; t < 4u; t++) {
        uint32_t n = lengths[t];
        uint32_t nb = (n + 7u) / 8u;
        memset(packed, 0xEE, nb);
        memset(bits_out, 0xAA, n);
        a10fec_pack_msb_bits(packed, bits_in, n);
        if ((n & 7u) != 0u) {
            uint8_t tail_mask = (uint8_t)((1u << (8u - (n & 7u))) - 1u);
            CHECK((packed[nb - 1u] & tail_mask) == 0u, "packed tail bits zero");
        }
        a10fec_unpack_msb_bits(bits_out, packed, 0u, n);
        CHECK(memcmp(bits_in, bits_out, n) == 0, "pack/unpack round-trip exact");
    }

    free(bits_in);
    free(bits_out);
    free(packed);
    g_pass++;
}

static void test_phase5_caps_and_bf16(void) {
    CHECK(A10FEC_MAX_STAGING_BYTES == 262144u, "MAX_STAGING_BYTES == 256 KiB");
    CHECK(A10FEC_WR_STAGE_OFF - A10FEC_RD_STAGE_OFF >= A10FEC_MAX_STAGING_BYTES,
          "RD and WR hugepage staging windows do not overlap at 256 KiB");

    // 1. Legacy Phase 3B/4 bitstream: 128 KiB staging RAM + CAP_LOG2_RAM=17 (0x11) in bits [15:8]
    a10fec_caps_t caps;
    memset(&caps, 0, sizeof(caps));
    a10fec_parse_caps_flags(0x010011F1u, 131072u, &caps);
    CHECK(caps.max_batch == 256u, "legacy max_batch == 256");
    CHECK(caps.has_loopback && caps.has_ext_enc && caps.has_ext_dec && caps.has_batch, "legacy caps bits 4..7");
    CHECK(!caps.has_phase5a && !caps.has_phase5b, "legacy 128 KiB CAP_LOG2_RAM=17 does NOT falsely set phase5a/5b");

    // 2. Phase 5A-only bitstream (256 KiB + bit 8)
    memset(&caps, 0, sizeof(caps));
    a10fec_parse_caps_flags(0x010001F1u, 262144u, &caps);
    CHECK(caps.has_phase5a && !caps.has_phase5b, "Phase 5A bit 8 detected");

    // 3. Full Phase 5A + 5B bitstream (256 KiB, fec_avmm_engine CAPABILITIES_VAL = 0x01004BF1)
    memset(&caps, 0, sizeof(caps));
    a10fec_parse_caps_flags(0x01004BF1u, 262144u, &caps);
    CHECK(caps.max_batch == 256u && caps.has_phase5a && caps.has_phase5b,
          "Phase 5A+5B exact fec_avmm_engine CAPABILITIES_VAL=0x01004BF1 detected");

    // 4. BF16 round-to-nearest-even conversion
    CHECK(a10fec_float_to_bf16(0.0f) == 0x0000u, "bf16(0.0)");
    CHECK(a10fec_float_to_bf16(1.0f) == 0x3F80u, "bf16(1.0)");
    CHECK(a10fec_float_to_bf16(-1.0f) == 0xBF80u, "bf16(-1.0)");
    CHECK(a10fec_float_to_bf16(0.70710678f) == 0x3F35u, "bf16(1/sqrt(2))");
    CHECK(a10fec_bf16_to_float(0x3F80u) == 1.0f, "bf16_to_float(1.0)");
    CHECK(a10fec_bf16_to_float(0xBF80u) == -1.0f, "bf16_to_float(-1.0)");

    g_pass++;
}

static void test_phase5a_dl_scram_mod_desc(void) {
    struct a10fec_desc_v1 d;
    uint8_t src[1056] = {0};
    uint8_t dst[65536] = {0};

    static const uint8_t qms[4] = { 2u, 4u, 6u, 8u };
    for (unsigned i = 0u; i < 4u; i++) {
        uint8_t qm = qms[i];
        uint32_t e_bits = 1200u * (uint32_t)qm;
        uint32_t exp_dst = 2u * 1200u; // ci8_t = 2 bytes/symbol

        a10fec_encode_params_t p;
        memset(&p, 0, sizeof(p));
        p.bg           = 1u;
        p.z            = 384u;
        p.rv           = 0u;
        p.q_m          = qm;
        p.n_filler     = 0u;
        p.e_bits       = e_bits;
        p.ncb          = 25344u;
        p.crc_request  = A10FEC_CRC_NONE;
        p.cb_index     = 3u;
        p.src          = src;
        p.src_len      = 1056u;
        p.dst          = dst;
        p.dst_cap      = exp_dst;
        p.dl_scram_mod = true;
        p.scram_c_init = 0x12345678u;
        p.scram_offset = 0x00012345u;

        CHECK(a10fec_fill_encode_desc(&d, &p, 0x5Au, 0x100u, 0x1000u) == 0, "valid DL_SCRAM_MOD desc");
        CHECK(d.op_type == A10FEC_OP_LDPC_ENCODE, "op_type == ENCODE");
        CHECK(d.flags == A10FEC_FLAG_DL_SCRAM_MOD, "flags == DL_SCRAM_MOD");
        CHECK(d.dst_length == exp_dst, "dst_length == 2 * (E / q_m)");

        const uint8_t *raw = (const uint8_t *)&d;
        uint32_t got_cinit = 0u, got_off = 0u;
        memcpy(&got_cinit, raw + 80u, 4u);
        memcpy(&got_off,   raw + 84u, 4u);
        CHECK(got_cinit == 0x12345678u, "bytes 80..83 == scram_c_init");
        CHECK(got_off   == 0x00012345u, "bytes 84..87 == scram_offset");
        for (unsigned k = 88u; k < 128u; k++) {
            CHECK(raw[k] == 0u, "unused tail bytes 88..127 zero");
        }
    }

    // Error cases for DL_SCRAM_MOD
    a10fec_encode_params_t bad;
    memset(&bad, 0, sizeof(bad));
    bad.bg = 1u; bad.z = 384u; bad.q_m = 1u; bad.e_bits = 1200u;
    bad.src = src; bad.src_len = 1056u; bad.dst = dst; bad.dst_cap = 4096u;
    bad.dl_scram_mod = true;
    CHECK(a10fec_fill_encode_desc(&d, &bad, 1ull, 0x100u, 0x1000u) == -EINVAL, "reject q_m=1 with DL_SCRAM_MOD");

    bad.q_m = 4u; bad.scram_c_init = 0x80000000u;
    CHECK(a10fec_fill_encode_desc(&d, &bad, 1ull, 0x100u, 0x1000u) == -EINVAL, "reject 32-bit c_init >= 2^31");

    bad.scram_c_init = 123u; bad.scram_offset = 0x200000u;
    CHECK(a10fec_fill_encode_desc(&d, &bad, 1ull, 0x100u, 0x1000u) == -EINVAL, "reject scram_offset >= 2^21");

    bad.scram_offset = 0u; bad.dst_cap = 2u * (1200u / 4u) - 1u;
    CHECK(a10fec_fill_encode_desc(&d, &bad, 1ull, 0x100u, 0x1000u) == -EINVAL, "reject small dst_cap for ci8_t");

    g_pass++;
}

static void test_phase5b_precode_desc(void) {
    struct a10fec_desc_v1 d;
    int8_t         src_ci8[2 * 2 * 600];
    a10fec_cbf16_t dst_cbf16[4 * 600];

    a10fec_precode_params_t p;
    memset(&p, 0, sizeof(p));
    p.nof_layers    = 2u;
    p.nof_ports     = 4u;
    p.nof_re        = 600u;
    p.src_ci8       = src_ci8;
    p.dst_cbf16     = dst_cbf16;
    p.dst_cap_bytes = sizeof(dst_cbf16);
    for (uint32_t port = 0u; port < 4u; port++) {
        for (uint32_t layer = 0u; layer < 2u; layer++) {
            p.weights[port][layer].re = (uint16_t)(0x3F00u + port * 16u + layer);
            p.weights[port][layer].im = (uint16_t)(0xBF00u + port * 16u + layer);
        }
    }

    CHECK(a10fec_fill_precode_desc(&d, &p, 0x777ull, 0x100u, 0x2000u) == 0, "valid 2L x 4P precode desc");
    const uint8_t *raw = (const uint8_t *)&d;
    CHECK(d.op_type == A10FEC_OP_PDSCH_PRECODE, "op_type == PDSCH_PRECODE (3)");
    CHECK(d.flags == 0u, "flags == 0");
    CHECK(raw[40] == 2u && raw[41] == 4u && raw[42] == 0u, "bytes 40=nof_layers, 41=nof_ports, 42=0");
    CHECK(d.e == 600u, "bytes 44..47 == nof_re");
    CHECK(d.src_length == 600u * 2u * 2u, "src_length == nof_re * L * 2");
    CHECK(d.dst_length == 600u * 4u * 4u, "dst_length == nof_re * P * 4");
    for (uint32_t port = 0u; port < 4u; port++) {
        for (uint32_t layer = 0u; layer < 2u; layer++) {
            a10fec_cbf16_t got;
            memcpy(&got, raw + 80u + (port * 2u + layer) * 4u, 4u);
            CHECK(got.re == p.weights[port][layer].re && got.im == p.weights[port][layer].im,
                  "precode weight W[p][l] packed at 80 + (p*2+l)*4");
        }
    }

    a10fec_precode_params_t bad = p;
    bad.nof_layers = 3u;
    CHECK(a10fec_fill_precode_desc(&d, &bad, 1ull, 0x100u, 0x2000u) == -EINVAL, "reject 3 layers");
    bad = p; bad.nof_ports = 3u;
    CHECK(a10fec_fill_precode_desc(&d, &bad, 1ull, 0x100u, 0x2000u) == -EINVAL, "reject 3 ports");
    bad = p; bad.nof_re = 0u;
    CHECK(a10fec_fill_precode_desc(&d, &bad, 1ull, 0x100u, 0x2000u) == -EINVAL, "reject nof_re=0");
    bad = p; bad.dst_cap_bytes = 600u * 4u * 4u - 1u;
    CHECK(a10fec_fill_precode_desc(&d, &bad, 1ull, 0x100u, 0x2000u) == -EINVAL, "reject small dst_cap");

    g_pass++;
}

static void test_phase5_pusch_rx_fe_desc(void) {
    struct a10fec_desc_v1 d;
    uint8_t src_dummy[65536];
    uint8_t dst_dummy[65536];
    const uint8_t *raw = (const uint8_t *)&d;

    // 1. UL_BYPASS_EQ (Phase 5A standalone demap + descram)
    a10fec_pusch_rx_fe_params_t p;
    memset(&p, 0, sizeof(p));
    p.mode_flag    = A10FEC_FLAG_UL_BYPASS_EQ;
    p.nof_re       = 256u;
    p.q_m          = 6u;
    p.scram_en     = 1u;
    p.scram_c_init = 0x00ABCDEFu;
    p.scram_offset = 1024u;
    p.src          = src_dummy;
    p.src_len      = 256u * 8u;
    p.dst          = dst_dummy;
    p.dst_cap      = 256u * 6u;
    CHECK(a10fec_fill_pusch_rx_fe_desc(&d, &p, 11ull, 0x100u, 0x2000u) == 0, "valid UL_BYPASS_EQ desc");
    CHECK(d.op_type == A10FEC_OP_PUSCH_RX_FE && d.flags == A10FEC_FLAG_UL_BYPASS_EQ, "UL_BYPASS_EQ op/flag");
    CHECK(d.src_length == 2048u && d.dst_length == 1536u, "UL_BYPASS_EQ lengths");
    CHECK(raw[54] == 6u && raw[56] == 1u, "UL_BYPASS_EQ q_m & scram_en");

    // 2. UL_DO_EQ (2x2 LMMSE + 64QAM demap + descram)
    memset(&p, 0, sizeof(p));
    p.mode_flag    = A10FEC_FLAG_UL_DO_EQ;
    p.nof_layers   = 2u;
    p.nof_ports    = 2u;
    p.nof_re       = 612u; // 51 PRBs
    p.q_m          = 6u;
    p.scram_en     = 1u;
    p.scram_c_init = 0x04560012u;
    p.scram_offset = 7344u;
    p.tx_scaling   = 1.0f;
    p.noise_var[0] = 0.01f;
    p.noise_var[1] = 0.015f;
    p.src          = src_dummy;
    p.src_len      = (1u + 2u) * 2u * 612u * 4u; // 14688 B
    p.dst          = dst_dummy;
    p.dst_cap      = 612u * 2u * 6u;             // 7344 B
    CHECK(a10fec_fill_pusch_rx_fe_desc(&d, &p, 22ull, 0x100u, 0x5000u) == 0, "valid UL_DO_EQ 2x2 desc");
    CHECK(d.op_type == A10FEC_OP_PUSCH_RX_FE && d.flags == A10FEC_FLAG_UL_DO_EQ, "UL_DO_EQ op/flag");
    CHECK(raw[40] == 2u && raw[41] == 2u && raw[42] == 0u, "UL_DO_EQ L=2 P=2");
    CHECK(d.e == 612u && d.src_length == 14688u && d.dst_length == 7344u, "UL_DO_EQ sizes");
    float got_scale = 0.0f, got_nv0 = 0.0f, got_nv1 = 0.0f, got_nv2 = 99.0f;
    memcpy(&got_scale, raw + 88u, 4u);
    memcpy(&got_nv0,   raw + 96u, 4u);
    memcpy(&got_nv1,   raw + 100u, 4u);
    memcpy(&got_nv2,   raw + 104u, 4u);
    CHECK(got_scale == 1.0f && got_nv0 == 0.01f && got_nv1 == 0.015f && got_nv2 == 0.0f,
          "UL_DO_EQ tx_scaling & noise_var[0..3] bytes 88..111");

    // Reject 2 layers with 1 port
    a10fec_pusch_rx_fe_params_t bad = p;
    bad.nof_ports = 1u;
    bad.src_len   = (1u + 2u) * 1u * 612u * 4u;
    CHECK(a10fec_fill_pusch_rx_fe_desc(&d, &bad, 1ull, 0x100u, 0x5000u) == -EINVAL, "reject 2L with 1 port");

    // 3. UL_DO_DMRS_CE (2-layer 2-port Type 1, 51 PRBs)
    memset(&p, 0, sizeof(p));
    p.mode_flag    = A10FEC_FLAG_UL_DO_DMRS_CE;
    p.nof_layers   = 2u;
    p.nof_ports    = 2u;
    p.dmrs_cfg     = 0u;
    p.nof_re       = 51u; // nof_prb
    p.scram_c_init = 0x00123456u;
    p.scram_offset = 12u; // pilot_offset
    p.tx_scaling   = 0.70710678f; // beta_scale
    p.src          = src_dummy;
    p.src_len      = 2u * 6u * 51u * 4u;      // 2448 B
    p.dst          = dst_dummy;
    p.dst_cap      = 2u * 2u * 12u * 51u * 4u; // 9792 B
    CHECK(a10fec_fill_pusch_rx_fe_desc(&d, &p, 33ull, 0x100u, 0x2000u) == 0, "valid UL_DO_DMRS_CE desc");
    CHECK(d.op_type == A10FEC_OP_PUSCH_RX_FE && d.flags == A10FEC_FLAG_UL_DO_DMRS_CE, "DMRS_CE op/flag");
    CHECK(raw[40] == 2u && raw[41] == 2u && raw[42] == 0u, "DMRS_CE L=2 P=2 cfg=0");
    CHECK(d.e == 51u && d.src_length == 2448u && d.dst_length == 9792u, "DMRS_CE sizes");

    bad = p; bad.nof_re = 276u;
    CHECK(a10fec_fill_pusch_rx_fe_desc(&d, &bad, 1ull, 0x100u, 0x2000u) == -EINVAL, "reject DMRS nof_prb > 275");
    bad = p; bad.mode_flag = 0x00u;
    CHECK(a10fec_fill_pusch_rx_fe_desc(&d, &bad, 1ull, 0x100u, 0x2000u) == -EINVAL, "reject zero mode_flag");

    g_pass++;
}

static void test_phase5_comp_telemetry_unpack(void) {
    struct a10fec_comp_v1 c;
    uint8_t *raw = (uint8_t *)&c;
    a10fec_pusch_rx_fe_result_t res;

    // 1. UL_DO_EQ completion telemetry (bytes 28..35)
    memset(&c, 0, sizeof(c));
    c.magic         = A10FEC_DESC_MAGIC;
    c.version       = A10FEC_PROTO_VER;
    c.status        = A10FEC_COMP_OK;
    c.output_length = 7344u;
    float    exp_sum = 12.75f;
    uint32_t exp_cnt = 1224u;
    memcpy(raw + 28u, &exp_sum, 4u);
    memcpy(raw + 32u, &exp_cnt, 4u);

    a10fec_parse_pusch_rx_fe_comp(&c, A10FEC_FLAG_UL_DO_EQ, 9876u, &res);
    CHECK(res.status == A10FEC_COMP_OK && res.output_length == 7344u && res.hw_cycles == 9876u, "EQ comp header");
    CHECK(res.sinr_nvar_sum == 12.75f && res.sinr_valid_cnt == 1224u, "EQ SINR telemetry bytes 28..35");

    // 2. UL_DO_DMRS_CE completion telemetry (bytes 28..43)
    memset(&c, 0, sizeof(c));
    c.magic         = A10FEC_DESC_MAGIC;
    c.version       = A10FEC_PROTO_VER;
    c.status        = A10FEC_COMP_OK;
    c.output_length = 9792u;
    float exp_nv[4] = { 0.005f, 0.0075f, 0.0125f, 0.02f };
    memcpy(raw + 28u, exp_nv, 16u);

    a10fec_parse_pusch_rx_fe_comp(&c, A10FEC_FLAG_UL_DO_DMRS_CE, 4321u, &res);
    CHECK(res.est_noise_var[0] == exp_nv[0] && res.est_noise_var[1] == exp_nv[1] &&
          res.est_noise_var[2] == exp_nv[2] && res.est_noise_var[3] == exp_nv[3],
          "DMRS CE est_noise_var[0..3] bytes 28..43");

    // 3. Error status copies error_message cleanly
    memset(&c, 0, sizeof(c));
    c.status     = A10FEC_COMP_INVALID;
    c.error_code = 0x0014u;
    memcpy(c.error_message, "BFLG_MODE", 9u);
    a10fec_parse_pusch_rx_fe_comp(&c, A10FEC_FLAG_UL_DO_EQ, 50u, &res);
    CHECK(res.status == A10FEC_COMP_INVALID && strcmp(res.error_message, "BFLG_MODE") == 0,
          "non-OK status preserves error_message");

    g_pass++;
}

static void test_phase5_256k_slot_chunking(void) {
    const uint32_t staging_256k = 262144u;
    const uint32_t max_batch    = 256u;

    // 1. Full 20 MHz 51-PRB 12-symbol 1x2 MRC 64QAM PUSCH slot:
    //    Per symbol: src = 2*2*612*4 = 9792 B, dst = 612*6 = 3672 B -> 12 symbols = ~164 KiB <= 256 KiB (1 batch!)
    a10fec_batch_item_size_t sym12[12];
    uint32_t src12[12], dst12[12];
    for (unsigned s = 0u; s < 12u; s++) {
        sym12[s].src_bytes = 9792u;
        sym12[s].dst_bytes = 3672u;
    }
    a10fec_batch_layout_t lay;
    uint32_t chunk = 0u;
    CHECK(a10fec_next_batch_chunk(sym12, 12u, staging_256k, max_batch, &chunk, &lay, src12, dst12) == 0,
          "20 MHz 12-sym 1x2 PUSCH fits in 256 KiB");
    CHECK(chunk == 12u && lay.total_end <= staging_256k, "entire 20 MHz 1x2 slot fits in ONE 256 KiB batch");

    // 2. Full 20 MHz 51-PRB 12-symbol 2x2 LMMSE 64QAM PUSCH slot:
    //    Per symbol: src = 3*2*612*4 = 14688 B, dst = 612*2*6 = 7344 B -> 12 symbols = ~267 KiB -> chunks 11 + 1!
    for (unsigned s = 0u; s < 12u; s++) {
        sym12[s].src_bytes = 14688u;
        sym12[s].dst_bytes = 7344u;
    }
    uint32_t idx = 0u, nchunks = 0u;
    while (idx < 12u) {
        CHECK(a10fec_next_batch_chunk(&sym12[idx], 12u - idx, staging_256k, max_batch,
                                      &chunk, &lay, src12, dst12) == 0,
              "20 MHz 2x2 PUSCH auto-chunk succeeds");
        CHECK(chunk > 0u && lay.total_end <= staging_256k, "chunk fits in 256 KiB");
        idx += chunk;
        nchunks++;
    }
    CHECK(idx == 12u && nchunks == 2u, "20 MHz 12-sym 2x2 PUSCH splits cleanly into 2 chunks");

    g_pass++;
}

static void test_null_api_guards(void) {
    a10fec_caps_t               caps;
    a10fec_stats_t              stats;
    a10fec_harq_status_t        hst;
    a10fec_encode_params_t      ep;
    a10fec_decode_params_t      dp;
    a10fec_precode_params_t     pp;
    a10fec_pusch_rx_fe_params_t fp;
    memset(&ep, 0, sizeof(ep));
    memset(&dp, 0, sizeof(dp));
    memset(&pp, 0, sizeof(pp));
    memset(&fp, 0, sizeof(fp));

    CHECK(a10fec_get_caps(NULL, &caps) == -EINVAL, "get_caps NULL dev");
    CHECK(a10fec_get_stats(NULL, &stats) == -EINVAL, "get_stats NULL dev");
    CHECK(a10fec_get_harq_status(NULL, &hst) == -EINVAL, "get_harq_status NULL dev");
    CHECK(a10fec_harq_scrub(NULL) == -EINVAL, "harq_scrub NULL dev");
    CHECK(a10fec_soft_reset(NULL) == -EINVAL, "soft_reset NULL dev");
    CHECK(a10fec_encode_cb(NULL, &ep, NULL) == -EINVAL, "encode_cb NULL dev");
    CHECK(a10fec_encode_batch(NULL, &ep, 0u, NULL) == -EINVAL, "encode_batch NULL dev");
    CHECK(a10fec_decode_cb(NULL, &dp, NULL) == -EINVAL, "decode_cb NULL dev");
    CHECK(a10fec_decode_batch(NULL, &dp, 0u, NULL) == -EINVAL, "decode_batch NULL dev");
    CHECK(a10fec_pdsch_precode(NULL, &pp, NULL) == -EINVAL, "pdsch_precode NULL dev");
    CHECK(a10fec_pdsch_precode_batch(NULL, &pp, 0u, NULL) == -EINVAL, "pdsch_precode_batch NULL dev");
    CHECK(a10fec_pusch_rx_fe_batch(NULL, &fp, NULL, 0u) == -EINVAL, "pusch_rx_fe_batch NULL dev");

    a10fec_close(NULL);
    a10fec_release_default(NULL);

    g_pass++;
}

int main(void) {
    test_abi_wire_offsets();
    test_harq_status_parsing();
    test_lifting_sizes_and_geometry();
    test_encode_desc_packing();
    test_decode_desc_packing_and_harq_flags();
    test_batch_layout_and_auto_chunking();
    test_dma_ring_safe_init_and_drain();
    test_msb_bit_pack_unpack();
    test_phase5_caps_and_bf16();
    test_phase5a_dl_scram_mod_desc();
    test_phase5b_precode_desc();
    test_phase5_pusch_rx_fe_desc();
    test_phase5_comp_telemetry_unpack();
    test_phase5_256k_slot_chunking();
    test_null_api_guards();

    printf("test_liba10fec: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
