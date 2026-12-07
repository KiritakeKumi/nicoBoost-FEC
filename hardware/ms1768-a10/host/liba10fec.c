// SPDX-License-Identifier: GPL-3.0-only
// Copyright (c) 2026 nicoBoost-FEC Contributors
// MS1768 Arria 10 PCIe#1 DMA-First Batched FEC Accelerator User-Space Library

#define _GNU_SOURCE
#include "liba10fec.h"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

// -----------------------------------------------------------------------------
// Internal Constants & Device Structure
// -----------------------------------------------------------------------------
#define A10FEC_MAX_ACTIVE_DEVS 8u
#define A10FEC_DMA_TMO_SEC     2.0
#define A10FEC_FEC_TMO_SEC     2.0
#define A10FEC_SCRUB_TMO_SEC   0.5
#define A10FEC_DRAIN_SPIN_MAX  50000000u

struct a10fec_dev {
    char               bdf[64];
    volatile uint32_t *bar0;
    size_t             bar0_sz;
    volatile uint32_t *bar2;
    size_t             bar2_sz;
    uint8_t           *hp;
    uint64_t           hp_phys;
    unsigned           nrd;
    unsigned           nwr;
    a10fec_caps_t      caps;

    pthread_mutex_t    lock;
    uint64_t           next_cookie;

    // Software telemetry counters (protected by lock)
    uint64_t           sw_enc_ops;
    uint64_t           sw_dec_ops;
    uint64_t           sw_batches;
    uint64_t           sw_errors;
    uint64_t           sw_total_hw_cycles;

    // Atomic guard to ensure DMA drain runs at most once even under signal + atexit
    atomic_int         drained;
};

// Active device registry for atexit & signal-safe DMA ring drain
static _Atomic(a10fec_dev_t *) g_active_devs[A10FEC_MAX_ACTIVE_DEVS];
static pthread_once_t          g_hooks_once = PTHREAD_ONCE_INIT;

// Singleton default handle registry (thread-safe for multi-threaded OCUDU workers)
static pthread_mutex_t g_singleton_lock = PTHREAD_MUTEX_INITIALIZER;
static a10fec_dev_t   *g_singleton_dev  = NULL;
static unsigned        g_singleton_refs = 0u;
static char            g_singleton_bdf[64];

// Fast 256-entry MSB-first unpack LUT (1 packed byte -> 8 unpacked 0/1 bytes)
static union {
    uint64_t u64;
    uint8_t  u8[8];
} g_msb_unpack_lut[256];
static pthread_once_t g_lut_once = PTHREAD_ONCE_INIT;

// -----------------------------------------------------------------------------
// Low-Level Helpers
// -----------------------------------------------------------------------------
static inline uint32_t align_up_u32(uint32_t v, uint32_t a) {
    return (v + a - 1u) & ~(a - 1u);
}

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static inline void bar0_wr32(a10fec_dev_t *dev, unsigned off, uint32_t v) {
    dev->bar0[off / 4u] = v;
    __sync_synchronize();
}

static inline uint32_t bar0_rd32(const a10fec_dev_t *dev, unsigned off) {
    __sync_synchronize();
    return dev->bar0[off / 4u];
}

static inline void bar2_wr32(a10fec_dev_t *dev, unsigned off, uint32_t v) {
    dev->bar2[off / 4u] = v;
    __sync_synchronize();
}

static inline uint32_t bar2_rd32(const a10fec_dev_t *dev, unsigned off) {
    __sync_synchronize();
    return dev->bar2[off / 4u];
}

static void init_msb_unpack_lut(void) {
    for (unsigned b = 0; b < 256u; b++) {
        for (unsigned i = 0; i < 8u; i++) {
            g_msb_unpack_lut[b].u8[i] = (uint8_t)((b >> (7u - i)) & 1u);
        }
    }
}

// -----------------------------------------------------------------------------
// Pure Offline Helpers: 3GPP TS 38.212 Geometry, HARQ CSRs, ABI v1 Packing, Layout
// -----------------------------------------------------------------------------
bool a10fec_is_valid_z(uint16_t z) {
    switch (z) {
        case 2u: case 4u: case 8u: case 16u: case 32u: case 64u: case 128u: case 256u:
        case 3u: case 6u: case 12u: case 24u: case 48u: case 96u: case 192u: case 384u:
        case 5u: case 10u: case 20u: case 40u: case 80u: case 160u: case 320u:
        case 7u: case 14u: case 28u: case 56u: case 112u: case 224u:
        case 9u: case 18u: case 36u: case 72u: case 144u: case 288u:
        case 11u: case 22u: case 44u: case 88u: case 176u: case 352u:
        case 13u: case 26u: case 52u: case 104u: case 208u:
        case 15u: case 30u: case 60u: case 120u: case 240u:
            return true;
        default:
            return false;
    }
}

uint32_t a10fec_k_bits(uint8_t bg, uint16_t z) {
    if ((bg != 1u && bg != 2u) || !a10fec_is_valid_z(z)) {
        return 0u;
    }
    return (bg == 1u ? 22u : 10u) * (uint32_t)z;
}

uint32_t a10fec_n_short_bits(uint8_t bg, uint16_t z) {
    if ((bg != 1u && bg != 2u) || !a10fec_is_valid_z(z)) {
        return 0u;
    }
    return (bg == 1u ? 66u : 50u) * (uint32_t)z;
}

void a10fec_parse_harq_status(uint32_t raw_status,
                              uint32_t fast_path_hits,
                              uint32_t ch0_beats,
                              uint32_t ch1_beats,
                              uint32_t isolation_clears,
                              a10fec_harq_status_t *out) {
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->raw_status       = raw_status;
    out->top_cal_ok       = (raw_status & A10FEC_HARQ_TOP_CAL_OK)   != 0u;
    out->top_cal_fail     = (raw_status & A10FEC_HARQ_TOP_CAL_FAIL) != 0u;
    out->bot_cal_ok       = (raw_status & A10FEC_HARQ_BOT_CAL_OK)   != 0u;
    out->bot_cal_fail     = (raw_status & A10FEC_HARQ_BOT_CAL_FAIL) != 0u;
    out->scrub_done       = (raw_status & A10FEC_HARQ_SCRUB_DONE)   != 0u;
    out->has_harq         = (raw_status & A10FEC_HARQ_CAP_BIT)      != 0u;
    out->top_ecc_irq      = (raw_status & A10FEC_HARQ_TOP_ECC_IRQ)  != 0u;
    out->bot_ecc_irq      = (raw_status & A10FEC_HARQ_BOT_ECC_IRQ)  != 0u;
    out->num_dec_cores    = (uint8_t)((raw_status >> 8) & 0xFFu);
    out->combine_hits     = (uint16_t)((raw_status >> 16) & 0xFFFFu);
    out->fast_path_hits   = fast_path_hits;
    out->ch0_rd_beats     = (uint16_t)(ch0_beats & 0xFFFFu);
    out->ch0_wr_beats     = (uint16_t)((ch0_beats >> 16) & 0xFFFFu);
    out->ch1_rd_beats     = (uint16_t)(ch1_beats & 0xFFFFu);
    out->ch1_wr_beats     = (uint16_t)((ch1_beats >> 16) & 0xFFFFu);
    out->isolation_clears = isolation_clears;
}

static bool is_valid_qm(uint8_t q_m) {
    return (q_m == 1u) || (q_m == 2u) || (q_m == 4u) || (q_m == 6u) || (q_m == 8u);
}

static bool is_valid_phase5_qm(uint8_t q_m) {
    return (q_m == 2u) || (q_m == 4u) || (q_m == 6u) || (q_m == 8u);
}

uint16_t a10fec_float_to_bf16(float v) {
    uint32_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    if ((u & 0x7F800000u) == 0x7F800000u) {
        if ((u & 0x007FFFFFu) != 0u) {
            return (uint16_t)((u >> 16) | 0x0040u); // quiet NaN
        }
        return (uint16_t)(u >> 16); // +/-Inf
    }
    uint32_t lsb     = (u >> 16) & 1u;
    uint32_t rounded = u + 0x7FFFu + lsb;
    return (uint16_t)(rounded >> 16);
}

float a10fec_bf16_to_float(uint16_t b) {
    uint32_t u = ((uint32_t)b) << 16;
    float    v = 0.0f;
    memcpy(&v, &u, sizeof(v));
    return v;
}

void a10fec_parse_caps_flags(uint32_t raw_caps, uint32_t staging_bytes, a10fec_caps_t *out) {
    if (!out) {
        return;
    }
    out->raw_caps      = raw_caps;
    out->staging_bytes = staging_bytes;
    out->max_batch     = (raw_caps >> 16) & 0xFFFFu;
    if (out->max_batch == 0u) {
        out->max_batch = 256u;
    }
    out->has_loopback = (raw_caps & A10FEC_CAP_LOOPBACK_BIT) != 0u;
    out->has_ext_enc  = (raw_caps & A10FEC_CAP_EXT_ENC_BIT)  != 0u;
    out->has_ext_dec  = (raw_caps & A10FEC_CAP_EXT_DEC_BIT)  != 0u;
    out->has_batch    = (raw_caps & A10FEC_CAP_BATCH_BIT)    != 0u;

    // Phase 3B/4 bitstreams encoded CAP_LOG2_RAM = 17 (0x11) in bits [15:8] with 128 KiB staging RAM.
    // Guard against misinterpreting bit 8 of 0x11 as CAP_PHASE5A on legacy Phase 3B/4 bitstreams.
    const bool legacy_log2_17 = (staging_bytes == 131072u) && (((raw_caps >> 8) & 0xFFu) == 17u);
    out->has_phase5a = !legacy_log2_17 && ((raw_caps & A10FEC_CAP_PHASE5A_BIT) != 0u);
    out->has_phase5b = !legacy_log2_17 && ((raw_caps & A10FEC_CAP_PHASE5B_BIT) != 0u);
}

int a10fec_fill_encode_desc(struct a10fec_desc_v1 *desc,
                            const a10fec_encode_params_t *p,
                            uint64_t cookie,
                            uint64_t src_off,
                            uint64_t dst_off) {
    if (!desc || !p) {
        return -EINVAL;
    }
    if ((p->bg != 1u && p->bg != 2u) || !a10fec_is_valid_z(p->z)) {
        return -EINVAL;
    }
    if (p->rv > 3u || !is_valid_qm(p->q_m)) {
        return -EINVAL;
    }
    if (p->dl_scram_mod) {
        if (!is_valid_phase5_qm(p->q_m)) {
            return -EINVAL;
        }
        if (p->scram_c_init > 0x7FFFFFFFu || p->scram_offset > 0x1FFFFFu) {
            return -EINVAL;
        }
    }
    if (p->crc_request != A10FEC_CRC_NONE && p->crc_request != A10FEC_CRC_ATTACH_24B) {
        return -EINVAL;
    }

    const uint32_t k_bits  = a10fec_k_bits(p->bg, p->z);
    const uint32_t n_short = a10fec_n_short_bits(p->bg, p->z);
    const uint32_t e_bits  = (p->e_bits == 0u) ? n_short : p->e_bits;
    const uint32_t ncb     = (p->ncb == 0u) ? n_short : p->ncb;

    if (e_bits == 0u || e_bits > (A10FEC_MAX_BUFFER_BYTES * 8u) || (e_bits % p->q_m) != 0u) {
        return -EINVAL;
    }
    if (ncb == 0u || ncb > n_short) {
        return -EINVAL;
    }
    if ((uint32_t)p->n_filler > ncb || (uint32_t)p->n_filler > k_bits) {
        return -EINVAL;
    }

    const uint32_t kp_bits = k_bits - (uint32_t)p->n_filler;
    if (p->crc_request == A10FEC_CRC_ATTACH_24B && kp_bits < 24u) {
        return -EINVAL;
    }
    const uint32_t in_bits   = (p->crc_request == A10FEC_CRC_ATTACH_24B) ? (kp_bits - 24u) : kp_bits;
    const uint32_t src_bytes = (in_bits + 7u) / 8u;
    const uint32_t dst_bytes = p->dl_scram_mod ? (2u * (e_bits / (uint32_t)p->q_m)) : ((e_bits + 7u) / 8u);

    if (src_bytes > A10FEC_MAX_BUFFER_BYTES || dst_bytes > A10FEC_MAX_BUFFER_BYTES) {
        return -EINVAL;
    }
    if (p->src_len != src_bytes || p->dst_cap < dst_bytes) {
        return -EINVAL;
    }
    if ((src_off & (A10FEC_ADDR_ALIGN - 1u)) != 0u || (src_bytes != 0u && src_off == 0u)) {
        return -EINVAL;
    }
    if ((dst_off & (A10FEC_ADDR_ALIGN - 1u)) != 0u || (dst_bytes != 0u && dst_off == 0u)) {
        return -EINVAL;
    }

    memset(desc, 0, sizeof(*desc));
    desc->magic           = A10FEC_DESC_MAGIC;
    desc->version         = A10FEC_PROTO_VER;
    desc->op_type         = A10FEC_OP_LDPC_ENCODE;
    desc->flags           = p->dl_scram_mod ? A10FEC_FLAG_DL_SCRAM_MOD : 0u;
    desc->cookie          = cookie;
    desc->src_addr        = src_off;
    desc->dst_addr        = dst_off;
    desc->src_length      = src_bytes;
    desc->dst_length      = dst_bytes;
    desc->bg              = p->bg;
    desc->z               = p->z;
    desc->rv              = p->rv;
    desc->e               = e_bits;
    desc->ncb             = ncb;
    desc->n_filler        = p->n_filler;
    desc->q_m             = p->q_m;
    desc->cb_mode         = A10FEC_CB_MODE_CB;
    desc->cb_index        = p->cb_index;
    desc->crc_request     = p->crc_request;
    desc->iteration_limit = 0u;
    desc->early_stop      = 0u;
    desc->absolute_cb_id  = (uint64_t)p->cb_index;
    desc->harq_id         = 0ull;
    if (p->dl_scram_mod) {
        uint8_t *raw = (uint8_t *)desc;
        memcpy(raw + A10FEC_DESC_EXT_SCRAM_CINIT_OFF, &p->scram_c_init, sizeof(uint32_t));
        memcpy(raw + A10FEC_DESC_EXT_SCRAM_OFF_OFF,   &p->scram_offset, sizeof(uint32_t));
    }
    return 0;
}

int a10fec_fill_decode_desc(struct a10fec_desc_v1 *desc,
                            const a10fec_decode_params_t *p,
                            uint64_t cookie,
                            uint64_t src_off,
                            uint64_t dst_off) {
    if (!desc || !p) {
        return -EINVAL;
    }
    if ((p->bg != 1u && p->bg != 2u) || !a10fec_is_valid_z(p->z)) {
        return -EINVAL;
    }
    if (p->rv > 3u || !is_valid_qm(p->q_m)) {
        return -EINVAL;
    }
    if ((p->flags & ~(A10FEC_FLAG_HARQ_COMBINE_IN | A10FEC_FLAG_HARQ_CONTEXT_CLEAR)) != 0u) {
        return -EINVAL;
    }
    if (p->early_stop > 1u || p->iteration_limit > 63u) {
        return -EINVAL;
    }
    if (p->crc_request != A10FEC_CRC_NONE &&
        p->crc_request != A10FEC_CRC_CHECK_24B &&
        p->crc_request != A10FEC_CRC_DROP_24B) {
        return -EINVAL;
    }

    const uint32_t k_bits  = a10fec_k_bits(p->bg, p->z);
    const uint32_t n_short = a10fec_n_short_bits(p->bg, p->z);
    const uint32_t e_bits  = p->e_bits;
    const uint32_t ncb     = (p->ncb == 0u) ? n_short : p->ncb;

    if (e_bits == 0u || (e_bits % p->q_m) != 0u) {
        return -EINVAL;
    }
    if (e_bits > A10FEC_DEC_MAX_E) {
        return -ENOTSUP;
    }
    if (ncb == 0u || ncb > n_short) {
        return -EINVAL;
    }
    if ((uint32_t)p->n_filler > ncb || (uint32_t)p->n_filler > k_bits) {
        return -EINVAL;
    }

    const uint32_t kp_bits = k_bits - (uint32_t)p->n_filler;
    if ((p->crc_request == A10FEC_CRC_CHECK_24B || p->crc_request == A10FEC_CRC_DROP_24B) && kp_bits < 24u) {
        return -EINVAL;
    }

    // Matches Phase 3B fec_avmm_engine.sv:
    //   DROP_24B expects dst_length = (K' - 24 + 7) / 8; NONE/CHECK_24B expects (K' + 7) / 8.
    const uint32_t src_bytes = e_bits; // 1 signed int8 LLR per byte
    const uint32_t out_bits  = (p->crc_request == A10FEC_CRC_DROP_24B) ? (kp_bits - 24u) : kp_bits;
    const uint32_t dst_bytes = (out_bits + 7u) / 8u;

    if (p->dst_cap < dst_bytes) {
        return -EINVAL;
    }
    if ((src_off & (A10FEC_ADDR_ALIGN - 1u)) != 0u || (src_bytes != 0u && src_off == 0u)) {
        return -EINVAL;
    }
    if ((dst_off & (A10FEC_ADDR_ALIGN - 1u)) != 0u || (dst_bytes != 0u && dst_off == 0u)) {
        return -EINVAL;
    }

    memset(desc, 0, sizeof(*desc));
    desc->magic           = A10FEC_DESC_MAGIC;
    desc->version         = A10FEC_PROTO_VER;
    desc->op_type         = A10FEC_OP_LDPC_DECODE;
    desc->flags           = p->flags;
    desc->cookie          = cookie;
    desc->src_addr        = src_off;
    desc->dst_addr        = dst_off;
    desc->src_length      = src_bytes;
    desc->dst_length      = dst_bytes;
    desc->bg              = p->bg;
    desc->z               = p->z;
    desc->rv              = p->rv;
    desc->e               = e_bits;
    desc->ncb             = ncb;
    desc->n_filler        = p->n_filler;
    desc->q_m             = p->q_m;
    desc->cb_mode         = A10FEC_CB_MODE_CB;
    desc->cb_index        = p->cb_index;
    desc->crc_request     = p->crc_request;
    desc->iteration_limit = p->iteration_limit;
    desc->early_stop      = p->early_stop;
    desc->absolute_cb_id  = p->absolute_cb_id;
    desc->harq_id         = p->harq_id;
    return 0;
}

int a10fec_fill_precode_desc(struct a10fec_desc_v1 *desc,
                             const a10fec_precode_params_t *p,
                             uint64_t cookie,
                             uint64_t src_off,
                             uint64_t dst_off) {
    if (!desc || !p) {
        return -EINVAL;
    }
    if (p->nof_layers != 1u && p->nof_layers != 2u) {
        return -EINVAL;
    }
    if (p->nof_ports != 1u && p->nof_ports != 2u && p->nof_ports != 4u) {
        return -EINVAL;
    }
    if (p->nof_re == 0u || p->nof_re > A10FEC_PHASE5_MAX_RE) {
        return -EINVAL;
    }

    const uint64_t src_bytes_64 = (uint64_t)p->nof_re * (uint64_t)p->nof_layers * 2ull;
    const uint64_t dst_bytes_64 = (uint64_t)p->nof_re * (uint64_t)p->nof_ports * 4ull;
    if (src_bytes_64 > A10FEC_MAX_BUFFER_BYTES || dst_bytes_64 > A10FEC_MAX_BUFFER_BYTES) {
        return -EINVAL;
    }
    const uint32_t src_bytes = (uint32_t)src_bytes_64;
    const uint32_t dst_bytes = (uint32_t)dst_bytes_64;
    if (p->dst_cap_bytes < dst_bytes) {
        return -EINVAL;
    }
    if ((src_off & (A10FEC_ADDR_ALIGN - 1u)) != 0u || src_off == 0u) {
        return -EINVAL;
    }
    if ((dst_off & (A10FEC_ADDR_ALIGN - 1u)) != 0u || dst_off == 0u) {
        return -EINVAL;
    }

    memset(desc, 0, sizeof(*desc));
    desc->magic      = A10FEC_DESC_MAGIC;
    desc->version    = A10FEC_PROTO_VER;
    desc->op_type    = A10FEC_OP_PDSCH_PRECODE;
    desc->flags      = 0u;
    desc->cookie     = cookie;
    desc->src_addr   = src_off;
    desc->dst_addr   = dst_off;
    desc->src_length = src_bytes;
    desc->dst_length = dst_bytes;
    desc->bg         = p->nof_layers;            // byte 40: nof_layers
    desc->z          = (uint16_t)p->nof_ports;   // byte 41: nof_ports (byte 42 = 0)
    desc->e          = p->nof_re;                // bytes 44..47: nof_re

    // Pack 4x2 cbf16_t precoding weights W[port][layer] into descriptor bytes 80..111
    uint8_t *raw = (uint8_t *)desc;
    for (uint32_t port = 0u; port < p->nof_ports; port++) {
        for (uint32_t layer = 0u; layer < p->nof_layers; layer++) {
            const uint32_t w_off = A10FEC_DESC_EXT_PRECODE_W_OFF + (port * 2u + layer) * 4u;
            memcpy(raw + w_off, &p->weights[port][layer], sizeof(a10fec_cbf16_t));
        }
    }
    return 0;
}

int a10fec_fill_pusch_rx_fe_desc(struct a10fec_desc_v1 *desc,
                                 const a10fec_pusch_rx_fe_params_t *p,
                                 uint64_t cookie,
                                 uint64_t src_off,
                                 uint64_t dst_off) {
    if (!desc || !p) {
        return -EINVAL;
    }
    if (p->mode_flag != A10FEC_FLAG_UL_BYPASS_EQ &&
        p->mode_flag != A10FEC_FLAG_UL_DO_EQ &&
        p->mode_flag != A10FEC_FLAG_UL_DO_DMRS_CE) {
        return -EINVAL;
    }
    if (p->scram_c_init > 0x7FFFFFFFu) {
        return -EINVAL;
    }

    uint64_t src_bytes_64 = 0ull;
    uint64_t dst_bytes_64 = 0ull;
    uint8_t  byte40_layers = 1u;
    uint8_t  byte41_ports  = 1u;
    uint8_t  byte42_dmrs   = 0u;
    uint8_t  byte54_qm     = 0u;
    uint8_t  byte56_scram  = 0u;

    if (p->mode_flag == A10FEC_FLAG_UL_BYPASS_EQ) {
        if (p->nof_re == 0u || p->nof_re > A10FEC_PHASE5_MAX_RE) {
            return -EINVAL;
        }
        if (!is_valid_phase5_qm(p->q_m) || p->scram_en > 1u || p->scram_offset > 0x1FFFFFu) {
            return -EINVAL;
        }
        byte40_layers = 1u;
        byte41_ports  = 1u;
        byte54_qm     = p->q_m;
        byte56_scram  = p->scram_en;
        src_bytes_64  = (uint64_t)p->nof_re * (uint64_t)sizeof(a10fec_eq_sym_t);
        dst_bytes_64  = (uint64_t)p->nof_re * (uint64_t)p->q_m;
    } else if (p->mode_flag == A10FEC_FLAG_UL_DO_EQ) {
        if (p->nof_layers != 1u && p->nof_layers != 2u) {
            return -EINVAL;
        }
        if (p->nof_ports != 1u && p->nof_ports != 2u && p->nof_ports != 4u) {
            return -EINVAL;
        }
        if (p->nof_layers == 2u && p->nof_ports < 2u) {
            return -EINVAL;
        }
        if (p->nof_re == 0u || p->nof_re > A10FEC_PHASE5_MAX_RE) {
            return -EINVAL;
        }
        if (!is_valid_phase5_qm(p->q_m) || p->scram_en > 1u || p->scram_offset > 0x1FFFFFu) {
            return -EINVAL;
        }
        byte40_layers = p->nof_layers;
        byte41_ports  = p->nof_ports;
        byte54_qm     = p->q_m;
        byte56_scram  = p->scram_en;
        // Port-planar Y[p][re] (P * nof_re * 4) followed by H[l][p][re] at (P + l*P + p) * nof_re * 4
        src_bytes_64  = (1ull + (uint64_t)p->nof_layers) * (uint64_t)p->nof_ports * (uint64_t)p->nof_re * 4ull;
        dst_bytes_64  = (uint64_t)p->nof_re * (uint64_t)p->nof_layers * (uint64_t)p->q_m;
    } else {
        // A10FEC_FLAG_UL_DO_DMRS_CE
        if (p->nof_layers != 1u && p->nof_layers != 2u) {
            return -EINVAL;
        }
        if (p->nof_ports != 1u && p->nof_ports != 2u && p->nof_ports != 4u) {
            return -EINVAL;
        }
        if (p->dmrs_cfg != 0u) {
            return -EINVAL;
        }
        if (p->nof_re == 0u || p->nof_re > A10FEC_PHASE5_MAX_PRB) {
            return -EINVAL;
        }
        if (p->scram_offset > 0x0FFFu) {
            return -EINVAL;
        }
        byte40_layers = p->nof_layers;
        byte41_ports  = p->nof_ports;
        byte42_dmrs   = p->dmrs_cfg;
        // Port-planar Y_pilot[p][m] (6*nof_prb cbf16_t per port) -> H_est[p][l][sc] (12*nof_prb cbf16_t)
        src_bytes_64  = (uint64_t)p->nof_ports * 6ull * (uint64_t)p->nof_re * 4ull;
        dst_bytes_64  = (uint64_t)p->nof_ports * (uint64_t)p->nof_layers * 12ull * (uint64_t)p->nof_re * 4ull;
    }

    if (src_bytes_64 > A10FEC_MAX_BUFFER_BYTES || dst_bytes_64 > A10FEC_MAX_BUFFER_BYTES) {
        return -EINVAL;
    }
    const uint32_t src_bytes = (uint32_t)src_bytes_64;
    const uint32_t dst_bytes = (uint32_t)dst_bytes_64;
    if (p->src_len != src_bytes || p->dst_cap < dst_bytes) {
        return -EINVAL;
    }
    if ((src_off & (A10FEC_ADDR_ALIGN - 1u)) != 0u || src_off == 0u) {
        return -EINVAL;
    }
    if ((dst_off & (A10FEC_ADDR_ALIGN - 1u)) != 0u || dst_off == 0u) {
        return -EINVAL;
    }

    memset(desc, 0, sizeof(*desc));
    desc->magic      = A10FEC_DESC_MAGIC;
    desc->version    = A10FEC_PROTO_VER;
    desc->op_type    = A10FEC_OP_PUSCH_RX_FE;
    desc->flags      = p->mode_flag;
    desc->cookie     = cookie;
    desc->src_addr   = src_off;
    desc->dst_addr   = dst_off;
    desc->src_length = src_bytes;
    desc->dst_length = dst_bytes;
    desc->bg         = byte40_layers;                                                 // byte 40
    desc->z          = (uint16_t)byte41_ports | ((uint16_t)byte42_dmrs << 8);         // bytes 41..42
    desc->e          = p->nof_re;                                                     // bytes 44..47
    desc->q_m        = byte54_qm;                                                     // byte 54
    desc->cb_mode    = byte56_scram;                                                  // byte 56

    uint8_t *raw = (uint8_t *)desc;
    memcpy(raw + A10FEC_DESC_EXT_SCRAM_CINIT_OFF, &p->scram_c_init, sizeof(uint32_t));
    memcpy(raw + A10FEC_DESC_EXT_SCRAM_OFF_OFF,   &p->scram_offset, sizeof(uint32_t));
    if (p->mode_flag == A10FEC_FLAG_UL_DO_EQ || p->mode_flag == A10FEC_FLAG_UL_DO_DMRS_CE) {
        memcpy(raw + A10FEC_DESC_EXT_SCALE_FP32_OFF, &p->tx_scaling, sizeof(float));
    }
    if (p->mode_flag == A10FEC_FLAG_UL_DO_EQ) {
        for (uint32_t port = 0u; port < p->nof_ports; port++) {
            memcpy(raw + A10FEC_DESC_EXT_NVAR0_OFF + port * 4u, &p->noise_var[port], sizeof(float));
        }
    }
    return 0;
}

void a10fec_parse_pusch_rx_fe_comp(const struct a10fec_comp_v1 *comp,
                                   uint8_t mode_flag,
                                   uint32_t hw_cycles,
                                   a10fec_pusch_rx_fe_result_t *out) {
    if (!comp || !out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->status        = comp->status;
    out->error_code    = comp->error_code;
    out->output_length = comp->output_length;
    out->hw_cycles     = hw_cycles;

    if (comp->status == A10FEC_COMP_OK) {
        const uint8_t *raw = (const uint8_t *)comp;
        if (mode_flag == A10FEC_FLAG_UL_BYPASS_EQ || mode_flag == A10FEC_FLAG_UL_DO_EQ) {
            memcpy(&out->sinr_nvar_sum,  raw + A10FEC_COMP_TEL_SINR_SUM_OFF, sizeof(float));
            memcpy(&out->sinr_valid_cnt, raw + A10FEC_COMP_TEL_SINR_CNT_OFF, sizeof(uint32_t));
        } else if (mode_flag == A10FEC_FLAG_UL_DO_DMRS_CE) {
            memcpy(out->est_noise_var, raw + A10FEC_COMP_TEL_DMRS_NVAR_OFF, 4u * sizeof(float));
        }
    } else {
        memcpy(out->error_message, comp->error_message, 32u);
        out->error_message[32] = '\0';
    }
}

int a10fec_plan_batch_layout(const a10fec_batch_item_size_t *items,
                             uint32_t count,
                             uint32_t staging_bytes,
                             uint32_t max_batch,
                             a10fec_batch_layout_t *layout_out,
                             uint32_t *src_offs_out,
                             uint32_t *dst_offs_out) {
    if (!items || !layout_out || !src_offs_out || !dst_offs_out || count == 0u || staging_bytes == 0u) {
        return -EINVAL;
    }
    if (count > max_batch) {
        return -ENOSPC;
    }

    // Tight staging RAM layout: [ desc (0) | src_0..src_{n-1} | comp | dst_0..dst_{n-1} ]
    // Minimizes both DMA directions:
    //   Read DMA  = [0 .. src_end)          -> descriptors + inputs ONLY
    //   Write DMA = [comp_off .. dst_end)   -> completions + outputs ONLY
    uint64_t cursor = (uint64_t)count * (uint64_t)A10FEC_DESC_BYTES;
    cursor = (cursor + A10FEC_ADDR_ALIGN - 1u) & ~((uint64_t)A10FEC_ADDR_ALIGN - 1u);
    if (cursor > staging_bytes) {
        return -ENOSPC;
    }
    const uint32_t src_base = (uint32_t)cursor;

    for (uint32_t i = 0; i < count; i++) {
        if (items[i].src_bytes > staging_bytes || items[i].dst_bytes > staging_bytes) {
            return -ENOSPC;
        }
        src_offs_out[i] = (items[i].src_bytes == 0u) ? 0u : (uint32_t)cursor;
        cursor += (items[i].src_bytes == 0u)
                ? 0ull
                : (uint64_t)align_up_u32(items[i].src_bytes, A10FEC_ADDR_ALIGN);
        if (cursor > staging_bytes) {
            return -ENOSPC;
        }
    }
    const uint32_t src_end  = (uint32_t)cursor;
    const uint32_t rd_bytes = align_up_u32(src_end, A10FEC_DMA_ALIGN);
    if (rd_bytes > staging_bytes) {
        return -ENOSPC;
    }

    cursor = (uint64_t)align_up_u32(src_end, A10FEC_ADDR_ALIGN);
    const uint32_t comp_off = (uint32_t)cursor;
    cursor += (uint64_t)count * (uint64_t)A10FEC_COMP_BYTES;
    cursor = (cursor + A10FEC_ADDR_ALIGN - 1u) & ~((uint64_t)A10FEC_ADDR_ALIGN - 1u);
    if (cursor > staging_bytes) {
        return -ENOSPC;
    }
    const uint32_t dst_base = (uint32_t)cursor;

    for (uint32_t i = 0; i < count; i++) {
        dst_offs_out[i] = (items[i].dst_bytes == 0u) ? 0u : (uint32_t)cursor;
        cursor += (items[i].dst_bytes == 0u)
                ? 0ull
                : (uint64_t)align_up_u32(items[i].dst_bytes, A10FEC_ADDR_ALIGN);
        if (cursor > staging_bytes) {
            return -ENOSPC;
        }
    }

    const uint32_t wr_end = align_up_u32((uint32_t)cursor, A10FEC_DMA_ALIGN);
    if (wr_end > staging_bytes) {
        return -ENOSPC;
    }

    layout_out->desc_off  = 0u;
    layout_out->src_base  = src_base;
    layout_out->comp_off  = comp_off;
    layout_out->dst_base  = dst_base;
    layout_out->rd_bytes  = rd_bytes;
    layout_out->wr_off    = comp_off;
    layout_out->wr_bytes  = wr_end - comp_off;
    layout_out->total_end = wr_end;
    return 0;
}

int a10fec_next_batch_chunk(const a10fec_batch_item_size_t *items,
                            uint32_t remaining,
                            uint32_t staging_bytes,
                            uint32_t max_batch,
                            uint32_t *chunk_out,
                            a10fec_batch_layout_t *layout_out,
                            uint32_t *src_offs_out,
                            uint32_t *dst_offs_out) {
    if (!items || !chunk_out || !layout_out || !src_offs_out || !dst_offs_out ||
        remaining == 0u || staging_bytes == 0u || max_batch == 0u) {
        return -EINVAL;
    }

    uint32_t hi = (remaining < max_batch) ? remaining : max_batch;

    // Fast path: try full remaining prefix first (common case: <= 8 CBs fit in 128 KiB)
    if (a10fec_plan_batch_layout(items, hi, staging_bytes, max_batch,
                                 layout_out, src_offs_out, dst_offs_out) == 0) {
        *chunk_out = hi;
        return 0;
    }

    // Verify at least 1 item fits
    if (hi == 1u ||
        a10fec_plan_batch_layout(items, 1u, staging_bytes, max_batch,
                                 layout_out, src_offs_out, dst_offs_out) != 0) {
        *chunk_out = 0u;
        return -ENOSPC;
    }

    // Binary search for maximal prefix lo in [1, hi - 1]
    uint32_t lo = 1u;
    uint32_t upper = hi - 1u;
    while (lo < upper) {
        uint32_t mid = lo + (upper - lo + 1u) / 2u;
        if (a10fec_plan_batch_layout(items, mid, staging_bytes, max_batch,
                                     layout_out, src_offs_out, dst_offs_out) == 0) {
            lo = mid;
        } else {
            upper = mid - 1u;
        }
    }

    // Populate exact outputs for winning prefix length `lo`
    int rc = a10fec_plan_batch_layout(items, lo, staging_bytes, max_batch,
                                      layout_out, src_offs_out, dst_offs_out);
    if (rc == 0) {
        *chunk_out = lo;
    }
    return rc;
}

void a10fec_init_desc_table_mem(uint8_t *tbl_base, uint64_t safe_src, uint64_t safe_dst) {
    volatile uint32_t *st        = (volatile uint32_t *)tbl_base;
    uint32_t          *desc_base = (uint32_t *)(tbl_base + 0x200u);
    for (unsigned id = 0u; id < A10FEC_NDESC_TBL; id++) {
        uint32_t *e = desc_base + id * 8u;
        e[0] = (uint32_t)(safe_src & 0xFFFFFFFFu);
        e[1] = (uint32_t)(safe_src >> 32);
        e[2] = (uint32_t)(safe_dst & 0xFFFFFFFFu);
        e[3] = (uint32_t)(safe_dst >> 32);
        e[4] = 1u | (id << 18); // 1 dword (4 bytes)
        e[5] = 0u;
        e[6] = 0u;
        e[7] = 0u;
        st[id] = 0u;
    }
}

uint32_t a10fec_prepare_drain_descs_mem(uint8_t *tbl_base, uint32_t next_id,
                                        uint64_t safe_src, uint64_t safe_dst) {
    if (next_id == 0u || next_id >= A10FEC_NDESC_TBL) {
        return 0u;
    }
    volatile uint32_t *st        = (volatile uint32_t *)tbl_base;
    uint32_t          *desc_base = (uint32_t *)(tbl_base + 0x200u);
    uint32_t           count     = 0u;
    for (unsigned id = next_id; id < A10FEC_NDESC_TBL; id++) {
        uint32_t *e = desc_base + id * 8u;
        e[0] = (uint32_t)(safe_src & 0xFFFFFFFFu);
        e[1] = (uint32_t)(safe_src >> 32);
        e[2] = (uint32_t)(safe_dst & 0xFFFFFFFFu);
        e[3] = (uint32_t)(safe_dst >> 32);
        e[4] = 1u | (id << 18);
        e[5] = 0u;
        e[6] = 0u;
        e[7] = 0u;
        st[id] = 0u;
        count++;
    }
    return count;
}

void a10fec_unpack_msb_bits(uint8_t *out_bits, const uint8_t *packed_bytes,
                            uint32_t bit_offset, uint32_t nbits) {
    if (!out_bits || !packed_bytes || nbits == 0u) {
        return;
    }
    pthread_once(&g_lut_once, init_msb_unpack_lut);

    uint32_t out_idx  = 0u;
    uint32_t cur_bit  = bit_offset;
    uint32_t rem_bits = nbits;

    uint32_t lead_mod = cur_bit & 7u;
    if (lead_mod != 0u) {
        uint32_t take = 8u - lead_mod;
        if (take > rem_bits) {
            take = rem_bits;
        }
        uint8_t b = packed_bytes[cur_bit >> 3];
        for (uint32_t k = 0u; k < take; k++) {
            out_bits[out_idx++] = (uint8_t)((b >> (7u - (lead_mod + k))) & 1u);
        }
        cur_bit  += take;
        rem_bits -= take;
    }

    const uint8_t *src = packed_bytes + (cur_bit >> 3);
    while (rem_bits >= 8u) {
        uint64_t expanded = g_msb_unpack_lut[*src++].u64;
        memcpy(out_bits + out_idx, &expanded, 8u);
        out_idx  += 8u;
        rem_bits -= 8u;
    }

    if (rem_bits > 0u) {
        uint8_t b = *src;
        for (uint32_t k = 0u; k < rem_bits; k++) {
            out_bits[out_idx++] = (uint8_t)((b >> (7u - k)) & 1u);
        }
    }
}

void a10fec_pack_msb_bits(uint8_t *packed_bytes, const uint8_t *in_bits, uint32_t nbits) {
    if (!packed_bytes || !in_bits || nbits == 0u) {
        return;
    }
    uint32_t full_bytes = nbits >> 3;
    for (uint32_t i = 0u; i < full_bytes; i++) {
        const uint8_t *p = in_bits + (i << 3);
        packed_bytes[i] = (uint8_t)(
            ((p[0] & 1u) << 7) | ((p[1] & 1u) << 6) |
            ((p[2] & 1u) << 5) | ((p[3] & 1u) << 4) |
            ((p[4] & 1u) << 3) | ((p[5] & 1u) << 2) |
            ((p[6] & 1u) << 1) | ((p[7] & 1u) << 0));
    }
    uint32_t rem = nbits & 7u;
    if (rem > 0u) {
        const uint8_t *p = in_bits + (full_bytes << 3);
        uint8_t v = 0u;
        for (uint32_t k = 0u; k < rem; k++) {
            v |= (uint8_t)((p[k] & 1u) << (7u - k));
        }
        packed_bytes[full_bytes] = v;
    }
}

// -----------------------------------------------------------------------------
// PCIe / Hugepage / DMA Low-Level Hardware Primitives
// -----------------------------------------------------------------------------
static int check_no_iommu(const char *bdf) {
    char path[256];
    snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/iommu_group", bdf);
    if (access(path, F_OK) == 0) {
        fprintf(stderr, "liba10fec: ABORT %s has an IOMMU group; physical addresses are not bus addresses\n", bdf);
        errno = EPERM;
        return -1;
    }
    return 0;
}

static int enable_bus_master(const char *bdf) {
    char path[256];
    snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/config", bdf);
    int fd = open(path, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "liba10fec: open(%s) failed: %s\n", path, strerror(errno));
        return -1;
    }
    uint16_t cmd = 0u;
    if (pread(fd, &cmd, 2, 0x04) != 2) {
        fprintf(stderr, "liba10fec: pread PCI COMMAND failed: %s\n", strerror(errno));
        close(fd);
        return -1;
    }
    if ((cmd & 0x0006u) != 0x0006u) {
        uint16_t ncmd = (uint16_t)(cmd | 0x0006u);
        if (pwrite(fd, &ncmd, 2, 0x04) != 2) {
            fprintf(stderr, "liba10fec: pwrite PCI COMMAND failed: %s\n", strerror(errno));
            close(fd);
            return -1;
        }
        if (pread(fd, &cmd, 2, 0x04) != 2 || (cmd & 0x0006u) != 0x0006u) {
            fprintf(stderr, "liba10fec: PCI COMMAND failed to stick (0x%04x)\n", cmd);
            close(fd);
            errno = EIO;
            return -1;
        }
    }
    close(fd);
    return 0;
}

static void *map_bar(const char *bdf, int bar_idx, size_t *sz_out) {
    char path[256];
    snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/resource%d", bdf, bar_idx);
    int fd = open(path, O_RDWR | O_SYNC);
    if (fd < 0) {
        fprintf(stderr, "liba10fec: open(%s) failed: %s\n", path, strerror(errno));
        return NULL;
    }
    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size <= 0) {
        fprintf(stderr, "liba10fec: fstat(%s) failed: %s\n", path, strerror(errno));
        close(fd);
        return NULL;
    }
    *sz_out = (size_t)st.st_size;
    void *m = mmap(NULL, (size_t)st.st_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (m == MAP_FAILED) {
        fprintf(stderr, "liba10fec: mmap(%s) failed: %s\n", path, strerror(errno));
        return NULL;
    }
    return m;
}

static int virt2phys(const void *v, uint64_t *phys_out) {
    int fd = open("/proc/self/pagemap", O_RDONLY);
    if (fd < 0) {
        fprintf(stderr, "liba10fec: open(/proc/self/pagemap) failed: %s\n", strerror(errno));
        return -1;
    }
    long ps = sysconf(_SC_PAGESIZE);
    if (ps <= 0) {
        close(fd);
        errno = EINVAL;
        return -1;
    }
    uint64_t entry = 0u;
    off_t off = (off_t)(((uintptr_t)v / (uintptr_t)ps) * 8u);
    if (pread(fd, &entry, 8, off) != 8) {
        fprintf(stderr, "liba10fec: pread pagemap failed: %s\n", strerror(errno));
        close(fd);
        return -1;
    }
    close(fd);
    uint64_t pfn = entry & ((1ull << 55) - 1ull);
    if (!(entry >> 63) || pfn == 0ull) {
        fprintf(stderr, "liba10fec: invalid pagemap entry 0x%016" PRIx64 " (need root / CAP_SYS_ADMIN)\n", entry);
        errno = EACCES;
        return -1;
    }
    *phys_out = pfn * (uint64_t)ps + ((uintptr_t)v % (uintptr_t)ps);
    return 0;
}

static int dma_xfer(a10fec_dev_t *dev, unsigned ctl, unsigned tbl_off, unsigned *next_id,
                    uint64_t src_addr, uint64_t dst_addr, uint32_t bytes, double tmo_sec) {
    if (bytes == 0u || (bytes & 3u) != 0u) {
        return -EINVAL;
    }
    volatile uint32_t *st        = (volatile uint32_t *)(dev->hp + tbl_off);
    uint32_t          *desc_base = (uint32_t *)(dev->hp + tbl_off + 0x200u);
    unsigned           id        = *next_id;
    uint32_t          *e         = desc_base + id * 8u;

    e[0] = (uint32_t)(src_addr & 0xFFFFFFFFu);
    e[1] = (uint32_t)(src_addr >> 32);
    e[2] = (uint32_t)(dst_addr & 0xFFFFFFFFu);
    e[3] = (uint32_t)(dst_addr >> 32);
    e[4] = (bytes / 4u) | (id << 18);
    e[5] = 0u;
    e[6] = 0u;
    e[7] = 0u;
    st[id] = 0u;

    *next_id = (id + 1u) % A10FEC_NDESC_TBL;
    __sync_synchronize();
    bar0_wr32(dev, ctl + 0x10u, id);

    double t0 = now_sec();
    while (st[id] != 1u) {
        if (now_sec() - t0 > tmo_sec) {
            fprintf(stderr, "liba10fec: DMA timeout ctl=0x%03x id=%u status=0x%x lastptr=0x%x\n",
                    ctl, id, st[id], bar0_rd32(dev, ctl + 0x10u));
            return -ETIMEDOUT;
        }
    }
    return 0;
}

// Async-signal-safe DMA ring drain back to index 0 (last_ptr = 127)
static void dma_drain_ring_safe(a10fec_dev_t *dev, unsigned ctl, unsigned tbl_off,
                                unsigned *next_id, uint64_t safe_src, uint64_t safe_dst) {
    if (*next_id == 0u) {
        return;
    }
    uint32_t cnt = a10fec_prepare_drain_descs_mem(dev->hp + tbl_off, *next_id, safe_src, safe_dst);
    if (cnt == 0u) {
        *next_id = 0u;
        return;
    }
    volatile uint32_t *st = (volatile uint32_t *)(dev->hp + tbl_off);
    __sync_synchronize();
    bar0_wr32(dev, ctl + 0x10u, A10FEC_NDESC_TBL - 1u);

    for (uint32_t spin = 0u; spin < A10FEC_DRAIN_SPIN_MAX; spin++) {
        if (st[A10FEC_NDESC_TBL - 1u] == 1u) {
            *next_id = 0u;
            return;
        }
        __sync_synchronize();
    }
}

static void dev_drain_once(a10fec_dev_t *dev) {
    if (!dev || !dev->bar0 || !dev->hp) {
        return;
    }
    if (atomic_exchange(&dev->drained, 1) != 0) {
        return;
    }
    const uint64_t scratch_phys = dev->hp_phys + A10FEC_SCRATCH_OFF;
    dma_drain_ring_safe(dev, A10FEC_DMA_RD_CTL, A10FEC_RD_TBL_OFF, &dev->nrd, scratch_phys, 0ull);
    dma_drain_ring_safe(dev, A10FEC_DMA_WR_CTL, A10FEC_WR_TBL_OFF, &dev->nwr, 0ull, scratch_phys);
}

static void a10fec_atexit_drain(void) {
    for (unsigned i = 0u; i < A10FEC_MAX_ACTIVE_DEVS; i++) {
        a10fec_dev_t *dev = atomic_load(&g_active_devs[i]);
        if (dev) {
            dev_drain_once(dev);
        }
    }
}

static struct sigaction g_prev_sigactions[32];

static void a10fec_signal_handler(int sig) {
    for (unsigned i = 0u; i < A10FEC_MAX_ACTIVE_DEVS; i++) {
        a10fec_dev_t *dev = atomic_load(&g_active_devs[i]);
        if (dev) {
            dev_drain_once(dev);
        }
    }
    if (sig > 0 && sig < 32) {
        sigaction(sig, &g_prev_sigactions[sig], NULL);
    } else {
        struct sigaction sa;
        memset(&sa, 0, sizeof(sa));
        sa.sa_handler = SIG_DFL;
        sigemptyset(&sa.sa_mask);
        sigaction(sig, &sa, NULL);
    }
    raise(sig);
}

static void install_cleanup_hooks(void) {
    atexit(a10fec_atexit_drain);

    // Graceful termination signals: only install if host app did not install its own handler
    const int term_sigs[2] = {SIGINT, SIGTERM};
    for (unsigned i = 0u; i < 2u; i++) {
        int s = term_sigs[i];
        struct sigaction old_sa;
        if (sigaction(s, NULL, &old_sa) == 0 && old_sa.sa_handler == SIG_DFL) {
            g_prev_sigactions[s] = old_sa;
            struct sigaction sa;
            memset(&sa, 0, sizeof(sa));
            sa.sa_handler = a10fec_signal_handler;
            sigemptyset(&sa.sa_mask);
            sa.sa_flags = SA_RESETHAND;
            sigaction(s, &sa, NULL);
        }
    }

    // Fatal crash signals: always chain ahead of existing handler so DMA rings drain before abort
    const int crash_sigs[5] = {SIGABRT, SIGSEGV, SIGBUS, SIGFPE, SIGILL};
    for (unsigned i = 0u; i < 5u; i++) {
        int s = crash_sigs[i];
        struct sigaction old_sa;
        if (s > 0 && s < 32 && sigaction(s, NULL, &old_sa) == 0 &&
            old_sa.sa_handler != SIG_IGN && old_sa.sa_handler != a10fec_signal_handler) {
            g_prev_sigactions[s] = old_sa;
            struct sigaction sa;
            memset(&sa, 0, sizeof(sa));
            sa.sa_handler = a10fec_signal_handler;
            sigemptyset(&sa.sa_mask);
            sa.sa_flags = SA_RESETHAND;
            sigaction(s, &sa, NULL);
        }
    }
}

static void register_active_dev(a10fec_dev_t *dev) {
    pthread_once(&g_hooks_once, install_cleanup_hooks);
    for (unsigned i = 0u; i < A10FEC_MAX_ACTIVE_DEVS; i++) {
        a10fec_dev_t *expected = NULL;
        if (atomic_compare_exchange_strong(&g_active_devs[i], &expected, dev)) {
            return;
        }
    }
}

static void unregister_active_dev(a10fec_dev_t *dev) {
    for (unsigned i = 0u; i < A10FEC_MAX_ACTIVE_DEVS; i++) {
        a10fec_dev_t *expected = dev;
        if (atomic_compare_exchange_strong(&g_active_devs[i], &expected, NULL)) {
            return;
        }
    }
}

static int fec_run_batch(a10fec_dev_t *dev, uint32_t desc_off, uint32_t comp_off,
                         uint32_t batch_cnt, uint32_t ctrl_flags, double tmo_sec,
                         uint32_t *status_out) {
    bar2_wr32(dev, A10FEC_CSR_DESC_BASE_OFF, desc_off);
    bar2_wr32(dev, A10FEC_CSR_COMP_BASE_OFF, comp_off);
    bar2_wr32(dev, A10FEC_CSR_BATCH_COUNT, batch_cnt);
    bar2_wr32(dev, A10FEC_CSR_CTRL, ctrl_flags | A10FEC_CTRL_START_BATCH);

    double t0 = now_sec();
    for (;;) {
        uint32_t st = bar2_rd32(dev, A10FEC_CSR_STATUS);
        if (!(st & A10FEC_STATUS_BUSY) && (st & (A10FEC_STATUS_DONE | A10FEC_STATUS_ERR))) {
            *status_out = st;
            return 0;
        }
        if (now_sec() - t0 > tmo_sec) {
            fprintf(stderr, "liba10fec: FEC engine timeout STATUS=0x%08x COMPLETED=%u/%u\n",
                    st, bar2_rd32(dev, A10FEC_CSR_COMPLETED_CNT), batch_cnt);
            return -ETIMEDOUT;
        }
    }
}

// -----------------------------------------------------------------------------
// Public Lifecycle API
// -----------------------------------------------------------------------------
a10fec_dev_t *a10fec_open(const char *bdf) {
    const char *use_bdf = (bdf && *bdf) ? bdf : A10FEC_DEFAULT_BDF;

    if (check_no_iommu(use_bdf) != 0) {
        return NULL;
    }
    if (enable_bus_master(use_bdf) != 0) {
        return NULL;
    }

    a10fec_dev_t *dev = (a10fec_dev_t *)calloc(1, sizeof(*dev));
    if (!dev) {
        return NULL;
    }
    snprintf(dev->bdf, sizeof(dev->bdf), "%s", use_bdf);
    atomic_init(&dev->drained, 0);

    dev->bar0 = (volatile uint32_t *)map_bar(use_bdf, 0, &dev->bar0_sz);
    if (!dev->bar0) {
        goto fail;
    }
    dev->bar2 = (volatile uint32_t *)map_bar(use_bdf, 2, &dev->bar2_sz);
    if (!dev->bar2) {
        goto fail;
    }

    dev->hp = (uint8_t *)mmap(NULL, A10FEC_HP_BYTES, PROT_READ | PROT_WRITE,
                              MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB | MAP_LOCKED, -1, 0);
    if (dev->hp == MAP_FAILED) {
        fprintf(stderr, "liba10fec: mmap 2 MiB hugepage failed: %s "
                        "(run: echo 4 > /proc/sys/vm/nr_hugepages)\n", strerror(errno));
        dev->hp = NULL;
        goto fail;
    }
    memset(dev->hp, 0, A10FEC_HP_BYTES);

    uint64_t phys_start = 0ull, phys_end = 0ull;
    if (virt2phys(dev->hp, &phys_start) != 0 ||
        virt2phys(dev->hp + A10FEC_HP_BYTES - 1u, &phys_end) != 0) {
        goto fail;
    }
    if (phys_end != phys_start + A10FEC_HP_BYTES - 1u) {
        fprintf(stderr, "liba10fec: hugepage is not physically contiguous\n");
        errno = EFAULT;
        goto fail;
    }
    if (phys_start + A10FEC_HP_BYTES > (1ull << 48)) {
        fprintf(stderr, "liba10fec: hugepage phys 0x%012" PRIx64 " exceeds 48-bit TXS\n", phys_start);
        errno = ERANGE;
        goto fail;
    }
    dev->hp_phys = phys_start;

    // Inspect BAR2 identity, FEC capabilities, and Phase 3B DDR4 HARQ / multi-core status
    dev->caps.sysid         = bar2_rd32(dev, A10FEC_BAR2_SYSID_OFF);
    dev->caps.pcie_stat     = bar2_rd32(dev, A10FEC_BAR2_STAT_OFF);
    dev->caps.magic         = bar2_rd32(dev, A10FEC_CSR_MAGIC);
    dev->caps.raw_caps      = bar2_rd32(dev, A10FEC_CSR_CAPABILITIES);
    dev->caps.abi_ver       = bar2_rd32(dev, A10FEC_CSR_ABI_VER);
    dev->caps.staging_bytes = bar2_rd32(dev, A10FEC_CSR_STAGING_BYTES);

    if (dev->caps.magic != A10FEC_ENGINE_MAGIC || dev->caps.abi_ver != A10FEC_PROTO_VER) {
        fprintf(stderr, "liba10fec: unexpected FEC engine identity on %s (magic=0x%08x abi=%u)\n",
                use_bdf, dev->caps.magic, dev->caps.abi_ver);
        errno = ENODEV;
        goto fail;
    }
    if (dev->caps.staging_bytes < 4096u || dev->caps.staging_bytes > A10FEC_MAX_STAGING_BYTES) {
        fprintf(stderr, "liba10fec: invalid staging_bytes=%u on %s\n",
                dev->caps.staging_bytes, use_bdf);
        errno = EIO;
        goto fail;
    }

    a10fec_parse_caps_flags(dev->caps.raw_caps, dev->caps.staging_bytes, &dev->caps);

    uint32_t hstat_raw = bar2_rd32(dev, A10FEC_CSR_HARQ_STATUS);
    a10fec_harq_status_t hst;
    a10fec_parse_harq_status(hstat_raw, 0u, 0u, 0u, 0u, &hst);
    dev->caps.has_harq      = hst.has_harq;
    dev->caps.top_cal_ok    = hst.top_cal_ok;
    dev->caps.bot_cal_ok    = hst.bot_cal_ok;
    dev->caps.num_dec_cores = (hst.num_dec_cores != 0u)
                            ? hst.num_dec_cores
                            : (dev->caps.has_ext_dec ? 1u : 0u);

    if (pthread_mutex_init(&dev->lock, NULL) != 0) {
        goto fail;
    }
    dev->next_cookie = 1ull;

    // Reset FEC engine state cleanly
    bar2_wr32(dev, A10FEC_CSR_CTRL, A10FEC_CTRL_SOFT_RESET);

    // Pre-populate all 128 RD/WR DMA descriptor entries with safe hugepage scratch addresses
    const uint64_t scratch_phys = dev->hp_phys + A10FEC_SCRATCH_OFF;
    a10fec_init_desc_table_mem(dev->hp + A10FEC_RD_TBL_OFF, scratch_phys, 0ull);
    a10fec_init_desc_table_mem(dev->hp + A10FEC_WR_TBL_OFF, 0ull, scratch_phys);
    __sync_synchronize();

    // Detect if a prior process terminated abruptly (e.g., SIGKILL) leaving DMA rings mid-cycle
    const uint32_t prev_rd_last = bar0_rd32(dev, A10FEC_DMA_RD_CTL + 0x10u);
    const uint32_t prev_wr_last = bar0_rd32(dev, A10FEC_DMA_WR_CTL + 0x10u);

    dev->nrd = 0u;
    dev->nwr = 0u;

    // Program Arria 10 HIP internal Read & Write DMA descriptor controllers
    bar0_wr32(dev, A10FEC_DMA_RD_CTL + 0x00u, (uint32_t)((dev->hp_phys + A10FEC_RD_TBL_OFF) & 0xFFFFFFFFu));
    bar0_wr32(dev, A10FEC_DMA_RD_CTL + 0x04u, (uint32_t)((dev->hp_phys + A10FEC_RD_TBL_OFF) >> 32));
    bar0_wr32(dev, A10FEC_DMA_RD_CTL + 0x0Cu, 0u);
    bar0_wr32(dev, A10FEC_DMA_RD_CTL + 0x08u, A10FEC_EP_RD_DTS_ADDR);
    bar0_wr32(dev, A10FEC_DMA_RD_CTL + 0x14u, A10FEC_NDESC_TBL - 1u);
    bar0_wr32(dev, A10FEC_DMA_RD_CTL + 0x18u, 1u);

    bar0_wr32(dev, A10FEC_DMA_WR_CTL + 0x00u, (uint32_t)((dev->hp_phys + A10FEC_WR_TBL_OFF) & 0xFFFFFFFFu));
    bar0_wr32(dev, A10FEC_DMA_WR_CTL + 0x04u, (uint32_t)((dev->hp_phys + A10FEC_WR_TBL_OFF) >> 32));
    bar0_wr32(dev, A10FEC_DMA_WR_CTL + 0x0Cu, 0u);
    bar0_wr32(dev, A10FEC_DMA_WR_CTL + 0x08u, A10FEC_EP_WR_DTS_ADDR);
    bar0_wr32(dev, A10FEC_DMA_WR_CTL + 0x14u, A10FEC_NDESC_TBL - 1u);
    bar0_wr32(dev, A10FEC_DMA_WR_CTL + 0x18u, 1u);

    // Self-heal mid-ring state: if hardware LAST_PTR is in [0..126], safely walk remaining
    // scratch descriptors up to 127 so internal next_ptr wraps cleanly back to 0.
    if (prev_rd_last < (A10FEC_NDESC_TBL - 1u)) {
        unsigned recover_rd = prev_rd_last + 1u;
        dma_drain_ring_safe(dev, A10FEC_DMA_RD_CTL, A10FEC_RD_TBL_OFF, &recover_rd, scratch_phys, 0ull);
    }
    if (prev_wr_last < (A10FEC_NDESC_TBL - 1u)) {
        unsigned recover_wr = prev_wr_last + 1u;
        dma_drain_ring_safe(dev, A10FEC_DMA_WR_CTL, A10FEC_WR_TBL_OFF, &recover_wr, 0ull, scratch_phys);
    }

    register_active_dev(dev);
    return dev;

fail:
    if (dev->hp) {
        munmap(dev->hp, A10FEC_HP_BYTES);
    }
    if (dev->bar2) {
        munmap((void *)(uintptr_t)dev->bar2, dev->bar2_sz);
    }
    if (dev->bar0) {
        munmap((void *)(uintptr_t)dev->bar0, dev->bar0_sz);
    }
    free(dev);
    return NULL;
}

void a10fec_close(a10fec_dev_t *dev) {
    if (!dev) {
        return;
    }
    unregister_active_dev(dev);

    pthread_mutex_lock(&dev->lock);
    dev_drain_once(dev);
    pthread_mutex_unlock(&dev->lock);

    pthread_mutex_destroy(&dev->lock);
    if (dev->hp) {
        munmap(dev->hp, A10FEC_HP_BYTES);
    }
    if (dev->bar2) {
        munmap((void *)(uintptr_t)dev->bar2, dev->bar2_sz);
    }
    if (dev->bar0) {
        munmap((void *)(uintptr_t)dev->bar0, dev->bar0_sz);
    }
    free(dev);
}

a10fec_dev_t *a10fec_acquire_default(const char *bdf) {
    const char *use_bdf = (bdf && *bdf) ? bdf : A10FEC_DEFAULT_BDF;
    pthread_mutex_lock(&g_singleton_lock);
    if (g_singleton_dev) {
        if (strcmp(g_singleton_bdf, use_bdf) == 0) {
            g_singleton_refs++;
            a10fec_dev_t *ret = g_singleton_dev;
            pthread_mutex_unlock(&g_singleton_lock);
            return ret;
        }
        pthread_mutex_unlock(&g_singleton_lock);
        errno = EBUSY;
        return NULL;
    }

    a10fec_dev_t *dev = a10fec_open(use_bdf);
    if (dev) {
        g_singleton_dev  = dev;
        g_singleton_refs = 1u;
        snprintf(g_singleton_bdf, sizeof(g_singleton_bdf), "%s", use_bdf);
    }
    pthread_mutex_unlock(&g_singleton_lock);
    return dev;
}

void a10fec_release_default(a10fec_dev_t *dev) {
    if (!dev) {
        return;
    }
    a10fec_dev_t *to_close = NULL;
    pthread_mutex_lock(&g_singleton_lock);
    if (dev == g_singleton_dev && g_singleton_refs > 0u) {
        g_singleton_refs--;
        if (g_singleton_refs == 0u) {
            to_close         = g_singleton_dev;
            g_singleton_dev  = NULL;
            g_singleton_bdf[0] = '\0';
        }
    }
    pthread_mutex_unlock(&g_singleton_lock);

    if (to_close) {
        a10fec_close(to_close);
    }
}

int a10fec_get_caps(const a10fec_dev_t *dev, a10fec_caps_t *caps_out) {
    if (!dev || !caps_out) {
        return -EINVAL;
    }
    *caps_out = dev->caps;
    return 0;
}

int a10fec_get_stats(a10fec_dev_t *dev, a10fec_stats_t *stats_out) {
    if (!dev || !stats_out) {
        return -EINVAL;
    }
    pthread_mutex_lock(&dev->lock);
    uint32_t ops_lo = bar2_rd32(dev, A10FEC_CSR_TOTAL_OPS_LO);
    uint32_t ops_hi = bar2_rd32(dev, A10FEC_CSR_TOTAL_OPS_HI);
    stats_out->hw_total_ops       = ((uint64_t)ops_hi << 32) | (uint64_t)ops_lo;
    stats_out->last_hw_cycles     = bar2_rd32(dev, A10FEC_CSR_LAST_CYCLES);
    stats_out->hw_invalid_cnt     = bar2_rd32(dev, A10FEC_CSR_INVALID_CNT);
    stats_out->hw_err_code        = bar2_rd32(dev, A10FEC_CSR_ERR_CODE);
    stats_out->pcie_stat          = bar2_rd32(dev, A10FEC_BAR2_STAT_OFF);
    stats_out->staging_bytes      = dev->caps.staging_bytes;
    stats_out->sw_enc_ops         = dev->sw_enc_ops;
    stats_out->sw_dec_ops         = dev->sw_dec_ops;
    stats_out->sw_batches         = dev->sw_batches;
    stats_out->sw_errors          = dev->sw_errors;
    stats_out->sw_total_hw_cycles = dev->sw_total_hw_cycles;
    pthread_mutex_unlock(&dev->lock);
    return 0;
}

int a10fec_get_harq_status(a10fec_dev_t *dev, a10fec_harq_status_t *status_out) {
    if (!dev || !status_out) {
        return -EINVAL;
    }
    pthread_mutex_lock(&dev->lock);
    uint32_t raw_status       = bar2_rd32(dev, A10FEC_CSR_HARQ_STATUS);
    uint32_t fast_path_hits   = bar2_rd32(dev, A10FEC_CSR_HARQ_FAST_PATH_HITS);
    uint32_t ch0_beats        = bar2_rd32(dev, A10FEC_CSR_HARQ_CH0_BEATS);
    uint32_t ch1_beats        = bar2_rd32(dev, A10FEC_CSR_HARQ_CH1_BEATS);
    uint32_t isolation_clears = bar2_rd32(dev, A10FEC_CSR_HARQ_ISOLATION_CLEARS);
    pthread_mutex_unlock(&dev->lock);

    a10fec_parse_harq_status(raw_status, fast_path_hits, ch0_beats, ch1_beats,
                             isolation_clears, status_out);
    return 0;
}

int a10fec_harq_scrub(a10fec_dev_t *dev) {
    if (!dev) {
        return -EINVAL;
    }
    if (!dev->caps.has_harq) {
        return -ENOTSUP;
    }
    pthread_mutex_lock(&dev->lock);
    bar2_wr32(dev, A10FEC_CSR_CTRL, A10FEC_CTRL_HARQ_SCRUB);
    double t0 = now_sec();
    int rc = 0;
    for (;;) {
        uint32_t hstat = bar2_rd32(dev, A10FEC_CSR_HARQ_STATUS);
        if ((hstat & A10FEC_HARQ_SCRUB_DONE) != 0u) {
            break;
        }
        if (now_sec() - t0 > A10FEC_SCRUB_TMO_SEC) {
            fprintf(stderr, "liba10fec: HARQ_SCRUB timeout (HARQ_STATUS=0x%08x)\n", hstat);
            rc = -ETIMEDOUT;
            break;
        }
    }
    pthread_mutex_unlock(&dev->lock);
    return rc;
}

int a10fec_soft_reset(a10fec_dev_t *dev) {
    if (!dev) {
        return -EINVAL;
    }
    pthread_mutex_lock(&dev->lock);
    bar2_wr32(dev, A10FEC_CSR_CTRL, A10FEC_CTRL_SOFT_RESET);
    pthread_mutex_unlock(&dev->lock);
    return 0;
}

// -----------------------------------------------------------------------------
// Encode Execution (Single-CB & Batched with Automatic Staging-Window Chunking)
// -----------------------------------------------------------------------------
static int encode_subbatch_locked(a10fec_dev_t *dev,
                                  const a10fec_encode_params_t *params,
                                  uint32_t count,
                                  a10fec_encode_result_t *res_out,
                                  const a10fec_batch_layout_t *layout,
                                  const uint32_t *src_offs,
                                  const uint32_t *dst_offs) {
    uint8_t *tx = dev->hp + A10FEC_RD_STAGE_OFF;
    uint8_t *rx = dev->hp + A10FEC_WR_STAGE_OFF;

    struct a10fec_desc_v1 *descs = (struct a10fec_desc_v1 *)(tx + layout->desc_off);
    uint64_t cookie_base = dev->next_cookie;
    dev->next_cookie += count;

    for (uint32_t i = 0u; i < count; i++) {
        int rc = a10fec_fill_encode_desc(&descs[i], &params[i], cookie_base + i,
                                         (uint64_t)src_offs[i], (uint64_t)dst_offs[i]);
        if (rc != 0) {
            return rc;
        }
        if (descs[i].src_length > 0u) {
            memcpy(tx + src_offs[i], params[i].src, descs[i].src_length);
        }
    }

    int rc = dma_xfer(dev, A10FEC_DMA_RD_CTL, A10FEC_RD_TBL_OFF, &dev->nrd,
                      dev->hp_phys + A10FEC_RD_STAGE_OFF, 0ull, layout->rd_bytes, A10FEC_DMA_TMO_SEC);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    uint32_t st = 0u;
    rc = fec_run_batch(dev, layout->desc_off, layout->comp_off, count, 0u, A10FEC_FEC_TMO_SEC, &st);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    rc = dma_xfer(dev, A10FEC_DMA_WR_CTL, A10FEC_WR_TBL_OFF, &dev->nwr,
                  (uint64_t)layout->wr_off, dev->hp_phys + A10FEC_WR_STAGE_OFF + layout->wr_off,
                  layout->wr_bytes, A10FEC_DMA_TMO_SEC);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    const uint32_t cycles = bar2_rd32(dev, A10FEC_CSR_LAST_CYCLES);
    dev->sw_batches++;
    dev->sw_total_hw_cycles += cycles;

    const struct a10fec_comp_v1 *comps = (const struct a10fec_comp_v1 *)(rx + layout->comp_off);
    int batch_rc = 0;
    for (uint32_t i = 0u; i < count; i++) {
        const struct a10fec_comp_v1 *c = &comps[i];
        if (res_out) {
            res_out[i].status        = c->status;
            res_out[i].error_code    = c->error_code;
            res_out[i].output_length = c->output_length;
            res_out[i].hw_cycles     = cycles;
            memcpy(res_out[i].error_message, c->error_message, 32u);
            res_out[i].error_message[32] = '\0';
        }
        if (c->magic != A10FEC_DESC_MAGIC || c->version != A10FEC_PROTO_VER ||
            c->cookie != (cookie_base + i)) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = -EPROTO;
            }
            continue;
        }
        if (c->status != A10FEC_COMP_OK) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = (c->status == A10FEC_COMP_UNSUPPORTED) ? -ENOTSUP : -EPROTO;
            }
            continue;
        }
        if (c->output_length > params[i].dst_cap) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = -EIO;
            }
            continue;
        }
        if (c->output_length > 0u) {
            memcpy(params[i].dst, rx + dst_offs[i], c->output_length);
        }
        dev->sw_enc_ops++;
    }

    if (batch_rc == 0 && (st & A10FEC_STATUS_ERR)) {
        dev->sw_errors++;
        batch_rc = -EIO;
    }
    return batch_rc;
}

int a10fec_encode_batch(a10fec_dev_t *dev,
                        const a10fec_encode_params_t *params,
                        uint32_t count,
                        a10fec_encode_result_t *res_out) {
    if (!dev || !params || count == 0u) {
        return -EINVAL;
    }
    if (!dev->caps.has_ext_enc) {
        return -ENOTSUP;
    }

    a10fec_batch_item_size_t stack_items[64];
    uint32_t stack_src_offs[64];
    uint32_t stack_dst_offs[64];

    a10fec_batch_item_size_t *items    = stack_items;
    uint32_t                 *src_offs = stack_src_offs;
    uint32_t                 *dst_offs = stack_dst_offs;
    if (count > 64u) {
        items    = (a10fec_batch_item_size_t *)malloc(count * sizeof(*items));
        src_offs = (uint32_t *)malloc(count * sizeof(*src_offs));
        dst_offs = (uint32_t *)malloc(count * sizeof(*dst_offs));
        if (!items || !src_offs || !dst_offs) {
            free(items);
            free(src_offs);
            free(dst_offs);
            return -ENOMEM;
        }
    }

    int rc = 0;
    for (uint32_t i = 0u; i < count; i++) {
        if (!params[i].src || !params[i].dst) {
            rc = -EINVAL;
            break;
        }
        if (params[i].dl_scram_mod && !dev->caps.has_phase5a) {
            rc = -ENOTSUP;
            break;
        }
        struct a10fec_desc_v1 tmp;
        rc = a10fec_fill_encode_desc(&tmp, &params[i], 1ull, A10FEC_ADDR_ALIGN, A10FEC_ADDR_ALIGN);
        if (rc != 0) {
            break;
        }
        items[i].src_bytes = tmp.src_length;
        items[i].dst_bytes = tmp.dst_length;
    }

    if (rc == 0) {
        pthread_mutex_lock(&dev->lock);
        uint32_t idx = 0u;
        while (idx < count && rc == 0) {
            uint32_t chunk = 0u;
            a10fec_batch_layout_t layout;
            rc = a10fec_next_batch_chunk(&items[idx], count - idx,
                                         dev->caps.staging_bytes, dev->caps.max_batch,
                                         &chunk, &layout, src_offs, dst_offs);
            if (rc != 0) {
                break;
            }
            rc = encode_subbatch_locked(dev, &params[idx], chunk,
                                        res_out ? &res_out[idx] : NULL,
                                        &layout, src_offs, dst_offs);
            idx += chunk;
        }
        pthread_mutex_unlock(&dev->lock);
    }

    if (count > 64u) {
        free(items);
        free(src_offs);
        free(dst_offs);
    }
    return rc;
}

int a10fec_encode_cb(a10fec_dev_t *dev,
                     const a10fec_encode_params_t *params,
                     a10fec_encode_result_t *res_out) {
    return a10fec_encode_batch(dev, params, 1u, res_out);
}

// -----------------------------------------------------------------------------
// Decode Execution (Single-CB & Batched with Automatic Staging-Window Chunking)
// -----------------------------------------------------------------------------
static int decode_subbatch_locked(a10fec_dev_t *dev,
                                  const a10fec_decode_params_t *params,
                                  uint32_t count,
                                  a10fec_decode_result_t *res_out,
                                  const a10fec_batch_layout_t *layout,
                                  const uint32_t *src_offs,
                                  const uint32_t *dst_offs) {
    uint8_t *tx = dev->hp + A10FEC_RD_STAGE_OFF;
    uint8_t *rx = dev->hp + A10FEC_WR_STAGE_OFF;

    struct a10fec_desc_v1 *descs = (struct a10fec_desc_v1 *)(tx + layout->desc_off);
    uint64_t cookie_base = dev->next_cookie;
    dev->next_cookie += count;

    for (uint32_t i = 0u; i < count; i++) {
        int rc = a10fec_fill_decode_desc(&descs[i], &params[i], cookie_base + i,
                                         (uint64_t)src_offs[i], (uint64_t)dst_offs[i]);
        if (rc != 0) {
            return rc;
        }
        if (descs[i].src_length > 0u) {
            memcpy(tx + src_offs[i], params[i].llrs, descs[i].src_length);
        }
    }

    int rc = dma_xfer(dev, A10FEC_DMA_RD_CTL, A10FEC_RD_TBL_OFF, &dev->nrd,
                      dev->hp_phys + A10FEC_RD_STAGE_OFF, 0ull, layout->rd_bytes, A10FEC_DMA_TMO_SEC);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    uint32_t st = 0u;
    rc = fec_run_batch(dev, layout->desc_off, layout->comp_off, count, 0u, A10FEC_FEC_TMO_SEC, &st);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    rc = dma_xfer(dev, A10FEC_DMA_WR_CTL, A10FEC_WR_TBL_OFF, &dev->nwr,
                  (uint64_t)layout->wr_off, dev->hp_phys + A10FEC_WR_STAGE_OFF + layout->wr_off,
                  layout->wr_bytes, A10FEC_DMA_TMO_SEC);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    const uint32_t cycles = bar2_rd32(dev, A10FEC_CSR_LAST_CYCLES);
    dev->sw_batches++;
    dev->sw_total_hw_cycles += cycles;

    const struct a10fec_comp_v1 *comps = (const struct a10fec_comp_v1 *)(rx + layout->comp_off);
    int batch_rc = 0;
    for (uint32_t i = 0u; i < count; i++) {
        const struct a10fec_comp_v1 *c = &comps[i];
        if (res_out) {
            res_out[i].status        = c->status;
            res_out[i].converged     = (c->status == A10FEC_COMP_OK);
            res_out[i].crc_result    = c->crc_result;
            res_out[i].actual_iters  = c->actual_iterations;
            res_out[i].error_code    = c->error_code;
            res_out[i].output_length = c->output_length;
            res_out[i].hw_cycles     = cycles;
            memcpy(res_out[i].error_message, c->error_message, 32u);
            res_out[i].error_message[32] = '\0';
        }
        if (c->magic != A10FEC_DESC_MAGIC || c->version != A10FEC_PROTO_VER ||
            c->cookie != (cookie_base + i)) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = -EPROTO;
            }
            continue;
        }
        if (c->status == A10FEC_COMP_DECODE_FAILED) {
            // Non-convergence is a normal PHY outcome (dst untouched, output_length == 0)
            dev->sw_dec_ops++;
            continue;
        }
        if (c->status != A10FEC_COMP_OK) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = (c->status == A10FEC_COMP_UNSUPPORTED) ? -ENOTSUP : -EPROTO;
            }
            continue;
        }
        if (c->output_length > params[i].dst_cap) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = -EIO;
            }
            continue;
        }
        if (c->output_length > 0u) {
            memcpy(params[i].dst, rx + dst_offs[i], c->output_length);
        }
        dev->sw_dec_ops++;
    }

    (void)st;
    return batch_rc;
}

int a10fec_decode_batch(a10fec_dev_t *dev,
                        const a10fec_decode_params_t *params,
                        uint32_t count,
                        a10fec_decode_result_t *res_out) {
    if (!dev || !params || count == 0u) {
        return -EINVAL;
    }
    if (!dev->caps.has_ext_dec) {
        return -ENOTSUP;
    }

    a10fec_batch_item_size_t stack_items[64];
    uint32_t stack_src_offs[64];
    uint32_t stack_dst_offs[64];

    a10fec_batch_item_size_t *items    = stack_items;
    uint32_t                 *src_offs = stack_src_offs;
    uint32_t                 *dst_offs = stack_dst_offs;
    if (count > 64u) {
        items    = (a10fec_batch_item_size_t *)malloc(count * sizeof(*items));
        src_offs = (uint32_t *)malloc(count * sizeof(*src_offs));
        dst_offs = (uint32_t *)malloc(count * sizeof(*dst_offs));
        if (!items || !src_offs || !dst_offs) {
            free(items);
            free(src_offs);
            free(dst_offs);
            return -ENOMEM;
        }
    }

    int rc = 0;
    for (uint32_t i = 0u; i < count; i++) {
        if (!params[i].llrs || !params[i].dst) {
            rc = -EINVAL;
            break;
        }
        struct a10fec_desc_v1 tmp;
        rc = a10fec_fill_decode_desc(&tmp, &params[i], 1ull, A10FEC_ADDR_ALIGN, A10FEC_ADDR_ALIGN);
        if (rc != 0) {
            break;
        }
        items[i].src_bytes = tmp.src_length;
        items[i].dst_bytes = tmp.dst_length;
    }

    if (rc == 0) {
        pthread_mutex_lock(&dev->lock);
        uint32_t idx = 0u;
        while (idx < count && rc == 0) {
            uint32_t chunk = 0u;
            a10fec_batch_layout_t layout;
            rc = a10fec_next_batch_chunk(&items[idx], count - idx,
                                         dev->caps.staging_bytes, dev->caps.max_batch,
                                         &chunk, &layout, src_offs, dst_offs);
            if (rc != 0) {
                break;
            }
            rc = decode_subbatch_locked(dev, &params[idx], chunk,
                                        res_out ? &res_out[idx] : NULL,
                                        &layout, src_offs, dst_offs);
            idx += chunk;
        }
        pthread_mutex_unlock(&dev->lock);
    }

    if (count > 64u) {
        free(items);
        free(src_offs);
        free(dst_offs);
    }
    return rc;
}

int a10fec_decode_cb(a10fec_dev_t *dev,
                     const a10fec_decode_params_t *params,
                     a10fec_decode_result_t *res_out) {
    return a10fec_decode_batch(dev, params, 1u, res_out);
}

// -----------------------------------------------------------------------------
// Phase 5B: PDSCH Precoder Execution (OP=3, Single with Auto-Split & Batched)
// -----------------------------------------------------------------------------
static int precode_subbatch_locked(a10fec_dev_t *dev,
                                   const a10fec_precode_params_t *params,
                                   uint32_t count,
                                   a10fec_precode_result_t *res_out,
                                   const a10fec_batch_layout_t *layout,
                                   const uint32_t *src_offs,
                                   const uint32_t *dst_offs) {
    uint8_t *tx = dev->hp + A10FEC_RD_STAGE_OFF;
    uint8_t *rx = dev->hp + A10FEC_WR_STAGE_OFF;

    struct a10fec_desc_v1 *descs = (struct a10fec_desc_v1 *)(tx + layout->desc_off);
    uint64_t cookie_base = dev->next_cookie;
    dev->next_cookie += count;

    for (uint32_t i = 0u; i < count; i++) {
        int rc = a10fec_fill_precode_desc(&descs[i], &params[i], cookie_base + i,
                                          (uint64_t)src_offs[i], (uint64_t)dst_offs[i]);
        if (rc != 0) {
            return rc;
        }
        if (descs[i].src_length > 0u) {
            memcpy(tx + src_offs[i], params[i].src_ci8, descs[i].src_length);
        }
    }

    int rc = dma_xfer(dev, A10FEC_DMA_RD_CTL, A10FEC_RD_TBL_OFF, &dev->nrd,
                      dev->hp_phys + A10FEC_RD_STAGE_OFF, 0ull, layout->rd_bytes, A10FEC_DMA_TMO_SEC);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    uint32_t st = 0u;
    rc = fec_run_batch(dev, layout->desc_off, layout->comp_off, count, 0u, A10FEC_FEC_TMO_SEC, &st);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    rc = dma_xfer(dev, A10FEC_DMA_WR_CTL, A10FEC_WR_TBL_OFF, &dev->nwr,
                  (uint64_t)layout->wr_off, dev->hp_phys + A10FEC_WR_STAGE_OFF + layout->wr_off,
                  layout->wr_bytes, A10FEC_DMA_TMO_SEC);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    const uint32_t cycles = bar2_rd32(dev, A10FEC_CSR_LAST_CYCLES);
    dev->sw_batches++;
    dev->sw_total_hw_cycles += cycles;

    const struct a10fec_comp_v1 *comps = (const struct a10fec_comp_v1 *)(rx + layout->comp_off);
    int batch_rc = 0;
    for (uint32_t i = 0u; i < count; i++) {
        const struct a10fec_comp_v1 *c = &comps[i];
        if (res_out) {
            res_out[i].status        = c->status;
            res_out[i].error_code    = c->error_code;
            res_out[i].output_length = c->output_length;
            res_out[i].hw_cycles     = cycles;
            memcpy(res_out[i].error_message, c->error_message, 32u);
            res_out[i].error_message[32] = '\0';
        }
        if (c->magic != A10FEC_DESC_MAGIC || c->version != A10FEC_PROTO_VER ||
            c->cookie != (cookie_base + i)) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = -EPROTO;
            }
            continue;
        }
        if (c->status != A10FEC_COMP_OK) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = (c->status == A10FEC_COMP_UNSUPPORTED) ? -ENOTSUP : -EPROTO;
            }
            continue;
        }
        if (c->output_length > params[i].dst_cap_bytes) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = -EIO;
            }
            continue;
        }
        if (c->output_length > 0u) {
            memcpy(params[i].dst_cbf16, rx + dst_offs[i], c->output_length);
        }
        dev->sw_enc_ops++;
    }

    if (batch_rc == 0 && (st & A10FEC_STATUS_ERR)) {
        dev->sw_errors++;
        batch_rc = -EIO;
    }
    return batch_rc;
}

int a10fec_pdsch_precode_batch(a10fec_dev_t *dev,
                               const a10fec_precode_params_t *params,
                               uint32_t count,
                               a10fec_precode_result_t *res_out) {
    if (!dev || !params || count == 0u) {
        return -EINVAL;
    }
    if (!dev->caps.has_phase5b) {
        return -ENOTSUP;
    }

    a10fec_batch_item_size_t stack_items[64];
    uint32_t stack_src_offs[64];
    uint32_t stack_dst_offs[64];

    a10fec_batch_item_size_t *items    = stack_items;
    uint32_t                 *src_offs = stack_src_offs;
    uint32_t                 *dst_offs = stack_dst_offs;
    if (count > 64u) {
        items    = (a10fec_batch_item_size_t *)malloc(count * sizeof(*items));
        src_offs = (uint32_t *)malloc(count * sizeof(*src_offs));
        dst_offs = (uint32_t *)malloc(count * sizeof(*dst_offs));
        if (!items || !src_offs || !dst_offs) {
            free(items);
            free(src_offs);
            free(dst_offs);
            return -ENOMEM;
        }
    }

    int rc = 0;
    for (uint32_t i = 0u; i < count; i++) {
        if (!params[i].src_ci8 || !params[i].dst_cbf16) {
            rc = -EINVAL;
            break;
        }
        struct a10fec_desc_v1 tmp;
        rc = a10fec_fill_precode_desc(&tmp, &params[i], 1ull, A10FEC_ADDR_ALIGN, A10FEC_ADDR_ALIGN);
        if (rc != 0) {
            break;
        }
        items[i].src_bytes = tmp.src_length;
        items[i].dst_bytes = tmp.dst_length;
    }

    if (rc == 0) {
        pthread_mutex_lock(&dev->lock);
        uint32_t idx = 0u;
        while (idx < count && rc == 0) {
            uint32_t chunk = 0u;
            a10fec_batch_layout_t layout;
            rc = a10fec_next_batch_chunk(&items[idx], count - idx,
                                         dev->caps.staging_bytes, dev->caps.max_batch,
                                         &chunk, &layout, src_offs, dst_offs);
            if (rc != 0) {
                break;
            }
            rc = precode_subbatch_locked(dev, &params[idx], chunk,
                                         res_out ? &res_out[idx] : NULL,
                                         &layout, src_offs, dst_offs);
            idx += chunk;
        }
        pthread_mutex_unlock(&dev->lock);
    }

    if (count > 64u) {
        free(items);
        free(src_offs);
        free(dst_offs);
    }
    return rc;
}

int a10fec_pdsch_precode(a10fec_dev_t *dev,
                         const a10fec_precode_params_t *params,
                         a10fec_precode_result_t *res_out) {
    if (!dev || !params || !params->src_ci8 || !params->dst_cbf16) {
        return -EINVAL;
    }
    if (!dev->caps.has_phase5b) {
        return -ENOTSUP;
    }

    struct a10fec_desc_v1 check_desc;
    int rc = a10fec_fill_precode_desc(&check_desc, params, 1ull, A10FEC_ADDR_ALIGN, A10FEC_ADDR_ALIGN);
    if (rc != 0) {
        return rc;
    }

    // Fast path: entire precoding job fits in one staging RAM window
    a10fec_batch_item_size_t one_item = { check_desc.src_length, check_desc.dst_length };
    a10fec_batch_layout_t    layout;
    uint32_t                 src_off = 0u, dst_off = 0u;
    if (a10fec_plan_batch_layout(&one_item, 1u, dev->caps.staging_bytes, dev->caps.max_batch,
                                 &layout, &src_off, &dst_off) == 0) {
        return a10fec_pdsch_precode_batch(dev, params, 1u, res_out);
    }

    // Auto-split large RE span across staging RAM, scattering port-planar chunks cleanly
    const uint32_t bytes_per_re = (uint32_t)params->nof_layers * 2u + (uint32_t)params->nof_ports * 4u;
    if (dev->caps.staging_bytes <= 512u || bytes_per_re == 0u) {
        return -ENOSPC;
    }
    const uint32_t max_chunk_re = (dev->caps.staging_bytes - 512u) / bytes_per_re;
    if (max_chunk_re == 0u) {
        return -ENOSPC;
    }

    a10fec_cbf16_t *tmp_dst = (a10fec_cbf16_t *)malloc((size_t)max_chunk_re * params->nof_ports * sizeof(a10fec_cbf16_t));
    if (!tmp_dst) {
        return -ENOMEM;
    }

    a10fec_precode_result_t agg_res;
    memset(&agg_res, 0, sizeof(agg_res));
    uint32_t re_done = 0u;
    while (re_done < params->nof_re) {
        uint32_t chunk_re = params->nof_re - re_done;
        if (chunk_re > max_chunk_re) {
            chunk_re = max_chunk_re;
        }
        a10fec_precode_params_t sub = *params;
        sub.nof_re        = chunk_re;
        sub.src_ci8       = params->src_ci8 + (size_t)re_done * params->nof_layers * 2u;
        sub.dst_cbf16     = tmp_dst;
        sub.dst_cap_bytes = chunk_re * (uint32_t)params->nof_ports * (uint32_t)sizeof(a10fec_cbf16_t);

        a10fec_precode_result_t sub_res;
        rc = a10fec_pdsch_precode_batch(dev, &sub, 1u, &sub_res);
        if (rc != 0) {
            if (res_out) {
                *res_out = sub_res;
            }
            free(tmp_dst);
            return rc;
        }
        for (uint32_t p = 0u; p < params->nof_ports; p++) {
            memcpy(params->dst_cbf16 + (size_t)p * params->nof_re + re_done,
                   tmp_dst + (size_t)p * chunk_re,
                   (size_t)chunk_re * sizeof(a10fec_cbf16_t));
        }
        agg_res.status         = sub_res.status;
        agg_res.error_code     = sub_res.error_code;
        agg_res.output_length += sub_res.output_length;
        agg_res.hw_cycles     += sub_res.hw_cycles;
        re_done += chunk_re;
    }

    free(tmp_dst);
    if (res_out) {
        *res_out = agg_res;
    }
    return 0;
}

// -----------------------------------------------------------------------------
// Phase 5A/5B: PUSCH Rx Front-End Execution (OP=4, Batched with Auto-Chunking)
// -----------------------------------------------------------------------------
static int pusch_rx_fe_subbatch_locked(a10fec_dev_t *dev,
                                       const a10fec_pusch_rx_fe_params_t *params,
                                       a10fec_pusch_rx_fe_result_t *results,
                                       uint32_t count,
                                       const a10fec_batch_layout_t *layout,
                                       const uint32_t *src_offs,
                                       const uint32_t *dst_offs) {
    uint8_t *tx = dev->hp + A10FEC_RD_STAGE_OFF;
    uint8_t *rx = dev->hp + A10FEC_WR_STAGE_OFF;

    struct a10fec_desc_v1 *descs = (struct a10fec_desc_v1 *)(tx + layout->desc_off);
    uint64_t cookie_base = dev->next_cookie;
    dev->next_cookie += count;

    for (uint32_t i = 0u; i < count; i++) {
        int rc = a10fec_fill_pusch_rx_fe_desc(&descs[i], &params[i], cookie_base + i,
                                              (uint64_t)src_offs[i], (uint64_t)dst_offs[i]);
        if (rc != 0) {
            return rc;
        }
        if (descs[i].src_length > 0u) {
            memcpy(tx + src_offs[i], params[i].src, descs[i].src_length);
        }
    }

    int rc = dma_xfer(dev, A10FEC_DMA_RD_CTL, A10FEC_RD_TBL_OFF, &dev->nrd,
                      dev->hp_phys + A10FEC_RD_STAGE_OFF, 0ull, layout->rd_bytes, A10FEC_DMA_TMO_SEC);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    uint32_t st = 0u;
    rc = fec_run_batch(dev, layout->desc_off, layout->comp_off, count, 0u, A10FEC_FEC_TMO_SEC, &st);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    rc = dma_xfer(dev, A10FEC_DMA_WR_CTL, A10FEC_WR_TBL_OFF, &dev->nwr,
                  (uint64_t)layout->wr_off, dev->hp_phys + A10FEC_WR_STAGE_OFF + layout->wr_off,
                  layout->wr_bytes, A10FEC_DMA_TMO_SEC);
    if (rc != 0) {
        dev->sw_errors++;
        return rc;
    }

    const uint32_t cycles = bar2_rd32(dev, A10FEC_CSR_LAST_CYCLES);
    dev->sw_batches++;
    dev->sw_total_hw_cycles += cycles;

    const struct a10fec_comp_v1 *comps = (const struct a10fec_comp_v1 *)(rx + layout->comp_off);
    int batch_rc = 0;
    for (uint32_t i = 0u; i < count; i++) {
        const struct a10fec_comp_v1 *c = &comps[i];
        if (results) {
            a10fec_parse_pusch_rx_fe_comp(c, params[i].mode_flag, cycles, &results[i]);
        }
        if (c->magic != A10FEC_DESC_MAGIC || c->version != A10FEC_PROTO_VER ||
            c->cookie != (cookie_base + i)) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = -EPROTO;
            }
            continue;
        }
        if (c->status != A10FEC_COMP_OK) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = (c->status == A10FEC_COMP_UNSUPPORTED) ? -ENOTSUP : -EPROTO;
            }
            continue;
        }
        if (c->output_length > params[i].dst_cap) {
            dev->sw_errors++;
            if (batch_rc == 0) {
                batch_rc = -EIO;
            }
            continue;
        }
        if (c->output_length > 0u) {
            memcpy(params[i].dst, rx + dst_offs[i], c->output_length);
        }
        dev->sw_dec_ops++;
    }

    if (batch_rc == 0 && (st & A10FEC_STATUS_ERR)) {
        dev->sw_errors++;
        batch_rc = -EIO;
    }
    return batch_rc;
}

int a10fec_pusch_rx_fe_batch(a10fec_dev_t *dev,
                             const a10fec_pusch_rx_fe_params_t *params,
                             a10fec_pusch_rx_fe_result_t *results,
                             uint32_t count) {
    if (!dev || !params || count == 0u) {
        return -EINVAL;
    }

    a10fec_batch_item_size_t stack_items[64];
    uint32_t stack_src_offs[64];
    uint32_t stack_dst_offs[64];

    a10fec_batch_item_size_t *items    = stack_items;
    uint32_t                 *src_offs = stack_src_offs;
    uint32_t                 *dst_offs = stack_dst_offs;
    if (count > 64u) {
        items    = (a10fec_batch_item_size_t *)malloc(count * sizeof(*items));
        src_offs = (uint32_t *)malloc(count * sizeof(*src_offs));
        dst_offs = (uint32_t *)malloc(count * sizeof(*dst_offs));
        if (!items || !src_offs || !dst_offs) {
            free(items);
            free(src_offs);
            free(dst_offs);
            return -ENOMEM;
        }
    }

    int rc = 0;
    for (uint32_t i = 0u; i < count; i++) {
        if (!params[i].src || !params[i].dst) {
            rc = -EINVAL;
            break;
        }
        if (params[i].mode_flag == A10FEC_FLAG_UL_BYPASS_EQ) {
            if (!dev->caps.has_phase5a) {
                rc = -ENOTSUP;
                break;
            }
        } else if (params[i].mode_flag == A10FEC_FLAG_UL_DO_EQ ||
                   params[i].mode_flag == A10FEC_FLAG_UL_DO_DMRS_CE) {
            if (!dev->caps.has_phase5b) {
                rc = -ENOTSUP;
                break;
            }
        } else {
            rc = -EINVAL;
            break;
        }
        struct a10fec_desc_v1 tmp;
        rc = a10fec_fill_pusch_rx_fe_desc(&tmp, &params[i], 1ull, A10FEC_ADDR_ALIGN, A10FEC_ADDR_ALIGN);
        if (rc != 0) {
            break;
        }
        items[i].src_bytes = tmp.src_length;
        items[i].dst_bytes = tmp.dst_length;
    }

    if (rc == 0) {
        pthread_mutex_lock(&dev->lock);
        uint32_t idx = 0u;
        while (idx < count && rc == 0) {
            uint32_t chunk = 0u;
            a10fec_batch_layout_t layout;
            rc = a10fec_next_batch_chunk(&items[idx], count - idx,
                                         dev->caps.staging_bytes, dev->caps.max_batch,
                                         &chunk, &layout, src_offs, dst_offs);
            if (rc != 0) {
                break;
            }
            rc = pusch_rx_fe_subbatch_locked(dev, &params[idx],
                                             results ? &results[idx] : NULL,
                                             chunk, &layout, src_offs, dst_offs);
            idx += chunk;
        }
        pthread_mutex_unlock(&dev->lock);
    }

    if (count > 64u) {
        free(items);
        free(src_offs);
        free(dst_offs);
    }
    return rc;
}
