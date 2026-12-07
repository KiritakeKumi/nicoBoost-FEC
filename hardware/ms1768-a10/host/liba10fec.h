// SPDX-License-Identifier: GPL-3.0-only
// Copyright (c) 2026 nicoBoost-FEC Contributors
// MS1768 Arria 10 PCIe#1 DMA-First Batched FEC Accelerator User-Space Library
//
// Targets Qualcomm SC8280XP host (Linux, port 0002 / 1c20000.pcie) with
// Arria 10 Avalon-MM DMA (internal descriptor controller, 48-bit TXS),
// 3GPP TS 38.212 Full NR LDPC Encode + 4x Parallel Decode workers (BG1 + BG2, Z=2..384),
// and dual-channel 4 GiB DDR4-2133 HARQ IR soft-combining (131,072 x 32 KiB slots).
//
// Enforces all Qualcomm SC8280XP platform safety invariants:
//   1. Refuses to open if /sys/bus/pci/devices/<BDF>/iommu_group exists.
//   2. Explicitly enables PCI COMMAND |= 0x0006 (Mem+ BusMaster+) and verifies it sticks.
//   3. Allocates a locked 2 MiB MAP_HUGETLB buffer, checks physical contiguity via
//      /proc/self/pagemap, and verifies physical address + 2 MiB <= 48-bit TXS.
//   4. Pre-populates all 128 RD/WR DMA descriptor entries with safe scratch addresses
//      on open and drains both rings cleanly back to index 0 on close / atexit / signal.

#ifndef LIBA10FEC_H
#define LIBA10FEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// -----------------------------------------------------------------------------
// PCIe DMA & Hugepage Constants (matching verified MS1768 Arria 10 pcie_sys_a)
// -----------------------------------------------------------------------------
#define A10FEC_DEFAULT_BDF              "0002:01:00.0"

#define A10FEC_NDESC_TBL                128u
#define A10FEC_HP_BYTES                 (2u << 20)
#define A10FEC_RD_TBL_OFF               0x00000u
#define A10FEC_WR_TBL_OFF               0x02000u
#define A10FEC_SCRATCH_OFF              0x04000u
#define A10FEC_RD_STAGE_OFF             0x10000u
#define A10FEC_WR_STAGE_OFF             0x50000u
#define A10FEC_MAX_STAGING_BYTES        (256u << 10)
#define A10FEC_ADDR_ALIGN               64u
#define A10FEC_DMA_ALIGN                32u
#define A10FEC_DEC_MAX_E                65536u
#define A10FEC_HARQ_NUM_SLOTS           131072u

// BAR0: Arria 10 HIP internal DMA descriptor controllers
#define A10FEC_DMA_RD_CTL               0x000u
#define A10FEC_DMA_WR_CTL               0x100u
#define A10FEC_EP_RD_DTS_ADDR           0x01000000u
#define A10FEC_EP_WR_DTS_ADDR           0x01002000u

// BAR2: SysID / PIO / FEC Engine CSRs (0x100..0x14C)
#define A10FEC_BAR2_SYSID_OFF           0x000u
#define A10FEC_BAR2_LED_OFF             0x010u
#define A10FEC_BAR2_STAT_OFF            0x020u
#define A10FEC_BAR2_FEC_BASE            0x100u

#define A10FEC_CSR_MAGIC                (A10FEC_BAR2_FEC_BASE + 0x00u)
#define A10FEC_CSR_CAPABILITIES         (A10FEC_BAR2_FEC_BASE + 0x04u)
#define A10FEC_CSR_CTRL                 (A10FEC_BAR2_FEC_BASE + 0x08u)
#define A10FEC_CSR_STATUS               (A10FEC_BAR2_FEC_BASE + 0x0Cu)
#define A10FEC_CSR_DESC_BASE_OFF        (A10FEC_BAR2_FEC_BASE + 0x10u)
#define A10FEC_CSR_COMP_BASE_OFF        (A10FEC_BAR2_FEC_BASE + 0x14u)
#define A10FEC_CSR_BATCH_COUNT          (A10FEC_BAR2_FEC_BASE + 0x18u)
#define A10FEC_CSR_COMPLETED_CNT        (A10FEC_BAR2_FEC_BASE + 0x1Cu)
#define A10FEC_CSR_TOTAL_OPS_LO         (A10FEC_BAR2_FEC_BASE + 0x20u)
#define A10FEC_CSR_TOTAL_OPS_HI         (A10FEC_BAR2_FEC_BASE + 0x24u)
#define A10FEC_CSR_LAST_CYCLES          (A10FEC_BAR2_FEC_BASE + 0x28u)
#define A10FEC_CSR_ERR_CODE             (A10FEC_BAR2_FEC_BASE + 0x2Cu)
#define A10FEC_CSR_INVALID_CNT          (A10FEC_BAR2_FEC_BASE + 0x30u)
#define A10FEC_CSR_ABI_VER              (A10FEC_BAR2_FEC_BASE + 0x34u)
#define A10FEC_CSR_STAGING_BYTES        (A10FEC_BAR2_FEC_BASE + 0x38u)
#define A10FEC_CSR_HARQ_STATUS          (A10FEC_BAR2_FEC_BASE + 0x3Cu)
#define A10FEC_CSR_HARQ_FAST_PATH_HITS  (A10FEC_BAR2_FEC_BASE + 0x40u)
#define A10FEC_CSR_HARQ_CH0_BEATS       (A10FEC_BAR2_FEC_BASE + 0x44u)
#define A10FEC_CSR_HARQ_CH1_BEATS       (A10FEC_BAR2_FEC_BASE + 0x48u)
#define A10FEC_CSR_HARQ_ISOLATION_CLEARS (A10FEC_BAR2_FEC_BASE + 0x4Cu)

#define A10FEC_ENGINE_MAGIC             0x41313046u // "A10F"
#define A10FEC_CAP_LOOPBACK_BIT         (1u << 4)
#define A10FEC_CAP_EXT_ENC_BIT          (1u << 5)
#define A10FEC_CAP_EXT_DEC_BIT          (1u << 6)
#define A10FEC_CAP_BATCH_BIT            (1u << 7)
#define A10FEC_CAP_PHASE5A_BIT          (1u << 8)
#define A10FEC_CAP_PHASE5B_BIT          (1u << 9)

#define A10FEC_CTRL_START_BATCH         (1u << 0)
#define A10FEC_CTRL_SOFT_RESET          (1u << 1)
#define A10FEC_CTRL_LOOPBACK_MODE       (1u << 2)
#define A10FEC_CTRL_HARQ_SCRUB          (1u << 3)

#define A10FEC_STATUS_BUSY              (1u << 0)
#define A10FEC_STATUS_DONE              (1u << 1)
#define A10FEC_STATUS_ERR               (1u << 2)

// HARQ_DDR4_STATUS (BAR2 0x13C) bit definitions (matches fec_avmm_engine.sv)
#define A10FEC_HARQ_TOP_CAL_OK          (1u << 0)
#define A10FEC_HARQ_TOP_CAL_FAIL        (1u << 1)
#define A10FEC_HARQ_BOT_CAL_OK          (1u << 2)
#define A10FEC_HARQ_BOT_CAL_FAIL        (1u << 3)
#define A10FEC_HARQ_SCRUB_DONE          (1u << 4)
#define A10FEC_HARQ_CAP_BIT             (1u << 5)
#define A10FEC_HARQ_TOP_ECC_IRQ         (1u << 6)
#define A10FEC_HARQ_BOT_ECC_IRQ         (1u << 7)

// -----------------------------------------------------------------------------
// FEC Device ABI v1 Wire Format (exact match to docs/fec-device-abi.md & rtl/fec_protocol.svh)
// -----------------------------------------------------------------------------
#define A10FEC_DESC_BYTES               128u
#define A10FEC_COMP_BYTES               64u
#define A10FEC_DESC_MAGIC               0x56463950u
#define A10FEC_PROTO_VER                1u
#define A10FEC_MAX_BUFFER_BYTES         (16u * 1024u * 1024u)

#define A10FEC_OP_LDPC_ENCODE           1u
#define A10FEC_OP_LDPC_DECODE           2u
#define A10FEC_OP_PDSCH_PRECODE         3u
#define A10FEC_OP_PUSCH_RX_FE           4u

#define A10FEC_CB_MODE_TB               0u
#define A10FEC_CB_MODE_CB               1u

#define A10FEC_CRC_NONE                 0u
#define A10FEC_CRC_ATTACH_24B           1u
#define A10FEC_CRC_CHECK_24B            2u
#define A10FEC_CRC_DROP_24B             4u

#define A10FEC_FLAG_HARQ_COMBINE_IN     0x01u
#define A10FEC_FLAG_HARQ_CONTEXT_CLEAR  0x02u
#define A10FEC_FLAG_DL_SCRAM_MOD        0x04u
#define A10FEC_FLAG_UL_BYPASS_EQ        0x08u
#define A10FEC_FLAG_UL_DO_EQ            0x10u
#define A10FEC_FLAG_UL_DO_DMRS_CE       0x20u
#define A10FEC_DESC_FLAG_HARQ_COMBINE_IN A10FEC_FLAG_HARQ_COMBINE_IN
#define A10FEC_DESC_FLAG_HARQ_CLEAR     A10FEC_FLAG_HARQ_CONTEXT_CLEAR

// Phase 5 (ABI v1.1 backward-compatible extension byte offsets in a10fec_desc_v1)
#define A10FEC_DESC_EXT_SCRAM_CINIT_OFF 80u
#define A10FEC_DESC_EXT_SCRAM_OFF_OFF   84u
#define A10FEC_DESC_EXT_SCALE_FP32_OFF  88u
#define A10FEC_DESC_EXT_NVAR0_OFF       96u
#define A10FEC_DESC_EXT_PRECODE_W_OFF   80u

// Phase 5 Completion telemetry byte offsets (inside a10fec_comp_v1 when status == OK on OP=4)
#define A10FEC_COMP_TEL_SINR_SUM_OFF    28u // fp32 sinr_nvar_sum (UL_BYPASS_EQ / UL_DO_EQ)
#define A10FEC_COMP_TEL_SINR_CNT_OFF    32u // uint32 sinr_valid_cnt (UL_BYPASS_EQ / UL_DO_EQ)
#define A10FEC_COMP_TEL_DMRS_NVAR_OFF   28u // 4 x fp32 est_noise_var[0..3] (UL_DO_DMRS_CE)

#define A10FEC_PHASE5_MAX_RE            32768u
#define A10FEC_PHASE5_MAX_PRB           275u

#define A10FEC_COMP_OK                  0u
#define A10FEC_COMP_INVALID             1u
#define A10FEC_COMP_UNSUPPORTED         2u
#define A10FEC_COMP_TIMEOUT             3u
#define A10FEC_COMP_CANCELLED           4u
#define A10FEC_COMP_RESET               5u
#define A10FEC_COMP_DECODE_FAILED       6u

#if defined(__GNUC__) || defined(__clang__)
#define A10FEC_PACKED __attribute__((packed))
#else
#define A10FEC_PACKED
#endif

struct A10FEC_PACKED a10fec_desc_v1 {
    uint32_t magic;             //   0: 0x56463950
    uint16_t version;           //   4: 1
    uint8_t  op_type;           //   6: 1=ENCODE, 2=DECODE
    uint8_t  flags;             //   7: bit0=HARQ_COMBINE_IN, bit1=HARQ_CLEAR
    uint64_t cookie;            //   8
    uint64_t src_addr;          //  16: 64-byte aligned staging RAM offset
    uint64_t dst_addr;          //  24: 64-byte aligned staging RAM offset
    uint32_t src_length;        //  32: bytes (for decode: exact E int8 LLRs)
    uint32_t dst_length;        //  36: bytes (for decode DROP_24B: (K'-24+7)/8)
    uint8_t  bg;                //  40: 1 or 2
    uint16_t z;                 //  41: lifting size (2..384)
    uint8_t  rv;                //  43: 0..3
    uint32_t e;                 //  44: rate-matched bits E (>0)
    uint32_t ncb;               //  48: circular buffer bits Ncb
    uint16_t n_filler;          //  52: filler bits
    uint8_t  q_m;               //  54: modulation order (1,2,4,6,8)
    uint8_t  reserved_mode;     //  55: must be 0
    uint8_t  cb_mode;           //  56: 0=TB, 1=CB
    uint16_t cb_index;          //  57
    uint8_t  crc_request;       //  59: 0=NONE, 1=ATTACH_24B, 2=CHECK_24B, 4=DROP_24B
    uint16_t iteration_limit;   //  60
    uint8_t  early_stop;        //  62: 0 or 1
    uint8_t  reserved_early;    //  63: must be 0
    uint64_t absolute_cb_id;    //  64: [16:0] HARQ slot ID (bit 0 stripes TOP ch0 / BOT ch1)
    uint64_t harq_id;           //  72: [7:0] HARQ owner/generation tag
    uint8_t  reserved_tail[48]; //  80..127: must be 0
};

struct A10FEC_PACKED a10fec_comp_v1 {
    uint32_t magic;             //   0
    uint16_t version;           //   4
    uint8_t  status;            //   6
    uint8_t  reserved;          //   7: must be 0
    uint64_t cookie;            //   8
    uint32_t output_length;     //  16: bytes
    uint8_t  crc_result;        //  20: 0=NONE, 1=CRC24B pass, 2=CRC24B fail
    uint16_t actual_iterations; //  21
    uint16_t error_code;        //  23
    char     error_message[32]; //  25..56
    uint8_t  reserved_tail[7];  //  57..63: must be 0
};

#ifdef __cplusplus
static_assert(sizeof(struct a10fec_desc_v1) == A10FEC_DESC_BYTES, "a10fec_desc_v1 must be 128 bytes");
static_assert(sizeof(struct a10fec_comp_v1) == A10FEC_COMP_BYTES, "a10fec_comp_v1 must be 64 bytes");
#else
_Static_assert(sizeof(struct a10fec_desc_v1) == A10FEC_DESC_BYTES, "a10fec_desc_v1 must be 128 bytes");
_Static_assert(sizeof(struct a10fec_comp_v1) == A10FEC_COMP_BYTES, "a10fec_comp_v1 must be 64 bytes");
#endif

// -----------------------------------------------------------------------------
// Opaque Handle & Public Structures
// -----------------------------------------------------------------------------
typedef struct a10fec_dev a10fec_dev_t;

typedef struct a10fec_caps {
    uint32_t sysid;
    uint32_t pcie_stat;
    uint32_t magic;
    uint32_t abi_ver;
    uint32_t raw_caps;
    uint32_t staging_bytes;
    uint32_t max_batch;
    bool     has_loopback;
    bool     has_ext_enc;
    bool     has_ext_dec;
    bool     has_batch;
    bool     has_harq;
    bool     has_phase5a;
    bool     has_phase5b;
    uint8_t  num_dec_cores;
    bool     top_cal_ok;
    bool     bot_cal_ok;
} a10fec_caps_t;

typedef struct a10fec_harq_status {
    uint32_t raw_status;
    bool     has_harq;
    uint8_t  num_dec_cores;
    bool     top_cal_ok;
    bool     top_cal_fail;
    bool     bot_cal_ok;
    bool     bot_cal_fail;
    bool     scrub_done;
    bool     top_ecc_irq;
    bool     bot_ecc_irq;
    uint16_t combine_hits;
    uint32_t fast_path_hits;
    uint16_t ch0_rd_beats;
    uint16_t ch0_wr_beats;
    uint16_t ch1_rd_beats;
    uint16_t ch1_wr_beats;
    uint32_t isolation_clears;
} a10fec_harq_status_t;

typedef struct a10fec_stats {
    uint64_t hw_total_ops;
    uint32_t last_hw_cycles;
    uint32_t hw_invalid_cnt;
    uint32_t hw_err_code;
    uint32_t pcie_stat;
    uint32_t staging_bytes;
    uint64_t sw_enc_ops;
    uint64_t sw_dec_ops;
    uint64_t sw_batches;
    uint64_t sw_errors;
    uint64_t sw_total_hw_cycles;
} a10fec_stats_t;

typedef struct a10fec_encode_params {
    uint8_t        bg;           // 1 or 2
    uint16_t       z;            // All 51 TS 38.212 lifting sizes (2..384)
    uint8_t        rv;           // 0..3
    uint8_t        q_m;          // 1, 2, 4, 6, 8 (2,4,6,8 required when dl_scram_mod == true)
    uint16_t       n_filler;     // Filler bits in [0, K]
    uint32_t       e_bits;       // Output bits E (0 => raw RM bypass: n_short * Z)
    uint32_t       ncb;          // Circular buffer bits (0 => n_short * Z)
    uint8_t        crc_request;  // A10FEC_CRC_NONE or A10FEC_CRC_ATTACH_24B
    uint16_t       cb_index;     // Codeblock index metadata
    const uint8_t *src;          // Input MSB-first packed bytes
    uint32_t       src_len;      // Input byte length (must match ABI v1 expected length)
    uint8_t       *dst;          // Output packed bits OR ci8_t symbols when dl_scram_mod == true
    uint32_t       dst_cap;      // Output buffer capacity (>= (e+7)/8, or >= 2*(e/q_m) for dl_scram_mod)
    bool           dl_scram_mod; // Phase 5A: fuse TS 38.211 Gold scrambler + QAM ci8_t modulator
    uint32_t       scram_c_init; // Phase 5A: 31-bit Gold PRG seed (valid when dl_scram_mod == true)
    uint32_t       scram_offset; // Phase 5A: 21-bit Gold PRG bit offset (valid when dl_scram_mod == true)
} a10fec_encode_params_t;

typedef struct a10fec_encode_result {
    uint8_t  status;            // A10FEC_COMP_*
    uint16_t error_code;
    uint32_t output_length;     // Bytes written to dst
    uint32_t hw_cycles;         // Batch 250 MHz HW cycles
    char     error_message[33]; // NUL-terminated ASCII message
} a10fec_encode_result_t;

typedef struct a10fec_decode_params {
    uint8_t       bg;              // 1 or 2
    uint16_t      z;               // All 51 TS 38.212 lifting sizes (2..384)
    uint8_t       rv;              // 0..3
    uint8_t       q_m;             // 1, 2, 4, 6, 8
    uint16_t      n_filler;        // Filler bits
    uint32_t      e_bits;          // Number of channel int8 LLRs (= src_length in bytes, <= 65536)
    uint32_t      ncb;             // Circular buffer bits (0 => n_short * Z)
    uint8_t       crc_request;     // A10FEC_CRC_NONE, CHECK_24B, or DROP_24B
    uint16_t      iteration_limit; // Max layered NMS iterations (0..63)
    uint8_t       early_stop;      // 1 = stop on zero syndrome (+ CRC pass if enabled)
    uint8_t       flags;           // A10FEC_FLAG_HARQ_*
    uint16_t      cb_index;
    uint64_t      absolute_cb_id;  // [16:0] DDR4 HARQ slot index (bit 0 stripes TOP/BOT)
    uint64_t      harq_id;         // [7:0] HARQ owner/generation tag
    const int8_t *llrs;            // Signed int8 LLRs (+ = bit 0, - = bit 1), length e_bits
    uint8_t      *dst;             // Output MSB-first packed hard bits
    uint32_t      dst_cap;         // Output buffer capacity in bytes
} a10fec_decode_params_t;

typedef struct a10fec_decode_result {
    uint8_t  status;            // A10FEC_COMP_OK or A10FEC_COMP_DECODE_FAILED, etc.
    bool     converged;         // true iff status == A10FEC_COMP_OK
    uint8_t  crc_result;        // 0=NONE, 1=CRC24B passed, 2=CRC24B failed
    uint16_t actual_iters;      // Actual iterations executed
    uint16_t error_code;
    uint32_t output_length;     // Bytes written to dst (0 if !converged)
    uint32_t hw_cycles;         // Batch 250 MHz HW cycles
    char     error_message[33]; // NUL-terminated ASCII message
} a10fec_decode_result_t;

// -----------------------------------------------------------------------------
// Phase 5 (5A + 5B) Upper-PHY Types: Complex BF16, PDSCH Precoder, PUSCH Rx FE
// -----------------------------------------------------------------------------
typedef struct A10FEC_PACKED a10fec_cbf16 {
    uint16_t re; // IEEE-754 bfloat16 real part (little-endian [15:0])
    uint16_t im; // IEEE-754 bfloat16 imag part (little-endian [31:16])
} a10fec_cbf16_t;

// Standalone UL_BYPASS_EQ input record (8 bytes/RE, 4 REs per 256-bit beat)
typedef struct A10FEC_PACKED a10fec_eq_sym {
    uint16_t re_bf16;
    uint16_t im_bf16;
    float    noise_var;
} a10fec_eq_sym_t;

#ifdef __cplusplus
static_assert(sizeof(a10fec_cbf16_t) == 4u, "a10fec_cbf16_t must be 4 bytes");
static_assert(sizeof(a10fec_eq_sym_t) == 8u, "a10fec_eq_sym_t must be 8 bytes");
#else
_Static_assert(sizeof(a10fec_cbf16_t) == 4u, "a10fec_cbf16_t must be 4 bytes");
_Static_assert(sizeof(a10fec_eq_sym_t) == 8u, "a10fec_eq_sym_t must be 8 bytes");
#endif

// OP_PDSCH_PRECODE (OP=3): 1-2 layers x 1-4 ports, ci8_t -> cbf16_t
typedef struct a10fec_precode_params {
    uint8_t         nof_layers;    // 1 or 2
    uint8_t         nof_ports;     // 1, 2, or 4
    uint32_t        nof_re;        // Number of REs per layer (> 0, <= A10FEC_PHASE5_MAX_RE)
    a10fec_cbf16_t  weights[4][2]; // W[port][layer] pre-scaled complex BF16 weights
    const int8_t   *src_ci8;       // Input layer-interleaved ci8_t: 2 * nof_re * nof_layers bytes
    a10fec_cbf16_t *dst_cbf16;     // Output port-planar cbf16_t: dst[p * nof_re + re]
    uint32_t        dst_cap_bytes; // Output buffer capacity in bytes (>= nof_ports * nof_re * 4)
} a10fec_precode_params_t;

typedef struct a10fec_precode_result {
    uint8_t  status;
    uint16_t error_code;
    uint32_t output_length;
    uint32_t hw_cycles;
    char     error_message[33];
} a10fec_precode_result_t;

// OP_PUSCH_RX_FE (OP=4):
//   - A10FEC_FLAG_UL_BYPASS_EQ (0x08):
//       src = nof_re x a10fec_eq_sym_t (8 * nof_re bytes)
//       dst = nof_re * q_m signed int8 LLRs
//   - A10FEC_FLAG_UL_DO_EQ (0x10):
//       src = port-planar Y[p][re] (P * nof_re * 4 B), followed by
//             H[p][l][re] at byte offset (P + p * L + l) * nof_re * 4
//             (matches nr_dmrs_ch_est output order directly; total src_bytes = (1 + L) * P * nof_re * 4)
//       dst = nof_re * L * q_m signed int8 LLRs (layer-interleaved per RE)
//   - A10FEC_FLAG_UL_DO_DMRS_CE (0x20):
//       nof_re field holds nof_prb (1..275), n_pil = 6*nof_prb, n_sc = 12*nof_prb
//       src = port-planar Y_pilot[p][m] (P * 6 * nof_prb * 4 B)
//       dst = port-layer-planar H_est[p][l][sc] (P * L * 12 * nof_prb * 4 B)
typedef struct a10fec_pusch_rx_fe_params {
    uint8_t     mode_flag;       // Exactly one of UL_BYPASS_EQ, UL_DO_EQ, UL_DO_DMRS_CE
    uint8_t     nof_layers;      // 1 or 2 (ignored/1 for UL_BYPASS_EQ)
    uint8_t     nof_ports;       // 1, 2, or 4 (for UL_DO_EQ/DMRS_CE; 2 or 4 when 2L EQ)
    uint8_t     dmrs_cfg;        // DMRS config byte (0 = Type 1 CDM group 0)
    uint32_t    nof_re;          // Number of data REs (or nof_prb for UL_DO_DMRS_CE)
    uint8_t     q_m;             // 2, 4, 6, 8 (required for UL_BYPASS_EQ / UL_DO_EQ)
    uint8_t     scram_en;        // 0 or 1 (for UL_BYPASS_EQ / UL_DO_EQ)
    uint32_t    scram_c_init;    // 31-bit Gold PRG seed (data descram or DMRS sequence)
    uint32_t    scram_offset;    // 21-bit Gold bit offset (or 12-bit pilot_offset for DMRS_CE)
    float       tx_scaling;      // Equalizer tx_scaling (typically 1.0f) or DMRS beta_scale
    float       noise_var[4];    // Per-port noise variance (UL_DO_EQ)
    const void *src;             // Mode-specific input buffer (contiguous)
    uint32_t    src_len;         // Input buffer size in bytes (must match mode formula)
    void       *dst;             // Mode-specific output buffer (int8_t* LLRs or a10fec_cbf16_t* H)
    uint32_t    dst_cap;         // Output buffer capacity in bytes
} a10fec_pusch_rx_fe_params_t;

typedef struct a10fec_pusch_rx_fe_result {
    uint8_t  status;
    uint16_t error_code;
    uint32_t output_length;
    uint32_t hw_cycles;
    float    sinr_nvar_sum;      // Valid for UL_BYPASS_EQ / UL_DO_EQ (completion bytes 28..31)
    uint32_t sinr_valid_cnt;     // Valid for UL_BYPASS_EQ / UL_DO_EQ (completion bytes 32..35)
    float    est_noise_var[4];   // Valid for UL_DO_DMRS_CE (completion bytes 28..43)
    char     error_message[33];
} a10fec_pusch_rx_fe_result_t;

// Staging RAM batch packing layout descriptor (also exposed for offline unit testing)
typedef struct a10fec_batch_item_size {
    uint32_t src_bytes;
    uint32_t dst_bytes;
} a10fec_batch_item_size_t;

typedef struct a10fec_batch_layout {
    uint32_t desc_off;   // Always 0
    uint32_t src_base;   // 64-byte aligned, right after descriptors
    uint32_t comp_off;   // 64-byte aligned, right after src buffers
    uint32_t dst_base;   // 64-byte aligned, right after completions
    uint32_t rd_bytes;   // Read DMA bytes (desc + src only, 32-byte aligned)
    uint32_t wr_off;     // Write DMA start offset (= comp_off)
    uint32_t wr_bytes;   // Write DMA bytes (comp + dst only, 32-byte aligned)
    uint32_t total_end;  // Total staging RAM footprint (<= staging_bytes)
} a10fec_batch_layout_t;

// -----------------------------------------------------------------------------
// Device Lifecycle & Thread-Safe Singleton Acquisition
// -----------------------------------------------------------------------------

// Opens an MS1768 Arria 10 FEC device by PCI BDF (e.g. "0002:01:00.0").
// Returns NULL on error with errno set.
a10fec_dev_t *a10fec_open(const char *bdf);

// Drains both DMA descriptor rings cleanly back to index 0 and closes the device.
void a10fec_close(a10fec_dev_t *dev);

// Thread-safe reference-counted singleton handle acquisition (ideal for multi-threaded
// OCUDU worker threads sharing one PCIe device). If bdf is NULL/empty, uses A10FEC_DEFAULT_BDF.
a10fec_dev_t *a10fec_acquire_default(const char *bdf);

// Releases a reference acquired via a10fec_acquire_default(); closes & drains when refcount hits 0.
void a10fec_release_default(a10fec_dev_t *dev);

// Queries cached capabilities discovered at open().
int a10fec_get_caps(const a10fec_dev_t *dev, a10fec_caps_t *caps_out);

// Queries live hardware CSR counters + software library telemetry.
int a10fec_get_stats(a10fec_dev_t *dev, a10fec_stats_t *stats_out);

// Queries live dual-channel DDR4-2133 HARQ status and telemetry CSRs (BAR2 0x13C..0x14C).
int a10fec_get_harq_status(a10fec_dev_t *dev, a10fec_harq_status_t *status_out);

// Triggers W1P hardware HARQ validity-bitmap scrub (FEC_CTRL[3], ~8.2 us) and waits for completion.
int a10fec_harq_scrub(a10fec_dev_t *dev);

// Issues a soft reset pulse to the FEC engine CSR (does not disturb DMA rings).
int a10fec_soft_reset(a10fec_dev_t *dev);

// -----------------------------------------------------------------------------
// Hardware Encode & Decode Operations (Single-CB Low-Latency & Batched)
// -----------------------------------------------------------------------------
// Return conventions:
//   0         : DMA + hardware engine transaction completed cleanly.
//               For decode, non-convergence (A10FEC_COMP_DECODE_FAILED) STILL returns 0
//               with res_out->converged == false, since non-convergence is a normal PHY outcome.
//   -EINVAL   : Invalid parameter or buffer capacity too small.
//   -ENOTSUP  : Device bitstream lacks required worker capability (ext_enc / ext_dec) or E > 65536.
//   -EPROTO   : Hardware reported INVALID/UNSUPPORTED/cookie mismatch in completion.
//   -ETIMEDOUT: DMA or FEC engine timed out.
//   -EIO      : Hardware engine status error or unexpected completion failure.

int a10fec_encode_cb(a10fec_dev_t *dev,
                     const a10fec_encode_params_t *params,
                     a10fec_encode_result_t *res_out);

int a10fec_encode_batch(a10fec_dev_t *dev,
                        const a10fec_encode_params_t *params,
                        uint32_t count,
                        a10fec_encode_result_t *res_out);

int a10fec_decode_cb(a10fec_dev_t *dev,
                     const a10fec_decode_params_t *params,
                     a10fec_decode_result_t *res_out);

int a10fec_decode_batch(a10fec_dev_t *dev,
                        const a10fec_decode_params_t *params,
                        uint32_t count,
                        a10fec_decode_result_t *res_out);

// -----------------------------------------------------------------------------
// Phase 5 (5A + 5B) Hardware Upper-PHY Operations
// -----------------------------------------------------------------------------
// Single precoding call (automatically splits large RE spans across staging RAM).
int a10fec_pdsch_precode(a10fec_dev_t *dev,
                         const a10fec_precode_params_t *params,
                         a10fec_precode_result_t *res_out);

// Batched precoding call (auto-chunks across staging RAM window).
int a10fec_pdsch_precode_batch(a10fec_dev_t *dev,
                               const a10fec_precode_params_t *params,
                               uint32_t count,
                               a10fec_precode_result_t *res_out);

// Batched PUSCH Rx Front-End (UL_BYPASS_EQ, UL_DO_EQ, UL_DO_DMRS_CE).
// Auto-chunks across staging_bytes if a large slot exceeds one staging RAM window.
int a10fec_pusch_rx_fe_batch(a10fec_dev_t *dev,
                             const a10fec_pusch_rx_fe_params_t *params,
                             a10fec_pusch_rx_fe_result_t *results,
                             uint32_t count);

// -----------------------------------------------------------------------------
// Pure Offline Helpers (ABI v1/v1.1 Validation, Packing, Layout, Chunking, HARQ CSRs, Bits)
// -----------------------------------------------------------------------------
bool     a10fec_is_valid_z(uint16_t z);
uint32_t a10fec_k_bits(uint8_t bg, uint16_t z);
uint32_t a10fec_n_short_bits(uint8_t bg, uint16_t z);

uint16_t a10fec_float_to_bf16(float v);
float    a10fec_bf16_to_float(uint16_t b);

void a10fec_parse_caps_flags(uint32_t raw_caps, uint32_t staging_bytes, a10fec_caps_t *out);

void a10fec_parse_harq_status(uint32_t raw_status,
                              uint32_t fast_path_hits,
                              uint32_t ch0_beats,
                              uint32_t ch1_beats,
                              uint32_t isolation_clears,
                              a10fec_harq_status_t *out);

int a10fec_fill_encode_desc(struct a10fec_desc_v1 *desc,
                            const a10fec_encode_params_t *p,
                            uint64_t cookie,
                            uint64_t src_off,
                            uint64_t dst_off);

int a10fec_fill_decode_desc(struct a10fec_desc_v1 *desc,
                            const a10fec_decode_params_t *p,
                            uint64_t cookie,
                            uint64_t src_off,
                            uint64_t dst_off);

int a10fec_fill_precode_desc(struct a10fec_desc_v1 *desc,
                             const a10fec_precode_params_t *p,
                             uint64_t cookie,
                             uint64_t src_off,
                             uint64_t dst_off);

int a10fec_fill_pusch_rx_fe_desc(struct a10fec_desc_v1 *desc,
                                 const a10fec_pusch_rx_fe_params_t *p,
                                 uint64_t cookie,
                                 uint64_t src_off,
                                 uint64_t dst_off);

void a10fec_parse_pusch_rx_fe_comp(const struct a10fec_comp_v1 *comp,
                                   uint8_t mode_flag,
                                   uint32_t hw_cycles,
                                   a10fec_pusch_rx_fe_result_t *out);

// Computes a tight [desc | src | comp | dst] staging RAM layout that minimizes
// both Read DMA (desc + src only) and Write DMA (comp + dst only).
// Returns 0 on success, -EINVAL on bad args, -ENOSPC if items exceed staging_bytes or max_batch.
int a10fec_plan_batch_layout(const a10fec_batch_item_size_t *items,
                             uint32_t count,
                             uint32_t staging_bytes,
                             uint32_t max_batch,
                             a10fec_batch_layout_t *layout_out,
                             uint32_t *src_offs_out,
                             uint32_t *dst_offs_out);

// Computes the maximal prefix chunk of items[0..remaining-1] that fits inside one
// staging RAM window (staging_bytes, max_batch). Writes chunk size to *chunk_out and
// populates layout_out / src_offs_out / dst_offs_out for that chunk.
// Returns 0 on success, -ENOSPC if even items[0] alone does not fit, -EINVAL on bad args.
int a10fec_next_batch_chunk(const a10fec_batch_item_size_t *items,
                            uint32_t remaining,
                            uint32_t staging_bytes,
                            uint32_t max_batch,
                            uint32_t *chunk_out,
                            a10fec_batch_layout_t *layout_out,
                            uint32_t *src_offs_out,
                            uint32_t *dst_offs_out);

// Pure memory-only DMA descriptor table helpers (used internally and by offline unit tests).
void     a10fec_init_desc_table_mem(uint8_t *tbl_base, uint64_t safe_src, uint64_t safe_dst);
uint32_t a10fec_prepare_drain_descs_mem(uint8_t *tbl_base, uint32_t next_id,
                                        uint64_t safe_src, uint64_t safe_dst);

// Fast MSB-first bit unpacking/packing helpers (matches 3GPP TS 38.212 & OCUDU bit_buffer).
void a10fec_unpack_msb_bits(uint8_t *out_bits, const uint8_t *packed_bytes,
                            uint32_t bit_offset, uint32_t nbits);
void a10fec_pack_msb_bits(uint8_t *packed_bytes, const uint8_t *in_bits, uint32_t nbits);

#ifdef __cplusplus
}
#endif

#endif // LIBA10FEC_H
