// SPDX-License-Identifier: GPL-3.0-only
// Copyright (c) 2026 nicoBoost-FEC Contributors
// MS1768 Arria 10 PCIe#1 DMA-First Batched FEC Accelerator Test & Benchmark
//
// Targets Qualcomm SC8280XP host (Linux, root, port 0002 / 1c20000.pcie) with
// Arria 10 Avalon-MM DMA (internal descriptor controller, user_txs_addr_width_hwtcl=48)
// and 3GPP TS 38.212 Full NR LDPC Encoder worker (BG1 + BG2, Z=2..384, 256-bit @ 250 MHz).
//
// Safety invariants enforced before any DMA:
//   1. Refuses to run if /sys/bus/pci/devices/<BDF>/iommu_group exists.
//   2. Explicitly enables PCI COMMAND |= 0x0006 (Mem+ BusMaster+) and verifies it sticks.
//   3. Allocates a locked 2 MiB hugepage, verifies physical contiguity via /proc/self/pagemap,
//      and asserts physical address + 2 MiB <= 48-bit TXS window.
//
// Build (on Linux host):
//   echo 4 > /proc/sys/vm/nr_hugepages
//   gcc -O2 -Wall -Wextra -Werror -o a10_fec_dma_test a10_fec_dma_test.c
//
// Run:
//   ./a10_fec_dma_test [--encode|--chain|--decode|--harq|--phase5|--loopback] [BDF] [batch_size] [iterations]
//   Defaults: --encode 0002:01:00.0 16 200 (or batch_size=4 for --decode/--harq, batch_size=12 for --phase5)
//     --encode   : runs 11-CB 3GPP TS 38.212 golden verification (7 raw + 4 full CRC24B+LDPC+RM+Interleave)
//                  + multi-CB BG1 Z=384 raw LDPC encode benchmark (RM bypass, up to 24 CBs/batch).
//     --chain    : runs 11-CB 3GPP TS 38.212 golden verification + multi-CB BG1 Z=384 full-chain
//                  benchmark (CRC-24B + LDPC + RateMatch + 64QAM q_m=6 bit interleaving).
//     --decode   : runs 5-CB AWGN 3GPP TS 38.212 decode golden verification (8/10/8 NMS 0.75,
//                  CRC-24B CHECK/DROP + low-SNR DECODE_FAILED) + BG1 Z=384 R=0.67 decode benchmark
//                  (works with batch=1, batch=4, or batch=8 to measure 4x parallel hardware speedup).
//     --harq     : runs full dual-channel DDR4-2133 HARQ IR verification (RV0 fail->DDR4 write,
//                  RV2 DDR4 read+combine->bit-exact PASS on BOTH TOP ch0 even cb_id & BOT ch1 odd cb_id
//                  for BG1 Z=64 and full 25,344B BG1 Z=384, plus same-batch hazard, CLEAR & SCRUB).
//     --phase5   : runs Phase 5A + 5B bit-exact golden self-test (OP=1+DL_SCRAM_MOD QPSK/16/64/256QAM,
//                  OP=3 PDSCH_PRECODE 2x2, OP=4 UL_BYPASS_EQ, OP=4 UL_DO_EQ 1x2 MRC & 2x2 LMMSE,
//                  OP=4 UL_DO_DMRS_CE 2L Type 1) + batched 2x2 LMMSE 64QAM PUSCH Rx FE benchmark.
//     --loopback : runs mixed loopback/ABI test + loopback throughput benchmark.

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "a10_fec_golden.h"

// -----------------------------------------------------------------------------
// PCIe DMA & Hugepage Constants (matching verified M1 pcie_sys_a)
// -----------------------------------------------------------------------------
#define NDESC_TBL        128u
#define HP_BYTES         (2u << 20)
#define RD_TBL_OFF       0x00000u
#define WR_TBL_OFF       0x02000u
#define RD_STAGE_OFF     0x10000u   // Up to 128 KiB host staging image -> FPGA
#define WR_STAGE_OFF     0x50000u   // Up to 128 KiB FPGA staging image -> host (+4 KiB guard)
#define GUARD_BYTES      4096u

// BAR0: Arria 10 HIP internal DMA controllers
#define DMA_RD_CTL       0x000u
#define DMA_WR_CTL       0x100u
#define EP_RD_DTS_ADDR   0x01000000u
#define EP_WR_DTS_ADDR   0x01002000u

// BAR2: SysID / PIO / FEC Engine CSRs
#define BAR2_SYSID_OFF          0x000u
#define BAR2_LED_OFF            0x010u
#define BAR2_STAT_OFF           0x020u
#define BAR2_FEC_BASE           0x100u

#define FEC_CSR_MAGIC           (BAR2_FEC_BASE + 0x00u)
#define FEC_CSR_CAPABILITIES    (BAR2_FEC_BASE + 0x04u)
#define FEC_CSR_CTRL            (BAR2_FEC_BASE + 0x08u)
#define FEC_CSR_STATUS          (BAR2_FEC_BASE + 0x0Cu)
#define FEC_CSR_DESC_BASE_OFF   (BAR2_FEC_BASE + 0x10u)
#define FEC_CSR_COMP_BASE_OFF   (BAR2_FEC_BASE + 0x14u)
#define FEC_CSR_BATCH_COUNT     (BAR2_FEC_BASE + 0x18u)
#define FEC_CSR_COMPLETED_CNT   (BAR2_FEC_BASE + 0x1Cu)
#define FEC_CSR_TOTAL_OPS_LO    (BAR2_FEC_BASE + 0x20u)
#define FEC_CSR_TOTAL_OPS_HI    (BAR2_FEC_BASE + 0x24u)
#define FEC_CSR_LAST_CYCLES     (BAR2_FEC_BASE + 0x28u)
#define FEC_CSR_ERR_CODE        (BAR2_FEC_BASE + 0x2Cu)
#define FEC_CSR_INVALID_CNT     (BAR2_FEC_BASE + 0x30u)
#define FEC_CSR_ABI_VER         (BAR2_FEC_BASE + 0x34u)
#define FEC_CSR_STAGING_BYTES   (BAR2_FEC_BASE + 0x38u)
#define FEC_CSR_HARQ_STATUS     (BAR2_FEC_BASE + 0x3Cu)
#define FEC_CSR_HARQ_FAST_HITS  (BAR2_FEC_BASE + 0x40u)
#define FEC_CSR_HARQ_CH0_BEATS  (BAR2_FEC_BASE + 0x44u)
#define FEC_CSR_HARQ_CH1_BEATS  (BAR2_FEC_BASE + 0x48u)
#define FEC_CSR_HARQ_ISO_CLRS   (BAR2_FEC_BASE + 0x4Cu)

#define FEC_ENGINE_MAGIC        0x41313046u // "A10F"
#define FEC_CAP_EXT_ENC_BIT     (1u << 5)
#define FEC_CAP_EXT_DEC_BIT     (1u << 6)
#define FEC_CAP_PHASE5A_BIT     (1u << 8)
#define FEC_CAP_PHASE5B_BIT     (1u << 9)
#define FEC_CTRL_START_BATCH    (1u << 0)
#define FEC_CTRL_SOFT_RESET     (1u << 1)
#define FEC_CTRL_LOOPBACK_MODE  (1u << 2)
#define FEC_CTRL_HARQ_SCRUB     (1u << 3)

#define FEC_HARQ_TOP_CAL_OK     (1u << 0)
#define FEC_HARQ_TOP_CAL_FAIL   (1u << 1)
#define FEC_HARQ_BOT_CAL_OK     (1u << 2)
#define FEC_HARQ_BOT_CAL_FAIL   (1u << 3)
#define FEC_HARQ_SCRUB_DONE     (1u << 4)
#define FEC_HARQ_CAP_BIT        (1u << 5)
#define FEC_HARQ_TOP_ECC_IRQ    (1u << 6)
#define FEC_HARQ_BOT_ECC_IRQ    (1u << 7)

#define FEC_FLAG_HARQ_COMBINE_IN    0x01u
#define FEC_FLAG_HARQ_CONTEXT_CLEAR 0x02u
#define FEC_FLAG_DL_SCRAM_MOD       0x04u
#define FEC_FLAG_UL_BYPASS_EQ       0x08u
#define FEC_FLAG_UL_DO_EQ           0x10u
#define FEC_FLAG_UL_DO_DMRS_CE      0x20u

#define FEC_OP_PDSCH_PRECODE        3u
#define FEC_OP_PUSCH_RX_FE          4u

#define FEC_STATUS_BUSY         (1u << 0)
#define FEC_STATUS_DONE         (1u << 1)
#define FEC_STATUS_ERR          (1u << 2)

// -----------------------------------------------------------------------------
// FEC Device ABI v1 Wire Format (exact match to docs/fec-device-abi.md & rtl/fec_protocol.svh)
// -----------------------------------------------------------------------------
#define FEC_DESC_BYTES          128u
#define FEC_COMP_BYTES          64u
#define FEC_DESC_MAGIC          0x56463950u
#define FEC_PROTO_VER           1u

#define FEC_OP_LDPC_ENCODE      1u
#define FEC_OP_LDPC_DECODE      2u
#define FEC_CB_MODE_TB          0u
#define FEC_CB_MODE_CB          1u
#define FEC_CRC_NONE            0u
#define FEC_CRC_ATTACH_24B      1u
#define FEC_CRC_CHECK_24B       2u
#define FEC_CRC_DROP_24B        4u

#define FEC_COMP_OK             0u
#define FEC_COMP_INVALID        1u
#define FEC_COMP_UNSUPPORTED    2u
#define FEC_COMP_DECODE_FAILED  6u

#if defined(__GNUC__) || defined(__clang__)
#define PACKED __attribute__((packed))
#else
#define PACKED
#endif

struct PACKED fec_desc_v1 {
    uint32_t magic;            //  0
    uint16_t version;          //  4
    uint8_t  op_type;          //  6
    uint8_t  flags;            //  7
    uint64_t cookie;           //  8
    uint64_t src_addr;         // 16
    uint64_t dst_addr;         // 24
    uint32_t src_length;       // 32
    uint32_t dst_length;       // 36
    uint8_t  bg;               // 40
    uint16_t z;                // 41
    uint8_t  rv;               // 43
    uint32_t e;                // 44
    uint32_t ncb;              // 48
    uint16_t n_filler;         // 52
    uint8_t  q_m;              // 54
    uint8_t  reserved_mode;    // 55 (must be 0)
    uint8_t  cb_mode;          // 56
    uint16_t cb_index;         // 57
    uint8_t  crc_request;      // 59
    uint16_t iteration_limit;  // 60
    uint8_t  early_stop;       // 62
    uint8_t  reserved_early;   // 63 (must be 0)
    uint64_t absolute_cb_id;   // 64
    uint64_t harq_id;          // 72
    uint8_t  reserved_tail[48];// 80..127 (must be 0)
};

struct PACKED fec_comp_v1 {
    uint32_t magic;            //  0
    uint16_t version;          //  4
    uint8_t  status;           //  6
    uint8_t  reserved;         //  7 (must be 0)
    uint64_t cookie;           //  8
    uint32_t output_length;    // 16
    uint8_t  crc_result;       // 20
    uint16_t actual_iterations;// 21
    uint16_t error_code;       // 23
    char     error_message[32];// 25..56
    uint8_t  reserved_tail[7]; // 57..63 (must be 0)
};

_Static_assert(sizeof(struct fec_desc_v1) == FEC_DESC_BYTES, "fec_desc_v1 must be 128 bytes");
_Static_assert(sizeof(struct fec_comp_v1) == FEC_COMP_BYTES, "fec_comp_v1 must be 64 bytes");

// -----------------------------------------------------------------------------
// Globals & Helpers
// -----------------------------------------------------------------------------
static volatile uint32_t *g_bar0;
static volatile uint32_t *g_bar2;
static uint8_t *g_hp;
static uint64_t g_hp_phys;

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static inline uint32_t align_up(uint32_t v, uint32_t a) {
    return (v + a - 1u) & ~(a - 1u);
}

static void bar0_wr32(unsigned off, uint32_t v) {
    g_bar0[off / 4u] = v;
    __sync_synchronize();
}

static uint32_t bar0_rd32(unsigned off) {
    __sync_synchronize();
    return g_bar0[off / 4u];
}

static void bar2_wr32(unsigned off, uint32_t v) {
    g_bar2[off / 4u] = v;
    __sync_synchronize();
}

static uint32_t bar2_rd32(unsigned off) {
    __sync_synchronize();
    return g_bar2[off / 4u];
}

static uint32_t lcg_next(uint32_t *s) {
    *s = (*s) * 1664525u + 1013904223u;
    return *s;
}

static uint32_t ieee_crc32(const uint8_t *buf, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)buf[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

static int cmp_double(const void *a, const void *b) {
    double da = *(const double *)a;
    double db = *(const double *)b;
    return (da > db) - (da < db);
}

static void check_no_iommu(const char *bdf) {
    char p[256];
    snprintf(p, sizeof(p), "/sys/bus/pci/devices/%s/iommu_group", bdf);
    if (access(p, F_OK) == 0) {
        fprintf(stderr, "ABORT: %s has an IOMMU group; physical addresses are not bus addresses.\n", bdf);
        exit(1);
    }
}

static void enable_bus_master(const char *bdf) {
    char p[256];
    snprintf(p, sizeof(p), "/sys/bus/pci/devices/%s/config", bdf);
    int fd = open(p, O_RDWR);
    if (fd < 0) {
        perror(p);
        exit(1);
    }
    uint16_t cmd = 0;
    if (pread(fd, &cmd, 2, 0x04) != 2) {
        perror("pread PCI COMMAND");
        close(fd);
        exit(1);
    }
    if ((cmd & 0x0006u) != 0x0006u) {
        uint16_t ncmd = (uint16_t)(cmd | 0x0006u);
        if (pwrite(fd, &ncmd, 2, 0x04) != 2) {
            perror("pwrite PCI COMMAND");
            close(fd);
            exit(1);
        }
        if (pread(fd, &cmd, 2, 0x04) != 2 || (cmd & 0x0006u) != 0x0006u) {
            fprintf(stderr, "ERROR: PCI COMMAND failed to stick (0x%04x)\n", cmd);
            close(fd);
            exit(1);
        }
    }
    printf("PCI COMMAND: 0x%04x (Mem+ BusMaster+)\n", cmd);
    close(fd);
}

static void *map_bar(const char *bdf, int bar_idx, size_t *sz_out) {
    char p[256];
    snprintf(p, sizeof(p), "/sys/bus/pci/devices/%s/resource%d", bdf, bar_idx);
    int fd = open(p, O_RDWR | O_SYNC);
    if (fd < 0) {
        perror(p);
        exit(1);
    }
    struct stat st;
    if (fstat(fd, &st) != 0) {
        perror("fstat bar");
        close(fd);
        exit(1);
    }
    *sz_out = (size_t)st.st_size;
    void *m = mmap(NULL, (size_t)st.st_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (m == MAP_FAILED) {
        perror("mmap bar");
        exit(1);
    }
    return m;
}

static uint64_t virt2phys(const void *v) {
    int fd = open("/proc/self/pagemap", O_RDONLY);
    if (fd < 0) {
        perror("/proc/self/pagemap");
        exit(1);
    }
    long ps = sysconf(_SC_PAGESIZE);
    uint64_t entry = 0;
    off_t off = (off_t)(((uintptr_t)v / (uintptr_t)ps) * 8u);
    if (pread(fd, &entry, 8, off) != 8) {
        perror("pread pagemap");
        close(fd);
        exit(1);
    }
    close(fd);
    uint64_t pfn = entry & ((1ull << 55) - 1ull);
    if (!(entry >> 63) || !pfn) {
        fprintf(stderr, "ERROR: pagemap entry invalid (0x%016" PRIx64 ")\n", entry);
        exit(1);
    }
    return pfn * (uint64_t)ps + ((uintptr_t)v % (uintptr_t)ps);
}

static int dma_xfer(unsigned ctl, unsigned tbl_off, unsigned *next_id,
                    uint64_t src_addr, uint64_t dst_addr, uint32_t bytes, double tmo_sec) {
    volatile uint32_t *st = (volatile uint32_t *)(g_hp + tbl_off);
    uint32_t *desc_base = (uint32_t *)(g_hp + tbl_off + 0x200u);
    unsigned id = *next_id;
    uint32_t *e = desc_base + id * 8u;

    if ((bytes == 0u) || ((bytes & 3u) != 0u)) {
        fprintf(stderr, "ERROR: DMA byte length must be nonzero dword-aligned (got %u)\n", bytes);
        return -1;
    }

    e[0] = (uint32_t)(src_addr & 0xFFFFFFFFu);
    e[1] = (uint32_t)(src_addr >> 32);
    e[2] = (uint32_t)(dst_addr & 0xFFFFFFFFu);
    e[3] = (uint32_t)(dst_addr >> 32);
    e[4] = (bytes / 4u) | (id << 18);
    e[5] = 0u;
    e[6] = 0u;
    e[7] = 0u;
    st[id] = 0u;

    *next_id = (id + 1u) % NDESC_TBL;
    __sync_synchronize();
    bar0_wr32(ctl + 0x10u, id);

    double t0 = now_sec();
    while (st[id] != 1u) {
        if (now_sec() - t0 > tmo_sec) {
            fprintf(stderr, "ERROR: DMA timeout ctl=0x%03x id=%u status=0x%x lastptr=0x%x\n",
                    ctl, id, st[id], bar0_rd32(ctl + 0x10u));
            return -1;
        }
    }
    return 0;
}

// Pre-populate every descriptor slot with a safe 4-byte scratch transfer to valid
// hugepage memory so the hardware controller can never fetch a zero-address entry.
static void dma_init_safe_table(unsigned tbl_off, uint64_t safe_src, uint64_t safe_dst) {
    volatile uint32_t *st = (volatile uint32_t *)(g_hp + tbl_off);
    uint32_t *desc_base = (uint32_t *)(g_hp + tbl_off + 0x200u);
    for (unsigned id = 0; id < NDESC_TBL; id++) {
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

// Advance the Arria 10 HIP internal descriptor controller cleanly to wrap back to
// index 0 (last_ptr = 127) before process exit so consecutive runs stay in sync.
static void dma_drain_to_zero(unsigned ctl, unsigned tbl_off, unsigned *next_id,
                              uint64_t safe_src, uint64_t safe_dst) {
    if (*next_id == 0u) return;
    volatile uint32_t *st = (volatile uint32_t *)(g_hp + tbl_off);
    uint32_t *desc_base = (uint32_t *)(g_hp + tbl_off + 0x200u);
    for (unsigned id = *next_id; id < NDESC_TBL; id++) {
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
    }
    __sync_synchronize();
    bar0_wr32(ctl + 0x10u, NDESC_TBL - 1u);
    double t0 = now_sec();
    while (st[NDESC_TBL - 1u] != 1u) {
        if (now_sec() - t0 > 1.0) {
            fprintf(stderr, "WARN: DMA drain timeout ctl=0x%03x\n", ctl);
            return;
        }
    }
    *next_id = 0u;
}

static int fec_run_batch(uint32_t desc_off, uint32_t comp_off, uint32_t batch_cnt,
                         uint32_t ctrl_flags, double tmo_sec, uint32_t *status_out) {
    bar2_wr32(FEC_CSR_DESC_BASE_OFF, desc_off);
    bar2_wr32(FEC_CSR_COMP_BASE_OFF, comp_off);
    bar2_wr32(FEC_CSR_BATCH_COUNT, batch_cnt);
    bar2_wr32(FEC_CSR_CTRL, ctrl_flags | FEC_CTRL_START_BATCH);

    double t0 = now_sec();
    for (;;) {
        uint32_t st = bar2_rd32(FEC_CSR_STATUS);
        if (!(st & FEC_STATUS_BUSY) && (st & (FEC_STATUS_DONE | FEC_STATUS_ERR))) {
            *status_out = st;
            return 0;
        }
        if (now_sec() - t0 > tmo_sec) {
            fprintf(stderr, "ERROR: FEC engine timeout STATUS=0x%08x COMPLETED=%u/%u\n",
                    st, bar2_rd32(FEC_CSR_COMPLETED_CNT), batch_cnt);
            return -1;
        }
    }
}

static void fill_valid_desc_ex(struct fec_desc_v1 *d, uint8_t op_type, uint64_t cookie,
                               uint64_t src_off, uint64_t dst_off, uint8_t bg, uint16_t z,
                               uint8_t rv, uint32_t e_bits, uint32_t ncb, uint16_t n_filler,
                               uint8_t q_m, uint8_t crc_req, uint16_t cb_idx) {
    memset(d, 0, sizeof(*d));
    uint32_t k_bits  = (bg == 1u ? 22u : 10u) * (uint32_t)z;
    uint32_t kp_bits = k_bits - (uint32_t)n_filler;
    uint32_t p_bits  = (op_type == FEC_OP_LDPC_ENCODE && crc_req == FEC_CRC_ATTACH_24B)
                     ? (kp_bits - 24u) : kp_bits;
    uint32_t k_bytes = (kp_bits + 7u) / 8u;
    uint32_t p_bytes = (p_bits + 7u) / 8u;

    d->magic           = FEC_DESC_MAGIC;
    d->version         = FEC_PROTO_VER;
    d->op_type         = op_type;
    d->flags           = 0u;
    d->cookie          = cookie;
    d->src_addr        = src_off;
    d->dst_addr        = dst_off;
    d->src_length      = (op_type == FEC_OP_LDPC_DECODE) ? e_bits : p_bytes;
    d->dst_length      = (op_type == FEC_OP_LDPC_DECODE) ? k_bytes : ((e_bits + 7u) / 8u);
    d->bg              = bg;
    d->z               = z;
    d->rv              = rv;
    d->e               = e_bits;
    d->ncb             = ncb;
    d->n_filler        = n_filler;
    d->q_m             = q_m;
    d->cb_mode         = FEC_CB_MODE_CB;
    d->cb_index        = cb_idx;
    d->crc_request     = crc_req;
    d->iteration_limit = (op_type == FEC_OP_LDPC_DECODE) ? 8u : 0u;
    d->early_stop      = (op_type == FEC_OP_LDPC_DECODE) ? 1u : 0u;
    d->absolute_cb_id  = (uint64_t)cb_idx;
    d->harq_id         = 1ull;
}

static void fill_valid_dec_desc(struct fec_desc_v1 *d, uint64_t cookie,
                                uint64_t src_off, uint64_t dst_off,
                                const struct a10_ldpc_dec_golden_case *dc, uint16_t cb_idx) {
    memset(d, 0, sizeof(*d));
    d->magic           = FEC_DESC_MAGIC;
    d->version         = FEC_PROTO_VER;
    d->op_type         = FEC_OP_LDPC_DECODE;
    d->flags           = 0u;
    d->cookie          = cookie;
    d->src_addr        = src_off;
    d->dst_addr        = dst_off;
    d->src_length      = dc->src_len;
    d->dst_length      = dc->dst_len;
    d->bg              = dc->bg;
    d->z               = dc->z;
    d->rv              = dc->rv;
    d->e               = dc->e_bits;
    d->ncb             = dc->ncb;
    d->n_filler        = dc->n_filler;
    d->q_m             = dc->q_m;
    d->cb_mode         = FEC_CB_MODE_CB;
    d->cb_index        = cb_idx;
    d->crc_request     = dc->crc_req;
    d->iteration_limit = dc->iter_limit;
    d->early_stop      = dc->early_stop;
    d->absolute_cb_id  = (uint64_t)cb_idx;
    d->harq_id         = 2ull;
}

static void fill_valid_desc(struct fec_desc_v1 *d, uint8_t op_type, uint64_t cookie,
                            uint64_t src_off, uint64_t dst_off, uint8_t bg, uint16_t z,
                            uint8_t rv, uint32_t e_bits, uint8_t q_m, uint16_t cb_idx) {
    uint32_t ncb = (bg == 1u ? 66u : 50u) * (uint32_t)z;
    fill_valid_desc_ex(d, op_type, cookie, src_off, dst_off, bg, z, rv, e_bits,
                       ncb, 0u, q_m, FEC_CRC_NONE, cb_idx);
}

// -----------------------------------------------------------------------------
// Phase 1A: Loopback Functional Verification (Valid Enc + Valid Dec + Bad Magic)
// -----------------------------------------------------------------------------
static int run_loopback_functional_check(uint32_t staging_bytes, unsigned *nrd, unsigned *nwr) {
    uint8_t *tx = g_hp + RD_STAGE_OFF;
    uint8_t *rx = g_hp + WR_STAGE_OFF;
    uint32_t seed = 0xA10F1768u;

    const uint32_t desc_off = 0x0000u;
    const uint32_t comp_off = 0x0400u;
    const uint32_t src0_off = 0x1000u;
    const uint32_t src1_off = 0x1100u;
    const uint32_t dst0_off = 0x2000u;
    const uint32_t dst1_off = 0x2100u;
    const uint32_t dst2_off = 0x2200u;
    const uint32_t xfer_len = 0x2400u;

    if (xfer_len > staging_bytes) {
        fprintf(stderr, "ERROR: staging_bytes (%u) too small for loopback test\n", staging_bytes);
        return 1;
    }

    memset(tx, 0, xfer_len);
    memset(tx + dst0_off, 0xCC, 0x400u);
    memset(rx, 0xEE, xfer_len + GUARD_BYTES);

    for (unsigned i = 0; i < 44u; i++) tx[src0_off + i] = (uint8_t)(lcg_next(&seed) & 0xFFu);
    for (unsigned i = 0; i < 120u; i++) tx[src1_off + i] = (uint8_t)(lcg_next(&seed) & 0xFFu);

    struct fec_desc_v1 *d = (struct fec_desc_v1 *)(tx + desc_off);
    fill_valid_desc(&d[0], FEC_OP_LDPC_ENCODE, 0x10000001ull, src0_off, dst0_off, 1u, 16u, 0u, 528u, 4u, 0u);
    fill_valid_desc(&d[1], FEC_OP_LDPC_DECODE, 0x10000002ull, src1_off, dst1_off, 2u, 8u,  2u, 120u, 6u, 1u);
    fill_valid_desc(&d[2], FEC_OP_LDPC_ENCODE, 0x10000003ull, src0_off, dst2_off, 1u, 16u, 0u, 528u, 4u, 2u);
    d[2].magic = 0xDEADBEEFu;

    if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, xfer_len, 1.0) != 0)
        return 1;
    uint32_t st = 0;
    if (fec_run_batch(desc_off, comp_off, 3u, FEC_CTRL_LOOPBACK_MODE, 1.0, &st) != 0)
        return 1;
    if (dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xfer_len, 1.0) != 0)
        return 1;

    int bad = 0;
    if ((st & 0x7u) != (FEC_STATUS_DONE | FEC_STATUS_ERR)) bad++;
    const struct fec_comp_v1 *c = (const struct fec_comp_v1 *)(rx + comp_off);
    const uint64_t exp_cookies[3] = {0x10000001ull, 0x10000002ull, 0x10000003ull};
    const uint8_t  exp_status[3]  = {FEC_COMP_OK, FEC_COMP_OK, FEC_COMP_INVALID};
    const uint32_t exp_outlen[3]  = {66u, 10u, 0u};
    const uint16_t exp_errc[3]    = {0x0000u, 0x0000u, 0x0010u};
    for (int i = 0; i < 3; i++) {
        if (c[i].magic != FEC_DESC_MAGIC || c[i].version != FEC_PROTO_VER ||
            c[i].reserved != 0u || c[i].status != exp_status[i] ||
            c[i].cookie != exp_cookies[i] || c[i].output_length != exp_outlen[i] ||
            c[i].error_code != exp_errc[i]) {
            bad++;
        }
    }
    if (memcmp(rx + dst0_off, tx + src0_off, 44u) != 0) bad++;
    for (unsigned i = 44u; i < 66u; i++) if (rx[dst0_off + i] != 0x00u) bad++;
    for (unsigned i = 66u; i < 96u; i++) if (rx[dst0_off + i] != 0xCCu) bad++;
    if (memcmp(rx + dst1_off, tx + src1_off, 10u) != 0) bad++;
    for (unsigned i = 10u; i < 64u; i++) if (rx[dst1_off + i] != 0xCCu) bad++;
    for (unsigned i = 0u; i < 64u; i++)  if (rx[dst2_off + i] != 0xCCu) bad++;
    for (unsigned i = 0u; i < GUARD_BYTES; i++) if (rx[xfer_len + i] != 0xEEu) bad++;

    printf("loopback mixed batch (enc+dec+invalid): %s (cycles=%u)\n",
           bad ? "FAIL" : "PASS", bar2_rd32(FEC_CSR_LAST_CYCLES));
    return bad ? 1 : 0;
}

// -----------------------------------------------------------------------------
// Phase 1B: Real 3GPP TS 38.212 Hardware LDPC Golden Verification (11 CBs: 7 Raw + 4 Full Chain)
// -----------------------------------------------------------------------------
static int run_ldpc_golden_check(uint32_t staging_bytes, unsigned *nrd, unsigned *nwr) {
    uint8_t *tx = g_hp + RD_STAGE_OFF;
    uint8_t *rx = g_hp + WR_STAGE_OFF;

    const uint32_t desc_off = 0x00000u;
    const uint32_t comp_off = 0x00800u;
    const uint32_t src_base = 0x01000u; // stride 0x0500 (1280 B) x 11 = 14080 B
    const uint32_t dst_base = 0x05000u; // stride 0x0D00 (3328 B) x 11 = 36608 B -> end 0x0DF00 (< 64 KiB!)
    const uint32_t xfer_len = dst_base + A10_NUM_GOLDEN_CASES * 0x0D00u;

    if (xfer_len > staging_bytes) {
        fprintf(stderr, "ERROR: staging_bytes (%u) too small for %u-CB golden batch (%u)\n",
                staging_bytes, A10_NUM_GOLDEN_CASES, xfer_len);
        return 1;
    }

    memset(tx, 0, xfer_len);
    memset(tx + dst_base, 0xCC, A10_NUM_GOLDEN_CASES * 0x0D00u);
    memset(rx, 0xEE, xfer_len + GUARD_BYTES);

    struct fec_desc_v1 *d = (struct fec_desc_v1 *)(tx + desc_off);
    for (unsigned c = 0; c < A10_NUM_GOLDEN_CASES; c++) {
        const struct a10_ldpc_golden_case *gc = &g_ldpc_golden_cases[c];
        uint32_t s_off = src_base + c * 0x0500u;
        uint32_t d_off = dst_base + c * 0x0D00u;
        memcpy(tx + s_off, gc->in_bytes, gc->src_len);
        fill_valid_desc_ex(&d[c], FEC_OP_LDPC_ENCODE, 0x3821200000000000ull + c,
                           s_off, d_off, gc->bg, gc->z, gc->rv, gc->e_bits,
                           gc->ncb, gc->n_filler, gc->q_m, gc->crc_req, (uint16_t)c);
    }

    if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, xfer_len, 2.0) != 0)
        return 1;
    uint32_t st = 0;
    if (fec_run_batch(desc_off, comp_off, A10_NUM_GOLDEN_CASES, 0u /* real LDPC chain */, 2.0, &st) != 0)
        return 1;
    if (dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xfer_len, 2.0) != 0)
        return 1;

    int bad = 0;
    if ((st & 0x7u) != FEC_STATUS_DONE) {
        fprintf(stderr, "FAIL: golden LDPC batch STATUS=0x%08x ERR_CODE=0x%04x\n",
                st, bar2_rd32(FEC_CSR_ERR_CODE));
        bad++;
    }

    const struct fec_comp_v1 *comp = (const struct fec_comp_v1 *)(rx + comp_off);
    for (unsigned c = 0; c < A10_NUM_GOLDEN_CASES; c++) {
        const struct a10_ldpc_golden_case *gc = &g_ldpc_golden_cases[c];
        uint32_t d_off = dst_base + c * 0x0D00u;
        int c_bad = 0;
        if (comp[c].magic != FEC_DESC_MAGIC || comp[c].version != FEC_PROTO_VER ||
            comp[c].status != FEC_COMP_OK || comp[c].cookie != (0x3821200000000000ull + c) ||
            comp[c].output_length != gc->dst_len || comp[c].error_code != 0u) {
            fprintf(stderr, "FAIL: %s bad completion (st=%u len=%u err=0x%04x)\n",
                    gc->name, comp[c].status, comp[c].output_length, comp[c].error_code);
            c_bad++;
        }
        uint32_t got_crc = ieee_crc32(rx + d_off, gc->dst_len);
        if (got_crc != gc->crc32_out || memcmp(rx + d_off, gc->out_bytes, gc->dst_len) != 0) {
            fprintf(stderr, "FAIL: %s bit mismatch (got_crc=0x%08x exp_crc=0x%08x)\n",
                    gc->name, got_crc, gc->crc32_out);
            c_bad++;
        }
        for (uint32_t g = 0; g < 32u; g++) {
            if (rx[d_off + gc->dst_len + g] != 0xCCu) {
                fprintf(stderr, "FAIL: %s guard byte +%u clobbered (0x%02x)\n",
                        gc->name, g, rx[d_off + gc->dst_len + g]);
                c_bad++;
                break;
            }
        }
        printf("  LDPC golden %-26s (BG%u Z=%3u RV=%u qm=%u fill=%3u crc=%u, %4uB -> %4uB, crc32=0x%08x): %s\n",
               gc->name, gc->bg, gc->z, gc->rv, gc->q_m, gc->n_filler, gc->crc_req,
               gc->src_len, gc->dst_len, got_crc, c_bad ? "FAIL" : "PASS");
        bad += c_bad;
    }

    for (unsigned i = 0; i < GUARD_BYTES; i++) {
        if (rx[xfer_len + i] != 0xEEu) {
            fprintf(stderr, "FAIL: host DMA guard overwritten at +%u\n", i);
            bad++;
            break;
        }
    }

    uint32_t cycles = bar2_rd32(FEC_CSR_LAST_CYCLES);
    printf("3GPP 38.212 %u-CB golden batch (7 raw + 4 full-chain): %s (%u cycles = %.2f us @ 250 MHz)\n",
           A10_NUM_GOLDEN_CASES, bad ? "FAIL" : "PASS", cycles, (double)cycles / 250.0);
    return bad ? 1 : 0;
}

// -----------------------------------------------------------------------------
// Phase 1C: Real 3GPP TS 38.212 AWGN Hardware LDPC Decode Verification (5 CBs)
// -----------------------------------------------------------------------------
static int run_ldpc_decode_golden_check(uint32_t staging_bytes, unsigned *nrd, unsigned *nwr) {
    uint8_t *tx = g_hp + RD_STAGE_OFF;
    uint8_t *rx = g_hp + WR_STAGE_OFF;

    const uint32_t desc_off = 0x00000u;
    const uint32_t comp_off = 0x00800u;
    uint32_t s_off[A10_NUM_DEC_GOLDEN_CASES];
    uint32_t d_off[A10_NUM_DEC_GOLDEN_CASES];

    uint32_t cur = 0x01000u;
    for (unsigned c = 0; c < A10_NUM_DEC_GOLDEN_CASES; c++) {
        s_off[c] = cur;
        cur = align_up(cur + g_ldpc_dec_golden_cases[c].src_len + 64u, 64u);
    }
    const uint32_t dst_base = align_up(cur, 256u);
    cur = dst_base;
    for (unsigned c = 0; c < A10_NUM_DEC_GOLDEN_CASES; c++) {
        d_off[c] = cur;
        cur = align_up(cur + g_ldpc_dec_golden_cases[c].dst_len + 64u, 64u);
    }
    const uint32_t xfer_len = align_up(cur, 32u);

    if (xfer_len > staging_bytes) {
        fprintf(stderr, "ERROR: staging_bytes (%u) too small for %u-CB decode golden batch (%u)\n",
                staging_bytes, A10_NUM_DEC_GOLDEN_CASES, xfer_len);
        return 1;
    }

    memset(tx, 0, xfer_len);
    memset(tx + dst_base, 0xCC, xfer_len - dst_base);
    memset(rx, 0xEE, xfer_len + GUARD_BYTES);

    struct fec_desc_v1 *d = (struct fec_desc_v1 *)(tx + desc_off);
    for (unsigned c = 0; c < A10_NUM_DEC_GOLDEN_CASES; c++) {
        const struct a10_ldpc_dec_golden_case *dc = &g_ldpc_dec_golden_cases[c];
        memcpy(tx + s_off[c], dc->in_llrs, dc->src_len);
        fill_valid_dec_desc(&d[c], 0xDEC0000000000000ull + c, s_off[c], d_off[c], dc, (uint16_t)c);
    }

    if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, xfer_len, 2.0) != 0)
        return 1;
    uint32_t st = 0;
    if (fec_run_batch(desc_off, comp_off, A10_NUM_DEC_GOLDEN_CASES, 0u, 2.0, &st) != 0)
        return 1;
    if (dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xfer_len, 2.0) != 0)
        return 1;

    int bad = 0;
    if ((st & 0x7u) != FEC_STATUS_DONE) {
        fprintf(stderr, "FAIL: golden decode batch STATUS=0x%08x ERR_CODE=0x%04x\n",
                st, bar2_rd32(FEC_CSR_ERR_CODE));
        bad++;
    }

    const struct fec_comp_v1 *comp = (const struct fec_comp_v1 *)(rx + comp_off);
    for (unsigned c = 0; c < A10_NUM_DEC_GOLDEN_CASES; c++) {
        const struct a10_ldpc_dec_golden_case *dc = &g_ldpc_dec_golden_cases[c];
        int c_bad = 0;
        if (comp[c].magic != FEC_DESC_MAGIC || comp[c].version != FEC_PROTO_VER ||
            comp[c].status != dc->exp_status || comp[c].cookie != (0xDEC0000000000000ull + c) ||
            comp[c].output_length != dc->exp_output_len ||
            comp[c].crc_result != dc->exp_crc_result ||
            comp[c].actual_iterations != dc->exp_actual_iters ||
            comp[c].error_code != 0u) {
            fprintf(stderr, "FAIL: %s bad completion (st=%u/%u len=%u/%u crc=%u/%u iter=%u/%u err=0x%04x)\n",
                    dc->name, comp[c].status, dc->exp_status,
                    comp[c].output_length, dc->exp_output_len,
                    comp[c].crc_result, dc->exp_crc_result,
                    comp[c].actual_iterations, dc->exp_actual_iters,
                    comp[c].error_code);
            c_bad++;
        }
        uint32_t got_crc = 0u;
        if (dc->exp_status == FEC_COMP_OK) {
            got_crc = ieee_crc32(rx + d_off[c], dc->dst_len);
            if (got_crc != dc->crc32_out || memcmp(rx + d_off[c], dc->out_bytes, dc->dst_len) != 0) {
                fprintf(stderr, "FAIL: %s decode bit mismatch (got_crc=0x%08x exp_crc=0x%08x)\n",
                        dc->name, got_crc, dc->crc32_out);
                c_bad++;
            }
            for (uint32_t g = 0; g < 32u; g++) {
                if (rx[d_off[c] + dc->dst_len + g] != 0xCCu) {
                    fprintf(stderr, "FAIL: %s guard byte +%u clobbered (0x%02x)\n",
                            dc->name, g, rx[d_off[c] + dc->dst_len + g]);
                    c_bad++;
                    break;
                }
            }
        } else {
            for (uint32_t g = 0; g < dc->dst_len + 32u; g++) {
                if (rx[d_off[c] + g] != 0xCCu) {
                    fprintf(stderr, "FAIL: %s dst byte +%u touched on DECODE_FAILED (0x%02x)\n",
                            dc->name, g, rx[d_off[c] + g]);
                    c_bad++;
                    break;
                }
            }
        }
        printf("  LDPC decode %-24s (BG%u Z=%3u qm=%u fill=%2u crc=%u, %5uB -> %4uB, st=%u it=%u/%u crc_res=%u): %s\n",
               dc->name, dc->bg, dc->z, dc->q_m, dc->n_filler, dc->crc_req,
               dc->src_len, comp[c].output_length, comp[c].status,
               comp[c].actual_iterations, dc->iter_limit, comp[c].crc_result,
               c_bad ? "FAIL" : "PASS");
        bad += c_bad;
    }

    for (unsigned i = 0; i < GUARD_BYTES; i++) {
        if (rx[xfer_len + i] != 0xEEu) {
            fprintf(stderr, "FAIL: host DMA guard overwritten at +%u\n", i);
            bad++;
            break;
        }
    }

    uint32_t cycles = bar2_rd32(FEC_CSR_LAST_CYCLES);
    printf("3GPP 38.212 %u-CB AWGN decode golden batch: %s (%u cycles = %.2f us @ 250 MHz)\n",
           A10_NUM_DEC_GOLDEN_CASES, bad ? "FAIL" : "PASS", cycles, (double)cycles / 250.0);
    return bad ? 1 : 0;
}

// -----------------------------------------------------------------------------
// Phase 3B: Dual-Channel DDR4-2133 HARQ IR Verification (TOP ch0 & BOT ch1)
// -----------------------------------------------------------------------------
static void fill_harq_desc(struct fec_desc_v1 *d, uint64_t cookie, uint8_t flags,
                           uint64_t src_off, uint64_t dst_off,
                           const struct a10_ldpc_harq_golden_case *hc,
                           uint8_t rv, uint64_t abs_cb_id, uint64_t harq_id, uint16_t cb_idx) {
    memset(d, 0, sizeof(*d));
    d->magic           = FEC_DESC_MAGIC;
    d->version         = FEC_PROTO_VER;
    d->op_type         = FEC_OP_LDPC_DECODE;
    d->flags           = flags;
    d->cookie          = cookie;
    d->src_addr        = src_off;
    d->dst_addr        = dst_off;
    d->src_length      = hc->src_len;
    d->dst_length      = hc->dst_len;
    d->bg              = hc->bg;
    d->z               = hc->z;
    d->rv              = rv;
    d->e               = hc->e_bits;
    d->ncb             = hc->ncb;
    d->n_filler        = hc->n_filler;
    d->q_m             = hc->q_m;
    d->cb_mode         = FEC_CB_MODE_CB;
    d->cb_index        = cb_idx;
    d->crc_request     = hc->crc_req;
    d->iteration_limit = hc->iter_limit;
    d->early_stop      = 1u;
    d->absolute_cb_id  = abs_cb_id;
    d->harq_id         = harq_id;
}

static int run_ddr4_harq_golden_check(uint32_t staging_bytes, unsigned *nrd, unsigned *nwr) {
    uint8_t *tx = g_hp + RD_STAGE_OFF;
    uint8_t *rx = g_hp + WR_STAGE_OFF;
    int bad = 0;

    // Trigger on-demand CSR HARQ_SCRUB so all 131,072 slots start clean
    bar2_wr32(FEC_CSR_CTRL, FEC_CTRL_HARQ_SCRUB);
    double t0 = now_sec();
    uint32_t hstat = 0;
    for (;;) {
        hstat = bar2_rd32(FEC_CSR_HARQ_STATUS);
        if (hstat & FEC_HARQ_SCRUB_DONE) break;
        if (now_sec() - t0 > 0.5) {
            fprintf(stderr, "FAIL: HARQ_SCRUB timeout (HARQ_STATUS=0x%08x)\n", hstat);
            return 1;
        }
    }

    for (unsigned c = 0; c < A10_NUM_HARQ_GOLDEN_CASES; c++) {
        const struct a10_ldpc_harq_golden_case *hc = &g_ldpc_harq_golden_cases[c];
        const uint32_t desc_off = 0x00000u;
        const uint32_t comp_off = 0x00800u;
        const uint32_t rv0_off  = 0x01000u;
        const uint32_t rv2_off  = align_up(rv0_off + hc->src_len + 64u, 64u);
        const uint32_t dst0_off = align_up(rv2_off + hc->src_len + 64u, 256u);
        const uint32_t dst1_off = align_up(dst0_off + hc->dst_len + 64u, 64u);
        const uint32_t dst2_off = align_up(dst1_off + hc->dst_len + 64u, 64u);
        const uint32_t xfer_len = align_up(dst2_off + hc->dst_len + 64u, 32u);

        if (xfer_len > staging_bytes) {
            fprintf(stderr, "ERROR: staging_bytes (%u) too small for HARQ case %s (%u)\n",
                    staging_bytes, hc->name, xfer_len);
            return 1;
        }

        const uint64_t cb_even = 42ull + (uint64_t)(c * 4u); // TOP DDR4 ch0
        const uint64_t cb_odd  = cb_even + 1ull;             // BOT DDR4 ch1
        const uint64_t cb_haz  = cb_even + 2ull;             // Same-batch hazard test (TOP ch0)

        memset(tx, 0, xfer_len);
        memcpy(tx + rv0_off, hc->rv0_llrs, hc->src_len);
        memcpy(tx + rv2_off, hc->rv2_llrs, hc->src_len);
        memset(tx + dst0_off, 0xCC, xfer_len - dst0_off);
        memset(rx, 0xEE, xfer_len + GUARD_BYTES);

        uint32_t ch0_before = bar2_rd32(FEC_CSR_HARQ_CH0_BEATS);
        uint32_t ch1_before = bar2_rd32(FEC_CSR_HARQ_CH1_BEATS);
        uint32_t comb_before = bar2_rd32(FEC_CSR_HARQ_STATUS) >> 16;

        // Batch A: Parallel RV0 on EVEN cb_id (TOP ch0) + ODD cb_id (BOT ch1) -> BOTH FAIL & store DDR4
        struct fec_desc_v1 *d = (struct fec_desc_v1 *)(tx + desc_off);
        fill_harq_desc(&d[0], 0x4A20000000000000ull + cb_even, FEC_FLAG_HARQ_COMBINE_IN,
                       rv0_off, dst0_off, hc, hc->rv0, cb_even, 0x5Aull, 0u);
        fill_harq_desc(&d[1], 0x4A20000000000000ull + cb_odd,  FEC_FLAG_HARQ_COMBINE_IN,
                       rv0_off, dst1_off, hc, hc->rv0, cb_odd,  0x5Aull, 1u);

        uint32_t st = 0;
        if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, xfer_len, 2.0) != 0 ||
            fec_run_batch(desc_off, comp_off, 2u, 0u, 2.0, &st) != 0 ||
            dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xfer_len, 2.0) != 0) {
            return 1;
        }
        const struct fec_comp_v1 *comp = (const struct fec_comp_v1 *)(rx + comp_off);
        int c_bad = 0;
        if ((st & 0x7u) != FEC_STATUS_DONE) c_bad++;
        for (int k = 0; k < 2; k++) {
            if (comp[k].status != FEC_COMP_DECODE_FAILED || comp[k].output_length != 0u ||
                comp[k].actual_iterations != hc->exp_rv0_iters ||
                comp[k].crc_result != hc->exp_rv0_crc_res) {
                fprintf(stderr, "FAIL: %s RV0 ch%d unexpected comp (st=%u len=%u it=%u crc=%u)\n",
                        hc->name, k, comp[k].status, comp[k].output_length,
                        comp[k].actual_iterations, comp[k].crc_result);
                c_bad++;
            }
        }
        uint32_t ch0_mid = bar2_rd32(FEC_CSR_HARQ_CH0_BEATS);
        uint32_t ch1_mid = bar2_rd32(FEC_CSR_HARQ_CH1_BEATS);
        uint16_t ch0_wr_d = (uint16_t)((ch0_mid >> 16) - (ch0_before >> 16));
        uint16_t ch1_wr_d = (uint16_t)((ch1_mid >> 16) - (ch1_before >> 16));
        if (ch0_wr_d == 0u || ch1_wr_d == 0u) {
            fprintf(stderr, "FAIL: %s RV0 did not write both DDR4 channels (ch0_wr=%u ch1_wr=%u)\n",
                    hc->name, ch0_wr_d, ch1_wr_d);
            c_bad++;
        }

        // Batch B: Parallel RV2 on EVEN cb_id (TOP ch0) + ODD cb_id (BOT ch1) -> DDR4 combine -> BOTH PASS!
        fill_harq_desc(&d[0], 0x4A22000000000000ull + cb_even, FEC_FLAG_HARQ_COMBINE_IN,
                       rv2_off, dst0_off, hc, hc->rv2, cb_even, 0x5Aull, 0u);
        fill_harq_desc(&d[1], 0x4A22000000000000ull + cb_odd,  FEC_FLAG_HARQ_COMBINE_IN,
                       rv2_off, dst1_off, hc, hc->rv2, cb_odd,  0x5Aull, 1u);

        if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, align_up(comp_off, 32u), 2.0) != 0 ||
            fec_run_batch(desc_off, comp_off, 2u, 0u, 2.0, &st) != 0 ||
            dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xfer_len, 2.0) != 0) {
            return 1;
        }
        if ((st & 0x7u) != FEC_STATUS_DONE) c_bad++;
        const uint32_t doffs[2] = {dst0_off, dst1_off};
        for (int k = 0; k < 2; k++) {
            uint32_t got_crc = ieee_crc32(rx + doffs[k], hc->dst_len);
            if (comp[k].status != FEC_COMP_OK || comp[k].output_length != hc->dst_len ||
                comp[k].actual_iterations != hc->exp_comb_iters ||
                comp[k].crc_result != hc->exp_comb_crc_res ||
                got_crc != hc->crc32_out ||
                memcmp(rx + doffs[k], hc->out_bytes, hc->dst_len) != 0) {
                fprintf(stderr, "FAIL: %s RV2 ch%d mismatch (st=%u len=%u it=%u crc=%u crc32=0x%08x/0x%08x)\n",
                        hc->name, k, comp[k].status, comp[k].output_length,
                        comp[k].actual_iterations, comp[k].crc_result, got_crc, hc->crc32_out);
                c_bad++;
            }
        }
        uint32_t ch0_after = bar2_rd32(FEC_CSR_HARQ_CH0_BEATS);
        uint32_t ch1_after = bar2_rd32(FEC_CSR_HARQ_CH1_BEATS);
        uint16_t ch0_rd_d = (uint16_t)((ch0_after & 0xFFFFu) - (ch0_mid & 0xFFFFu));
        uint16_t ch1_rd_d = (uint16_t)((ch1_after & 0xFFFFu) - (ch1_mid & 0xFFFFu));
        uint32_t comb_after = bar2_rd32(FEC_CSR_HARQ_STATUS) >> 16;
        if (ch0_rd_d == 0u || ch1_rd_d == 0u || ((comb_after - comb_before) & 0xFFFFu) < 2u) {
            fprintf(stderr, "FAIL: %s RV2 missing DDR4 combine reads (ch0_rd=%u ch1_rd=%u hits=%u)\n",
                    hc->name, ch0_rd_d, ch1_rd_d, (comb_after - comb_before) & 0xFFFFu);
            c_bad++;
        }

        // Batch C: Same-batch same-cb_id hazard (RV0 + RV2 on cb_haz in ONE batch) + HARQ_CONTEXT_CLEAR
        fill_harq_desc(&d[0], 0x4A50000000000001ull, FEC_FLAG_HARQ_COMBINE_IN,
                       rv0_off, dst0_off, hc, hc->rv0, cb_haz, 0x77ull, 0u);
        fill_harq_desc(&d[1], 0x4A50000000000002ull, FEC_FLAG_HARQ_COMBINE_IN,
                       rv2_off, dst1_off, hc, hc->rv2, cb_haz, 0x77ull, 1u);
        fill_harq_desc(&d[2], 0x4A50000000000003ull, FEC_FLAG_HARQ_CONTEXT_CLEAR,
                       rv0_off, dst2_off, hc, hc->rv0, cb_even, 0x5Aull, 2u);

        if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, align_up(comp_off, 32u), 2.0) != 0 ||
            fec_run_batch(desc_off, comp_off, 3u, 0u, 2.0, &st) != 0 ||
            dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xfer_len, 2.0) != 0) {
            return 1;
        }
        if ((st & 0x7u) != FEC_STATUS_DONE ||
            comp[0].status != FEC_COMP_DECODE_FAILED ||
            comp[1].status != FEC_COMP_OK ||
            comp[2].status != FEC_COMP_DECODE_FAILED ||
            memcmp(rx + dst1_off, hc->out_bytes, hc->dst_len) != 0) {
            fprintf(stderr, "FAIL: %s same-batch hazard / CLEAR check failed (st=%u/%u/%u)\n",
                    hc->name, comp[0].status, comp[1].status, comp[2].status);
            c_bad++;
        }

        printf("  DDR4 HARQ %-18s (BG%u Z=%3u Ncb=%5uB): ch0(cb=%llu) wr=%u/rd=%u, ch1(cb=%llu) wr=%u/rd=%u, hazard+CLEAR: %s\n",
               hc->name, hc->bg, hc->z, hc->ncb,
               (unsigned long long)cb_even, ch0_wr_d, ch0_rd_d,
               (unsigned long long)cb_odd,  ch1_wr_d, ch1_rd_d,
               c_bad ? "FAIL" : "PASS");
        bad += c_bad;
    }

    printf("Dual-Channel DDR4-2133 HARQ IR verification (TOP ch0 + BOT ch1): %s\n", bad ? "FAIL" : "PASS");
    return bad ? 1 : 0;
}

// -----------------------------------------------------------------------------
// Phase 5 (5A + 5B): Upper-PHY Fused DL Scram+Mod, PDSCH Precode, PUSCH Rx FE
// -----------------------------------------------------------------------------
static int run_phase5_golden_check(uint32_t staging_bytes, int has_5a, int has_5b,
                                   unsigned *nrd, unsigned *nwr) {
    uint8_t *tx = g_hp + RD_STAGE_OFF;
    uint8_t *rx = g_hp + WR_STAGE_OFF;
    int bad = 0;

    // 1. Phase 5A: OP=1 + DL_SCRAM_MOD (QPSK, 16QAM, 64QAM, 256QAM) in one batch
    if (has_5a) {
        const uint32_t desc_off = 0x00000u;
        const uint32_t comp_off = 0x00800u;
        uint32_t cur = 0x01000u;
        uint32_t s_off[A10_P5_NUM_DL_CASES];
        uint32_t d_off[A10_P5_NUM_DL_CASES];
        for (unsigned c = 0u; c < A10_P5_NUM_DL_CASES; c++) {
            s_off[c] = cur;
            cur = align_up(cur + g_p5_dl_scram_mod_cases[c].src_len + 64u, 64u);
        }
        cur = align_up(cur, 256u);
        for (unsigned c = 0u; c < A10_P5_NUM_DL_CASES; c++) {
            d_off[c] = cur;
            cur = align_up(cur + g_p5_dl_scram_mod_cases[c].dst_len + 64u, 64u);
        }
        const uint32_t xfer_len = align_up(cur, 32u);
        if (xfer_len > staging_bytes) {
            fprintf(stderr, "ERROR: staging_bytes (%u) < Phase 5A DL batch (%u)\n", staging_bytes, xfer_len);
            return 1;
        }
        memset(tx, 0, xfer_len);
        memset(rx, 0xEE, xfer_len + GUARD_BYTES);

        struct fec_desc_v1 *d = (struct fec_desc_v1 *)(tx + desc_off);
        for (unsigned c = 0u; c < A10_P5_NUM_DL_CASES; c++) {
            const struct a10_p5_dl_scram_mod_case *tc = &g_p5_dl_scram_mod_cases[c];
            fill_valid_desc_ex(&d[c], FEC_OP_LDPC_ENCODE, 0x5A01000000000000ull + c,
                               s_off[c], d_off[c], tc->bg, tc->z, tc->rv, tc->e_bits,
                               tc->ncb, tc->n_filler, tc->q_m, tc->crc_req, (uint16_t)c);
            d[c].flags      = FEC_FLAG_DL_SCRAM_MOD;
            d[c].dst_length = tc->dst_len;
            uint8_t *raw = (uint8_t *)&d[c];
            memcpy(raw + 80u, &tc->scram_c_init, 4u);
            memcpy(raw + 84u, &tc->scram_offset, 4u);
            memcpy(tx + s_off[c], tc->in_bytes, tc->src_len);
            memset(tx + d_off[c], 0xCC, tc->dst_len + 32u);
        }

        uint32_t st = 0u;
        if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, xfer_len, 2.0) != 0 ||
            fec_run_batch(desc_off, comp_off, A10_P5_NUM_DL_CASES, 0u, 2.0, &st) != 0 ||
            dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xfer_len, 2.0) != 0) {
            return 1;
        }
        const struct fec_comp_v1 *comp = (const struct fec_comp_v1 *)(rx + comp_off);
        for (unsigned c = 0u; c < A10_P5_NUM_DL_CASES; c++) {
            const struct a10_p5_dl_scram_mod_case *tc = &g_p5_dl_scram_mod_cases[c];
            int c_bad = 0;
            uint32_t got_crc = ieee_crc32(rx + d_off[c], tc->dst_len);
            if ((st & 0x7u) != FEC_STATUS_DONE || comp[c].status != FEC_COMP_OK ||
                comp[c].output_length != tc->dst_len || got_crc != tc->crc32_out ||
                memcmp(rx + d_off[c], tc->out_ci8, tc->dst_len) != 0) {
                fprintf(stderr, "FAIL: %s (st=%u len=%u/%u crc=0x%08x/0x%08x)\n",
                        tc->name, comp[c].status, comp[c].output_length, tc->dst_len, got_crc, tc->crc32_out);
                c_bad++;
            }
            printf("  Phase 5A %-22s (qm=%u E=%u -> %uB ci8): %s\n",
                   tc->name, tc->q_m, tc->e_bits, tc->dst_len, c_bad ? "FAIL" : "PASS");
            bad += c_bad;
        }

        // 2. Phase 5A: OP=4 UL_BYPASS_EQ (64QAM standalone demap + descram)
        {
            const struct a10_p5_ul_bypass_eq_case *bc = &g_p5_ul_bypass_eq_qam64;
            const uint32_t s_o = 0x01000u;
            const uint32_t d_o = align_up(s_o + bc->src_len + 64u, 64u);
            const uint32_t xlen = align_up(d_o + bc->dst_len + 64u, 32u);
            memset(tx, 0, xlen);
            memset(rx, 0xEE, xlen + GUARD_BYTES);
            struct fec_desc_v1 *bd = (struct fec_desc_v1 *)(tx + desc_off);
            bd->magic      = FEC_DESC_MAGIC;
            bd->version    = FEC_PROTO_VER;
            bd->op_type    = FEC_OP_PUSCH_RX_FE;
            bd->flags      = FEC_FLAG_UL_BYPASS_EQ;
            bd->cookie     = 0x5A02000000000001ull;
            bd->src_addr   = s_o;
            bd->dst_addr   = d_o;
            bd->src_length = bc->src_len;
            bd->dst_length = bc->dst_len;
            bd->bg         = 1u;
            bd->z          = 1u;
            bd->e          = bc->nof_re;
            bd->q_m        = bc->q_m;
            bd->cb_mode    = bc->scram_en;
            uint8_t *raw = (uint8_t *)bd;
            memcpy(raw + 80u, &bc->scram_c_init, 4u);
            memcpy(raw + 84u, &bc->scram_offset, 4u);
            memcpy(tx + s_o, bc->in_eq_syms, bc->src_len);
            memset(tx + d_o, 0xCC, bc->dst_len + 32u);

            if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, xlen, 2.0) != 0 ||
                fec_run_batch(desc_off, comp_off, 1u, 0u, 2.0, &st) != 0 ||
                dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xlen, 2.0) != 0) {
                return 1;
            }
            const struct fec_comp_v1 *c0 = (const struct fec_comp_v1 *)(rx + comp_off);
            uint32_t got_crc = ieee_crc32(rx + d_o, bc->dst_len);
            int c_bad = 0;
            if ((st & 0x7u) != FEC_STATUS_DONE || c0->status != FEC_COMP_OK ||
                c0->output_length != bc->dst_len || got_crc != bc->crc32_out ||
                memcmp(rx + d_o, bc->out_llrs, bc->dst_len) != 0) {
                fprintf(stderr, "FAIL: %s (st=%u len=%u/%u crc=0x%08x/0x%08x)\n",
                        bc->name, c0->status, c0->output_length, bc->dst_len, got_crc, bc->crc32_out);
                c_bad++;
            }
            printf("  Phase 5A %-22s (qm=%u RE=%u -> %uB LLR): %s\n",
                   bc->name, bc->q_m, bc->nof_re, bc->dst_len, c_bad ? "FAIL" : "PASS");
            bad += c_bad;
        }
    }

    // 3. Phase 5B: OP=3 PDSCH_PRECODE (2x2), OP=4 UL_DO_EQ (1x2 MRC + 2x2 LMMSE), OP=4 UL_DO_DMRS_CE (2x2 Type 1)
    if (has_5b) {
        const uint32_t desc_off = 0x00000u;
        const uint32_t comp_off = 0x00800u;
        uint32_t st = 0u;

        // 3a. OP=3 PDSCH_PRECODE 2x2
        {
            const struct a10_p5_precode_case *pc = &g_p5_precode_2x2;
            const uint32_t s_o = 0x01000u;
            const uint32_t d_o = align_up(s_o + pc->src_len + 64u, 64u);
            const uint32_t xlen = align_up(d_o + pc->dst_len + 64u, 32u);
            memset(tx, 0, xlen);
            memset(rx, 0xEE, xlen + GUARD_BYTES);
            struct fec_desc_v1 *pd = (struct fec_desc_v1 *)(tx + desc_off);
            pd->magic      = FEC_DESC_MAGIC;
            pd->version    = FEC_PROTO_VER;
            pd->op_type    = FEC_OP_PDSCH_PRECODE;
            pd->flags      = 0u;
            pd->cookie     = 0x5B01000000000001ull;
            pd->src_addr   = s_o;
            pd->dst_addr   = d_o;
            pd->src_length = pc->src_len;
            pd->dst_length = pc->dst_len;
            pd->bg         = pc->nof_layers;
            pd->z          = pc->nof_ports;
            pd->e          = pc->nof_re;
            uint8_t *raw = (uint8_t *)pd;
            for (unsigned p = 0u; p < pc->nof_ports; p++) {
                for (unsigned l = 0u; l < pc->nof_layers; l++) {
                    uint32_t woff = 80u + (p * 2u + l) * 4u;
                    memcpy(raw + woff,      &pc->w_re[p][l], 2u);
                    memcpy(raw + woff + 2u, &pc->w_im[p][l], 2u);
                }
            }
            memcpy(tx + s_o, pc->in_ci8, pc->src_len);
            memset(tx + d_o, 0xCC, pc->dst_len + 32u);

            if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, xlen, 2.0) != 0 ||
                fec_run_batch(desc_off, comp_off, 1u, 0u, 2.0, &st) != 0 ||
                dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xlen, 2.0) != 0) {
                return 1;
            }
            const struct fec_comp_v1 *c0 = (const struct fec_comp_v1 *)(rx + comp_off);
            uint32_t got_crc = ieee_crc32(rx + d_o, pc->dst_len);
            int c_bad = 0;
            if ((st & 0x7u) != FEC_STATUS_DONE || c0->status != FEC_COMP_OK ||
                c0->output_length != pc->dst_len || got_crc != pc->crc32_out ||
                memcmp(rx + d_o, pc->out_cbf16, pc->dst_len) != 0) {
                fprintf(stderr, "FAIL: %s (st=%u len=%u/%u crc=0x%08x/0x%08x)\n",
                        pc->name, c0->status, c0->output_length, pc->dst_len, got_crc, pc->crc32_out);
                c_bad++;
            }
            printf("  Phase 5B %-22s (%uLx%uP RE=%u -> %uB cbf16): %s\n",
                   pc->name, pc->nof_layers, pc->nof_ports, pc->nof_re, pc->dst_len, c_bad ? "FAIL" : "PASS");
            bad += c_bad;
        }

        // 3b. OP=4 UL_DO_EQ (1x2 MRC 16QAM + 2x2 LMMSE 64QAM in one batch)
        {
            uint32_t cur = 0x01000u;
            uint32_t s_o[A10_P5_NUM_EQ_CASES];
            uint32_t d_o[A10_P5_NUM_EQ_CASES];
            for (unsigned c = 0u; c < A10_P5_NUM_EQ_CASES; c++) {
                s_o[c] = cur;
                cur = align_up(cur + g_p5_ul_do_eq_cases[c].src_len + 64u, 64u);
            }
            cur = align_up(cur, 256u);
            for (unsigned c = 0u; c < A10_P5_NUM_EQ_CASES; c++) {
                d_o[c] = cur;
                cur = align_up(cur + g_p5_ul_do_eq_cases[c].dst_len + 64u, 64u);
            }
            const uint32_t xlen = align_up(cur, 32u);
            memset(tx, 0, xlen);
            memset(rx, 0xEE, xlen + GUARD_BYTES);

            struct fec_desc_v1 *ed = (struct fec_desc_v1 *)(tx + desc_off);
            for (unsigned c = 0u; c < A10_P5_NUM_EQ_CASES; c++) {
                const struct a10_p5_ul_do_eq_case *ec = &g_p5_ul_do_eq_cases[c];
                ed[c].magic      = FEC_DESC_MAGIC;
                ed[c].version    = FEC_PROTO_VER;
                ed[c].op_type    = FEC_OP_PUSCH_RX_FE;
                ed[c].flags      = FEC_FLAG_UL_DO_EQ;
                ed[c].cookie     = 0x5B02000000000000ull + c;
                ed[c].src_addr   = s_o[c];
                ed[c].dst_addr   = d_o[c];
                ed[c].src_length = ec->src_len;
                ed[c].dst_length = ec->dst_len;
                ed[c].bg         = ec->nof_layers;
                ed[c].z          = ec->nof_ports;
                ed[c].e          = ec->nof_re;
                ed[c].q_m        = ec->q_m;
                ed[c].cb_mode    = ec->scram_en;
                uint8_t *raw = (uint8_t *)&ed[c];
                memcpy(raw + 80u, &ec->scram_c_init, 4u);
                memcpy(raw + 84u, &ec->scram_offset, 4u);
                memcpy(raw + 88u, &ec->tx_scaling,   4u);
                memcpy(raw + 96u, ec->noise_var,     16u);
                memcpy(tx + s_o[c], ec->in_yh_bytes, ec->src_len);
                memset(tx + d_o[c], 0xCC, ec->dst_len + 32u);
            }

            if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, xlen, 2.0) != 0 ||
                fec_run_batch(desc_off, comp_off, A10_P5_NUM_EQ_CASES, 0u, 2.0, &st) != 0 ||
                dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xlen, 2.0) != 0) {
                return 1;
            }
            const struct fec_comp_v1 *comp = (const struct fec_comp_v1 *)(rx + comp_off);
            for (unsigned c = 0u; c < A10_P5_NUM_EQ_CASES; c++) {
                const struct a10_p5_ul_do_eq_case *ec = &g_p5_ul_do_eq_cases[c];
                uint32_t got_crc = ieee_crc32(rx + d_o[c], ec->dst_len);
                float    got_sinr_sum = 0.0f;
                uint32_t got_sinr_cnt = 0u;
                memcpy(&got_sinr_sum, ((const uint8_t *)&comp[c]) + 28u, 4u);
                memcpy(&got_sinr_cnt, ((const uint8_t *)&comp[c]) + 32u, 4u);
                float diff = got_sinr_sum - ec->exp_sinr_sum;
                if (diff < 0.0f) diff = -diff;
                int c_bad = 0;
                if ((st & 0x7u) != FEC_STATUS_DONE || comp[c].status != FEC_COMP_OK ||
                    comp[c].output_length != ec->dst_len || got_crc != ec->crc32_out ||
                    memcmp(rx + d_o[c], ec->out_llrs, ec->dst_len) != 0 ||
                    got_sinr_cnt != ec->exp_sinr_cnt || diff > 1e-4f) {
                    fprintf(stderr, "FAIL: %s (st=%u len=%u/%u crc=0x%08x/0x%08x sinr=%.6f/%.6f cnt=%u/%u)\n",
                            ec->name, comp[c].status, comp[c].output_length, ec->dst_len,
                            got_crc, ec->crc32_out, got_sinr_sum, ec->exp_sinr_sum, got_sinr_cnt, ec->exp_sinr_cnt);
                    c_bad++;
                }
                printf("  Phase 5B %-22s (%uLx%uP qm=%u -> %uB LLR, sinr_cnt=%u): %s\n",
                       ec->name, ec->nof_layers, ec->nof_ports, ec->q_m, ec->dst_len, got_sinr_cnt,
                       c_bad ? "FAIL" : "PASS");
                bad += c_bad;
            }
        }

        // 3c. OP=4 UL_DO_DMRS_CE (2L x 2P Type 1, 8 PRB)
        {
            const struct a10_p5_dmrs_ce_case *dc = &g_p5_dmrs_ce_2x2;
            const uint32_t s_o = 0x01000u;
            const uint32_t d_o = align_up(s_o + dc->src_len + 64u, 64u);
            const uint32_t xlen = align_up(d_o + dc->dst_len + 64u, 32u);
            memset(tx, 0, xlen);
            memset(rx, 0xEE, xlen + GUARD_BYTES);
            struct fec_desc_v1 *dd = (struct fec_desc_v1 *)(tx + desc_off);
            dd->magic      = FEC_DESC_MAGIC;
            dd->version    = FEC_PROTO_VER;
            dd->op_type    = FEC_OP_PUSCH_RX_FE;
            dd->flags      = FEC_FLAG_UL_DO_DMRS_CE;
            dd->cookie     = 0x5B03000000000001ull;
            dd->src_addr   = s_o;
            dd->dst_addr   = d_o;
            dd->src_length = dc->src_len;
            dd->dst_length = dc->dst_len;
            dd->bg         = dc->nof_layers;
            dd->z          = (uint16_t)dc->nof_ports | ((uint16_t)dc->dmrs_cfg << 8);
            dd->e          = dc->nof_prb;
            uint8_t *raw = (uint8_t *)dd;
            memcpy(raw + 80u, &dc->scram_c_init, 4u);
            memcpy(raw + 84u, &dc->pilot_offset, 4u);
            memcpy(raw + 88u, &dc->beta_scale,   4u);
            memcpy(tx + s_o, dc->in_pilots, dc->src_len);
            memset(tx + d_o, 0xCC, dc->dst_len + 32u);

            if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, xlen, 2.0) != 0 ||
                fec_run_batch(desc_off, comp_off, 1u, 0u, 2.0, &st) != 0 ||
                dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, 0ull, g_hp_phys + WR_STAGE_OFF, xlen, 2.0) != 0) {
                return 1;
            }
            const struct fec_comp_v1 *c0 = (const struct fec_comp_v1 *)(rx + comp_off);
            uint32_t got_crc = ieee_crc32(rx + d_o, dc->dst_len);
            float got_nv[4] = {0.0f, 0.0f, 0.0f, 0.0f};
            memcpy(got_nv, ((const uint8_t *)c0) + 28u, 16u);
            int c_bad = 0;
            if ((st & 0x7u) != FEC_STATUS_DONE || c0->status != FEC_COMP_OK ||
                c0->output_length != dc->dst_len || got_crc != dc->crc32_out ||
                memcmp(rx + d_o, dc->out_h_est, dc->dst_len) != 0) {
                fprintf(stderr, "FAIL: %s (st=%u len=%u/%u crc=0x%08x/0x%08x)\n",
                        dc->name, c0->status, c0->output_length, dc->dst_len, got_crc, dc->crc32_out);
                c_bad++;
            }
            for (unsigned p = 0u; p < dc->nof_ports; p++) {
                float d_nv = got_nv[p] - dc->exp_noise_var[p];
                if (d_nv < 0.0f) d_nv = -d_nv;
                if (d_nv > 1e-4f) {
                    fprintf(stderr, "FAIL: %s port %u nvar=%.6g exp=%.6g\n",
                            dc->name, p, got_nv[p], dc->exp_noise_var[p]);
                    c_bad++;
                }
            }
            printf("  Phase 5B %-22s (%uLx%uP %u PRB -> %uB H_est): %s\n",
                   dc->name, dc->nof_layers, dc->nof_ports, dc->nof_prb, dc->dst_len, c_bad ? "FAIL" : "PASS");
            bad += c_bad;
        }
    }

    printf("Phase 5 (5A=%d 5B=%d) Upper-PHY golden verification: %s\n", has_5a, has_5b, bad ? "FAIL" : "PASS");
    return bad ? 1 : 0;
}

static int run_phase5_benchmark(uint32_t staging_bytes, uint32_t batch_sz, uint32_t iters,
                                unsigned *nrd, unsigned *nwr) {
    // Benchmark batched OP=4 UL_DO_EQ (2x2 LMMSE 64QAM, 64 RE/job * batch_sz, or scaled to 51 PRBs = 612 RE/sym)
    const struct a10_p5_ul_do_eq_case *ec = &g_p5_ul_do_eq_cases[1]; // 2x2 LMMSE 64QAM
    const uint32_t src_str  = align_up(ec->src_len, 64u);
    const uint32_t dst_str  = align_up(ec->dst_len, 64u);
    const uint32_t desc_off = 0u;
    const uint32_t comp_off = align_up(desc_off + batch_sz * FEC_DESC_BYTES, 64u);
    const uint32_t src_base = align_up(comp_off + batch_sz * FEC_COMP_BYTES, 64u);
    const uint32_t dst_base = align_up(src_base + batch_sz * src_str, 64u);
    const uint32_t rd_bytes = align_up(src_base + batch_sz * src_str, 32u);
    const uint32_t wr_off   = comp_off;
    const uint32_t wr_end   = align_up(dst_base + batch_sz * dst_str, 32u);
    const uint32_t wr_bytes = wr_end - wr_off;

    if (wr_end > staging_bytes) {
        fprintf(stderr, "ERROR: Phase 5 bench batch=%u requires %u B > staging %u B\n",
                batch_sz, wr_end, staging_bytes);
        return 1;
    }

    uint8_t *tx = g_hp + RD_STAGE_OFF;
    uint8_t *rx = g_hp + WR_STAGE_OFF;
    memset(tx, 0, wr_end);
    for (uint32_t j = 0u; j < batch_sz; j++) {
        memcpy(tx + src_base + j * src_str, ec->in_yh_bytes, ec->src_len);
    }

    double *lat_us = (double *)calloc(iters, sizeof(double));
    if (!lat_us) {
        return 1;
    }
    int fail = 0;
    uint64_t total_hw_cycles = 0ull;
    double bench_t0 = now_sec();
    for (uint32_t it = 0u; it < iters; it++) {
        struct fec_desc_v1 *d = (struct fec_desc_v1 *)(tx + desc_off);
        uint64_t cookie_base = 0x5B99000000000000ull | ((uint64_t)(it + 1u) << 16);
        for (uint32_t j = 0u; j < batch_sz; j++) {
            memset(&d[j], 0, sizeof(d[j]));
            d[j].magic      = FEC_DESC_MAGIC;
            d[j].version    = FEC_PROTO_VER;
            d[j].op_type    = FEC_OP_PUSCH_RX_FE;
            d[j].flags      = FEC_FLAG_UL_DO_EQ;
            d[j].cookie     = cookie_base | j;
            d[j].src_addr   = src_base + j * src_str;
            d[j].dst_addr   = dst_base + j * dst_str;
            d[j].src_length = ec->src_len;
            d[j].dst_length = ec->dst_len;
            d[j].bg         = ec->nof_layers;
            d[j].z          = ec->nof_ports;
            d[j].e          = ec->nof_re;
            d[j].q_m        = ec->q_m;
            d[j].cb_mode    = ec->scram_en;
            uint8_t *raw = (uint8_t *)&d[j];
            memcpy(raw + 80u, &ec->scram_c_init, 4u);
            memcpy(raw + 84u, &ec->scram_offset, 4u);
            memcpy(raw + 88u, &ec->tx_scaling,   4u);
            memcpy(raw + 96u, ec->noise_var,     16u);
        }
        double t0 = now_sec();
        uint32_t st = 0u;
        if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, nrd, g_hp_phys + RD_STAGE_OFF, 0ull, rd_bytes, 2.0) != 0 ||
            fec_run_batch(desc_off, comp_off, batch_sz, 0u, 2.0, &st) != 0 ||
            dma_xfer(DMA_WR_CTL, WR_TBL_OFF, nwr, (uint64_t)wr_off, g_hp_phys + WR_STAGE_OFF + wr_off, wr_bytes, 2.0) != 0) {
            fail = 1;
            break;
        }
        lat_us[it] = (now_sec() - t0) * 1e6;
        total_hw_cycles += bar2_rd32(FEC_CSR_LAST_CYCLES);

        const struct fec_comp_v1 *comp = (const struct fec_comp_v1 *)(rx + comp_off);
        for (uint32_t j = 0u; j < batch_sz; j++) {
            if (comp[j].status != FEC_COMP_OK || comp[j].cookie != (cookie_base | j) ||
                memcmp(rx + dst_base + j * dst_str, ec->out_llrs, ec->dst_len) != 0) {
                fprintf(stderr, "FAIL: Phase 5 bench iter %u job %u mismatch (st=%u)\n", it, j, comp[j].status);
                fail = 1;
                break;
            }
        }
        if (fail) break;
    }
    double bench_dt = now_sec() - bench_t0;
    if (!fail) {
        qsort(lat_us, iters, sizeof(double), cmp_double);
        double total_res  = (double)iters * (double)batch_sz * (double)ec->nof_re;
        double total_llrs = (double)iters * (double)batch_sz * (double)ec->dst_len;
        double total_dma  = (double)iters * (double)(rd_bytes + wr_bytes);
        double avg_cyc    = (double)total_hw_cycles / (double)iters;
        printf("mode=PHASE5_UL_DO_EQ case=%s batch=%u iters=%u (RD=%u B WR=%u B)\n",
               ec->name, batch_sz, iters, rd_bytes, wr_bytes);
        printf("throughput: %.2f MRE/s | %.2f GLLR/s | DMA %.1f MB/s\n",
               (total_res / bench_dt) / 1e6, (total_llrs / bench_dt) / 1e9, (total_dma / bench_dt) / 1e6);
        printf("batch latency (us): min=%.2f  P50=%.2f  P95=%.2f  P99=%.2f  max=%.2f\n",
               lat_us[0], lat_us[(iters * 50u) / 100u], lat_us[(iters * 95u) / 100u],
               lat_us[(iters * 99u) / 100u], lat_us[iters - 1u]);
        printf("hw engine profiler: avg %.1f cycles/batch (%.1f cycles/job, %.2f us/batch @ 250 MHz)\n",
               avg_cyc, avg_cyc / (double)batch_sz, avg_cyc / 250.0);
    }
    free(lat_us);
    return fail;
}

// -----------------------------------------------------------------------------
// Main
// -----------------------------------------------------------------------------
int main(int argc, char **argv) {
    // mode: 0 = loopback, 1 = raw LDPC encode (--encode), 2 = full 38.212 chain (--chain),
    //       3 = AWGN decode (--decode), 4 = dual-DDR4 HARQ IR (--harq), 5 = Phase 5A+5B (--phase5)
    int mode = 1;
    int argi = 1;
    if (argi < argc) {
        if (strcmp(argv[argi], "--encode") == 0) {
            mode = 1;
            argi++;
        } else if (strcmp(argv[argi], "--chain") == 0) {
            mode = 2;
            argi++;
        } else if (strcmp(argv[argi], "--decode") == 0) {
            mode = 3;
            argi++;
        } else if (strcmp(argv[argi], "--harq") == 0) {
            mode = 4;
            argi++;
        } else if (strcmp(argv[argi], "--phase5") == 0) {
            mode = 5;
            argi++;
        } else if (strcmp(argv[argi], "--loopback") == 0) {
            mode = 0;
            argi++;
        }
    }

    const char *bdf   = (argi < argc) ? argv[argi++] : "0002:01:00.0";
    uint32_t def_bsz  = (mode == 3 || mode == 4) ? 4u : ((mode == 5) ? 12u : 16u);
    uint32_t batch_sz = (argi < argc) ? (uint32_t)strtoul(argv[argi++], NULL, 0) : def_bsz;
    uint32_t iters    = (argi < argc) ? (uint32_t)strtoul(argv[argi++], NULL, 0) : 200u;

    if (batch_sz == 0u || batch_sz > 256u || iters == 0u) {
        fprintf(stderr, "Usage: %s [--encode|--chain|--decode|--harq|--phase5|--loopback] [BDF] [batch_size 1..256] [iterations >=1]\n", argv[0]);
        return 1;
    }

    // 1. Qualcomm SC8280XP safety checks
    check_no_iommu(bdf);
    enable_bus_master(bdf);

    size_t s0 = 0, s2 = 0;
    g_bar0 = (volatile uint32_t *)map_bar(bdf, 0, &s0);
    g_bar2 = (volatile uint32_t *)map_bar(bdf, 2, &s2);

    g_hp = (uint8_t *)mmap(NULL, HP_BYTES, PROT_READ | PROT_WRITE,
                           MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB | MAP_LOCKED, -1, 0);
    if (g_hp == MAP_FAILED) {
        perror("mmap hugepage (run: echo 4 > /proc/sys/vm/nr_hugepages)");
        return 1;
    }
    memset(g_hp, 0, HP_BYTES);
    g_hp_phys = virt2phys(g_hp);
    if (virt2phys(g_hp + HP_BYTES - 1u) != g_hp_phys + HP_BYTES - 1u) {
        fprintf(stderr, "ERROR: hugepage is not physically contiguous\n");
        return 1;
    }
    if (g_hp_phys + HP_BYTES > (1ull << 48)) {
        fprintf(stderr, "ERROR: hugepage phys 0x%012" PRIx64 " exceeds 48-bit TXS\n", g_hp_phys);
        return 1;
    }

    // 2. Inspect BAR2 identity, FEC capabilities, and Dual DDR4-2133 HARQ status
    uint32_t sysid   = bar2_rd32(BAR2_SYSID_OFF);
    uint32_t pstat   = bar2_rd32(BAR2_STAT_OFF);
    uint32_t magic   = bar2_rd32(FEC_CSR_MAGIC);
    uint32_t caps    = bar2_rd32(FEC_CSR_CAPABILITIES);
    uint32_t abi_ver = bar2_rd32(FEC_CSR_ABI_VER);
    uint32_t stg_sz  = bar2_rd32(FEC_CSR_STAGING_BYTES);
    uint32_t hstat   = bar2_rd32(FEC_CSR_HARQ_STATUS);
    uint32_t dec_cores = (hstat >> 8) & 0xFFu;

    int legacy_log2_17 = (stg_sz == 131072u) && (((caps >> 8) & 0xFFu) == 17u);
    int has_5a = !legacy_log2_17 && ((caps & FEC_CAP_PHASE5A_BIT) != 0u);
    int has_5b = !legacy_log2_17 && ((caps & FEC_CAP_PHASE5B_BIT) != 0u);

    printf("device %s  BAR0 %zu B  BAR2 %zu B  hugepage phys 0x%012" PRIx64 "\n",
           bdf, s0, s2, g_hp_phys);
    printf("BAR2 sysid=0x%08x pcie_stat=0x%08x  FEC magic=0x%08x abi=%u caps=0x%08x staging=%u B ext_enc=%u ext_dec=%u p5a=%d p5b=%d\n",
           sysid, pstat, magic, abi_ver, caps, stg_sz,
           (caps & FEC_CAP_EXT_ENC_BIT) ? 1u : 0u,
           (caps & FEC_CAP_EXT_DEC_BIT) ? 1u : 0u,
           has_5a, has_5b);
    printf("DDR4 HARQ status=0x%08x  has_harq=%u dec_cores=%u top_cal=%u(fail=%u) bot_cal=%u(fail=%u) scrub_done=%u combine_hits=%u\n",
           hstat, (hstat & FEC_HARQ_CAP_BIT) ? 1u : 0u, dec_cores,
           (hstat & FEC_HARQ_TOP_CAL_OK) ? 1u : 0u, (hstat & FEC_HARQ_TOP_CAL_FAIL) ? 1u : 0u,
           (hstat & FEC_HARQ_BOT_CAL_OK) ? 1u : 0u, (hstat & FEC_HARQ_BOT_CAL_FAIL) ? 1u : 0u,
           (hstat & FEC_HARQ_SCRUB_DONE) ? 1u : 0u, (hstat >> 16) & 0xFFFFu);

    if (magic != FEC_ENGINE_MAGIC || abi_ver != FEC_PROTO_VER) {
        fprintf(stderr, "ERROR: unexpected FEC engine identity (magic=0x%08x abi=%u)\n", magic, abi_ver);
        return 2;
    }
    if ((mode == 1 || mode == 2) && !(caps & FEC_CAP_EXT_ENC_BIT)) {
        fprintf(stderr, "ERROR: --encode/--chain requested but bitstream reports ext_enc=0 (use --loopback)\n");
        return 2;
    }
    if ((mode == 3 || mode == 4) && !(caps & FEC_CAP_EXT_DEC_BIT)) {
        fprintf(stderr, "ERROR: --decode/--harq requested but bitstream reports ext_dec=0\n");
        return 2;
    }
    if (mode == 4 && (!(hstat & FEC_HARQ_CAP_BIT) ||
                      !(hstat & FEC_HARQ_TOP_CAL_OK) || !(hstat & FEC_HARQ_BOT_CAL_OK))) {
        fprintf(stderr, "ERROR: --harq requested but DDR4 HARQ not ready (HARQ_STATUS=0x%08x)\n", hstat);
        return 2;
    }
    if (mode == 5 && !has_5a && !has_5b) {
        fprintf(stderr, "ERROR: --phase5 requested but bitstream reports p5a=0 p5b=0 (caps=0x%08x staging=%u)\n",
                caps, stg_sz);
        return 2;
    }

    bar2_wr32(FEC_CSR_CTRL, ((mode != 0) ? 0u : FEC_CTRL_LOOPBACK_MODE) | FEC_CTRL_SOFT_RESET);

    // 3. Pre-fill safe descriptor tables (never leave 0x0 addresses) and program DMA controllers
    dma_init_safe_table(RD_TBL_OFF, g_hp_phys + RD_STAGE_OFF, 0ull);
    dma_init_safe_table(WR_TBL_OFF, 0ull, g_hp_phys + WR_STAGE_OFF);
    __sync_synchronize();

    unsigned nrd = 0u, nwr = 0u;
    bar0_wr32(DMA_RD_CTL + 0x00u, (uint32_t)((g_hp_phys + RD_TBL_OFF) & 0xFFFFFFFFu));
    bar0_wr32(DMA_RD_CTL + 0x04u, (uint32_t)((g_hp_phys + RD_TBL_OFF) >> 32));
    bar0_wr32(DMA_RD_CTL + 0x0Cu, 0u);
    bar0_wr32(DMA_RD_CTL + 0x08u, EP_RD_DTS_ADDR);
    bar0_wr32(DMA_RD_CTL + 0x14u, NDESC_TBL - 1u);
    bar0_wr32(DMA_RD_CTL + 0x18u, 1u);

    bar0_wr32(DMA_WR_CTL + 0x00u, (uint32_t)((g_hp_phys + WR_TBL_OFF) & 0xFFFFFFFFu));
    bar0_wr32(DMA_WR_CTL + 0x04u, (uint32_t)((g_hp_phys + WR_TBL_OFF) >> 32));
    bar0_wr32(DMA_WR_CTL + 0x0Cu, 0u);
    bar0_wr32(DMA_WR_CTL + 0x08u, EP_WR_DTS_ADDR);
    bar0_wr32(DMA_WR_CTL + 0x14u, NDESC_TBL - 1u);
    bar0_wr32(DMA_WR_CTL + 0x18u, 1u);

    int fail = 0;
    fail |= run_loopback_functional_check(stg_sz, &nrd, &nwr);
    if (mode == 1 || mode == 2) {
        fail |= run_ldpc_golden_check(stg_sz, &nrd, &nwr);
    } else if (mode == 3) {
        if (caps & FEC_CAP_EXT_ENC_BIT) {
            fail |= run_ldpc_golden_check(stg_sz, &nrd, &nwr);
        }
        fail |= run_ldpc_decode_golden_check(stg_sz, &nrd, &nwr);
    } else if (mode == 4) {
        fail |= run_ldpc_decode_golden_check(stg_sz, &nrd, &nwr);
        fail |= run_ddr4_harq_golden_check(stg_sz, &nrd, &nwr);
        // Wrap both Arria 10 DMA descriptor rings cleanly back to index 0 for subsequent runs
        dma_drain_to_zero(DMA_RD_CTL, RD_TBL_OFF, &nrd, g_hp_phys + RD_STAGE_OFF, 0ull);
        dma_drain_to_zero(DMA_WR_CTL, WR_TBL_OFF, &nwr, 0ull, g_hp_phys + WR_STAGE_OFF);
        printf("RESULT %s\n", fail ? "FAIL" : "PASS");
        return fail;
    } else if (mode == 5) {
        fail |= run_phase5_golden_check(stg_sz, has_5a, has_5b, &nrd, &nwr);
        if (!fail && has_5b) {
            fail |= run_phase5_benchmark(stg_sz, batch_sz, iters, &nrd, &nwr);
        }
        // Wrap both Arria 10 DMA descriptor rings cleanly back to index 0 for subsequent runs
        dma_drain_to_zero(DMA_RD_CTL, RD_TBL_OFF, &nrd, g_hp_phys + RD_STAGE_OFF, 0ull);
        dma_drain_to_zero(DMA_WR_CTL, WR_TBL_OFF, &nwr, 0ull, g_hp_phys + WR_STAGE_OFF);
        printf("RESULT %s\n", fail ? "FAIL" : "PASS");
        return fail;
    }

    // 4. Multi-CB BG1 Z=384 Throughput & Latency Benchmark
    //    --encode   : bg1_z384 (RM bypass, 1056 B -> 3168 B)
    //    --chain    : bg1_z384_rv0_qm6_crc (CRC-24B + LDPC + RateMatch + 64QAM Interleave, 1053 B -> 3168 B)
    //    --decode   : dec_bg1_z384_r067_crc (AWGN R=0.67 qm=4 CRC-24B CHECK, 12672 B -> 1056 B)
    //    --loopback : bg1_z384 payload copy benchmark
    const unsigned bench_idx = (mode == 2) ? A10_GOLDEN_IDX_BG1_Z384_CHAIN : A10_GOLDEN_IDX_BG1_Z384_RAW;
    const struct a10_ldpc_golden_case     *ref_cb  = &g_ldpc_golden_cases[bench_idx];
    const struct a10_ldpc_dec_golden_case *ref_dec = &g_ldpc_dec_golden_cases[A10_DEC_GOLDEN_IDX_BG1_Z384_R067];

    const char    *case_name     = (mode == 3) ? ref_dec->name     : ref_cb->name;
    const uint32_t info_bits_cb  = (mode == 3) ? ref_dec->out_bits : ref_cb->info_bits;
    const uint32_t coded_bits_cb = (mode == 3) ? ref_dec->e_bits   : ref_cb->e_bits;
    const uint32_t src_len       = (mode == 3) ? ref_dec->src_len  : ref_cb->src_len;
    const uint32_t dst_len       = (mode == 3) ? ref_dec->dst_len  : ref_cb->dst_len;
    const uint8_t *ref_in        = (mode == 3) ? ref_dec->in_llrs  : ref_cb->in_bytes;
    const uint8_t *ref_out       = (mode == 3) ? ref_dec->out_bytes: ref_cb->out_bytes;
    const uint32_t src_str       = align_up(src_len, 64u);
    const uint32_t dst_str       = align_up(dst_len, 64u);

    const uint32_t desc_off = 0u;
    const uint32_t comp_off = align_up(desc_off + batch_sz * FEC_DESC_BYTES, 64u);
    const uint32_t src_base = align_up(comp_off + batch_sz * FEC_COMP_BYTES, 64u);
    const uint32_t dst_base = align_up(src_base + batch_sz * src_str, 64u);
    const uint32_t rd_bytes = align_up(src_base + batch_sz * src_str, 32u);
    const uint32_t wr_off   = comp_off;
    const uint32_t wr_end   = align_up(dst_base + batch_sz * dst_str, 32u);
    const uint32_t wr_bytes = wr_end - wr_off;

    if (wr_end > stg_sz) {
        fprintf(stderr, "ERROR: batch=%u x %s requires %u B > staging %u B\n",
                batch_sz, case_name, wr_end, stg_sz);
        return 3;
    }

    uint8_t *tx = g_hp + RD_STAGE_OFF;
    uint8_t *rx = g_hp + WR_STAGE_OFF;
    memset(tx, 0, wr_end);
    for (uint32_t j = 0; j < batch_sz; j++) {
        memcpy(tx + src_base + j * src_str, ref_in, src_len);
    }

    double *lat_us = (double *)calloc(iters, sizeof(double));
    if (!lat_us) {
        perror("calloc lat_us");
        return 1;
    }

    uint32_t ctrl_mode = (mode != 0) ? 0u : FEC_CTRL_LOOPBACK_MODE;
    uint64_t ops_before = ((uint64_t)bar2_rd32(FEC_CSR_TOTAL_OPS_HI) << 32) | bar2_rd32(FEC_CSR_TOTAL_OPS_LO);
    uint64_t total_hw_cycles = 0;
    double bench_t0 = now_sec();

    for (uint32_t it = 0; it < iters; it++) {
        struct fec_desc_v1 *d = (struct fec_desc_v1 *)(tx + desc_off);
        uint64_t cookie_base = ((uint64_t)(it + 1u) << 32);
        for (uint32_t j = 0; j < batch_sz; j++) {
            if (mode == 3) {
                fill_valid_dec_desc(&d[j], cookie_base | j,
                                    src_base + j * src_str, dst_base + j * dst_str,
                                    ref_dec, (uint16_t)j);
            } else {
                fill_valid_desc_ex(&d[j], FEC_OP_LDPC_ENCODE, cookie_base | j,
                                   src_base + j * src_str, dst_base + j * dst_str,
                                   ref_cb->bg, ref_cb->z, ref_cb->rv, ref_cb->e_bits,
                                   ref_cb->ncb, ref_cb->n_filler, ref_cb->q_m,
                                   ref_cb->crc_req, (uint16_t)j);
            }
        }

        double t0 = now_sec();
        if (dma_xfer(DMA_RD_CTL, RD_TBL_OFF, &nrd, g_hp_phys + RD_STAGE_OFF, 0ull, rd_bytes, 2.0) != 0) {
            fail = 1;
            break;
        }
        uint32_t st = 0;
        if (fec_run_batch(desc_off, comp_off, batch_sz, ctrl_mode, 2.0, &st) != 0) {
            fail = 1;
            break;
        }
        if (dma_xfer(DMA_WR_CTL, WR_TBL_OFF, &nwr, (uint64_t)wr_off, g_hp_phys + WR_STAGE_OFF + wr_off, wr_bytes, 2.0) != 0) {
            fail = 1;
            break;
        }
        double t1 = now_sec();
        lat_us[it] = (t1 - t0) * 1e6;
        total_hw_cycles += bar2_rd32(FEC_CSR_LAST_CYCLES);

        if ((st & 0x7u) != FEC_STATUS_DONE) {
            fprintf(stderr, "FAIL: iter %u STATUS=0x%08x ERR_CODE=0x%04x\n",
                    it, st, bar2_rd32(FEC_CSR_ERR_CODE));
            fail = 1;
            break;
        }

        const struct fec_comp_v1 *comp = (const struct fec_comp_v1 *)(rx + comp_off);
        for (uint32_t j = 0; j < batch_sz; j++) {
            if (comp[j].magic != FEC_DESC_MAGIC || comp[j].version != FEC_PROTO_VER ||
                comp[j].status != FEC_COMP_OK || comp[j].cookie != (cookie_base | j) ||
                comp[j].output_length != dst_len || comp[j].error_code != 0u) {
                fprintf(stderr, "FAIL: iter %u job %u bad completion (st=%u len=%u)\n",
                        it, j, comp[j].status, comp[j].output_length);
                fail = 1;
                break;
            }
            if (mode == 3 && (comp[j].crc_result != ref_dec->exp_crc_result ||
                              comp[j].actual_iterations != ref_dec->exp_actual_iters)) {
                fprintf(stderr, "FAIL: iter %u job %u decode telemetry mismatch (crc=%u iter=%u)\n",
                        it, j, comp[j].crc_result, comp[j].actual_iterations);
                fail = 1;
                break;
            }
            if (mode != 0) {
                if (memcmp(rx + dst_base + j * dst_str, ref_out, dst_len) != 0) {
                    fprintf(stderr, "FAIL: iter %u job %u %s golden mismatch\n", it, j, case_name);
                    fail = 1;
                    break;
                }
            } else {
                if (memcmp(rx + dst_base + j * dst_str, ref_in, src_len) != 0) {
                    fprintf(stderr, "FAIL: iter %u job %u loopback mismatch\n", it, j);
                    fail = 1;
                    break;
                }
            }
        }
        if (fail) break;
    }

    double bench_dt = now_sec() - bench_t0;
    uint64_t ops_after = ((uint64_t)bar2_rd32(FEC_CSR_TOTAL_OPS_HI) << 32) | bar2_rd32(FEC_CSR_TOTAL_OPS_LO);
    uint64_t expected_ops = (uint64_t)iters * (uint64_t)batch_sz;
    if (!fail && (ops_after - ops_before) != expected_ops) {
        fprintf(stderr, "FAIL: TOTAL_OPS delta %" PRIu64 " != expected %" PRIu64 "\n",
                ops_after - ops_before, expected_ops);
        fail = 1;
    }

    if (!fail) {
        qsort(lat_us, iters, sizeof(double), cmp_double);
        double p50 = lat_us[(iters * 50u) / 100u];
        double p95 = lat_us[(iters * 95u) / 100u];
        double p99 = lat_us[(iters * 99u) / 100u];
        double total_dma_bytes = (double)iters * (double)(rd_bytes + wr_bytes);
        double avg_hw_cycles   = (double)total_hw_cycles / (double)iters;
        double info_gbps       = ((double)expected_ops * (double)info_bits_cb) / bench_dt / 1e9;
        double coded_gbps      = ((double)expected_ops * (double)coded_bits_cb) / bench_dt / 1e9;

        const char *mode_str = (mode == 3) ? "LDPC_DECODE_AWGN" :
                               (mode == 2) ? "FULL_38212_CHAIN" :
                               (mode == 1) ? "LDPC_ENCODE_RAW"  : "LOOPBACK";
        printf("mode=%s case=%s batch=%u iters=%u (in=%u B out=%u B, RD=%u B WR=%u B)\n",
               mode_str, case_name, batch_sz, iters, src_len, dst_len, rd_bytes, wr_bytes);
        printf("throughput: %.2f Gbps info | %.2f Gbps coded | %.1f kops/s | DMA %.1f MB/s\n",
               info_gbps, coded_gbps, ((double)expected_ops / bench_dt) / 1e3,
               (total_dma_bytes / bench_dt) / 1e6);
        printf("batch latency (us): min=%.2f  P50=%.2f  P95=%.2f  P99=%.2f  max=%.2f\n",
               lat_us[0], p50, p95, p99, lat_us[iters - 1u]);
        printf("hw engine profiler: avg %.1f cycles/batch (%.1f cycles/CB, %.2f us/batch @ 250 MHz)\n",
               avg_hw_cycles, avg_hw_cycles / (double)batch_sz, avg_hw_cycles / 250.0);
    }

    free(lat_us);
    // Wrap both Arria 10 DMA descriptor rings cleanly back to index 0 for subsequent runs
    dma_drain_to_zero(DMA_RD_CTL, RD_TBL_OFF, &nrd, g_hp_phys + RD_STAGE_OFF, 0ull);
    dma_drain_to_zero(DMA_WR_CTL, WR_TBL_OFF, &nwr, 0ull, g_hp_phys + WR_STAGE_OFF);
    printf("RESULT %s\n", fail ? "FAIL" : "PASS");
    return fail;
}
