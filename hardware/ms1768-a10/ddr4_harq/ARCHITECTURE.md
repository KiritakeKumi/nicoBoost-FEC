# MS1768 Arria 10 Dual-Channel DDR4-2133 HARQ Context Manager Architecture

- **Document Version**: 1.0 (Track B1 / M3 Design Baseline for Track B3 RTL)
- **Date**: 2026-12-06
- **Target Hardware**: Microsoft 1768 (Catapult v3 / Longs Peak), Arria 10 `10AXF40AA`
- **Reference EMIF Baseline**: Dual-channel 72-bit ECC DDR4-2133 (`--nodebug`, shared `global_reset_n`)
- **Related Specifications**:
  - `docs/a10-platform-baseline.md` (verified dual DDR4-2133 & PCIe Gen3 x4 DMA baseline)
  - `docs/ldpc-decoder-spec.md` (frozen 8-bit HARQ LLR format, `W_harq = 8`, `[-127, +127]`)
  - `docs/ocudu-bbdev-interface.md` (OCUDU external HARQ `HARQ_INCR = 32768`, loopback semantics)
  - `docs/fec-device-abi.md` (ABI v1 `HARQ_COMBINE_IN`, `HARQ_CONTEXT_CLEAR`, `absolute_cb_id`, `harq_id`)
  - `PLAN.md §6.5` (`HARQ-001` – `HARQ-007`) & `§14` (`TBD-007`)

---

## 1. Verified MS1768 Dual-Channel DDR4-2133 Hardware Baseline

Both DDR4 channels (**TOP** and **BOT**) on the MS1768 board have been individually and simultaneously calibrated and verified error-free on hardware (`cal_success=1`, `tg_pass=1`, `tg_fail=0`, `dual_2133`, positive STA slack on Quartus Prime Pro 26.3.0 Build 114).

### 1.1 EMIF IP Geometry and Interface Parameters

Derived directly from the verified `_gen2133_nodbg` IP generation (`upstream_emif_params.txt` & `ed_synth.v`):

| Parameter | Per-Channel Value (TOP / BOT) | Dual-Channel Aggregate | Notes |
|---|---|---|---|
| **DDR4 Speed Grade** | **DDR4-2133** (`1066.667 MHz` mem clk, `tCL=15`, `tWCL=11`) | 2× DDR4-2133 | DDR4-2400 is NOT viable on MS1768 |
| **PLL Reference Clock** | **266.667 MHz LVDS** (`TOP`: `clk_y4` `J3/K3`; `BOT`: `clk_y3` `AG5/AG6`) | 2 independent refclks | `PHY_DDR4_USER_REF_CLK_FREQ_MHZ=266.667` |
| **DQ Bus Width & ECC** | **72-bit** (64-bit user data + 8-bit SECDED ECC) | 144-bit (128b data + 16b ECC) | `CTRL_DDR4_ECC_EN=true`, auto-correction ON |
| **DRAM Organization** | Discrete, 1 Rank, `ROW=15`, `COL=10`, `BA=2`, `BG=1` (8 banks) | 2 channels × 8 banks | `2^(15+10+2+1) × 8 B = 2^31 B` |
| **Usable Capacity** | **2 GiB** (`2,147,483,648` B) | **4 GiB** (`4,294,967,296` B) | ECC parity stored in extra 8 DQ lanes |
| **Avalon-MM Clock (`emif_usr_clk`)** | **266.667 MHz** (`RATE_QUARTER`) | 266.667 MHz per channel | Async CDC to 250 MHz FEC/PCIe core domain |
| **Avalon-MM Data Width** | **512 bits** (`64` bytes / beat) | 1,024 bits/cycle aggregate | `amm_writedata_0[511:0]`, `amm_readdata_0[511:0]` |
| **Avalon-MM Word Address** | **25 bits** (`amm_address_0[24:0]`) | 26 bits logical (1b ch + 25b word) | `2^25 × 64 B = 2 GiB` |
| **Avalon-MM Burst Count** | **7 bits** (`1..64` beats = `64 B .. 4,096 B`) | Up to 4 KiB / burst | `amm_burstcount_0[6:0]` |
| **Avalon-MM Byte Enable** | **64 bits** (`amm_byteenable_0[63:0]`) | Must be `64'hFFFF_FFFF_FFFF_FFFF` | Avoids EMIF internal ECC read-modify-write penalty |
| **Controller Reordering** | Enabled (`CTRL_DDR4_REORDER_EN=true`, `STARVE_LIMIT=10`) | Per channel | Improves bank-group parallelism |
| **Peak Theoretical BW** | **17.067 GB/s** (`266.667 MHz × 64 B`) | **34.133 GB/s** | User data only (excludes ECC) |
| **Sustained Realistic BW** | **~12.0 – 12.8 GB/s** (~70–75% eff. with 4 KiB bursts) | **~24.0 – 25.6 GB/s** | Includes `tREFI=7.8 µs / tRFC=260 ns` & R/W turnaround |

### 1.2 Mandatory Dual-EMIF Same-Column Quartus Rules

Because TOP and BOT EMIFs occupy the same Arria 10 I/O column, the Track B3 RTL wrapper **must** enforce:

1. **Shared Global Reset (Quartus Error 18090)**: Both `u_emif_top` and `u_emif_bot` must receive the **exact same `global_reset_n`** net (originating from a single reset synchronizer/controller). Never AND separate per-EMIF ISSP or independent local resets into `global_reset_n`.
2. **No Dual Debug Interface Export (Quartus Error 19874)**: Both EMIF instances must be generated with `--nodebug` (`DIAG_DDR4_EXPORT_SEQ_AVALON_SLAVE=CAL_DEBUG_EXPORT_MODE_DISABLED`, `DIAG_DDR4_EX_DESIGN_ISSP_EN=false`). Calibration status (`local_cal_success`, `local_cal_fail`), user reset (`emif_usr_reset_n`), and ECC error interrupts (`ctrl_ecc_user_interrupt_0`) are wired directly into BAR2 FEC CSR telemetry registers instead of JTAG Debug Toolkit slaves.
3. **Explicit `altera_syncram` for All Buffers**: All CDC FIFOs (`dcfifo`), 32 KiB staging RAMs, and slot-validity bitmaps inside the HARQ Manager must explicitly instantiate `altera_syncram` (preventing Quartus 26.3 >80 GB synthesis RAM blowup).

---

## 2. Address Mapping, Channel Interleaving, and Capacity Budget (`HARQ-001`, `HARQ-002`, `TBD-007`)

### 2.1 OCUDU 32 KiB Slot Contract

Per `docs/ocudu-bbdev-interface.md §5`, OCUDU addresses external HARQ storage as a flat array of **32 KiB (`32,768` B) slots** indexed by `absolute_cb_id`:

$$\text{harq\_offset} = 32768 \times \text{absolute\_cb\_id}$$

With the frozen 8-bit `int8` HARQ LLR representation (`docs/ldpc-decoder-spec.md §2.1`):
- Maximum 3GPP TS 38.212 circular buffer size is BG1, $Z = 384$:
  $$N_{\text{cb,max}} = 66 \times 384 = 25,344\text{ bytes} = 396\text{ beats} \times 64\text{ B/beat}$$
- One 32 KiB slot holds `512` 64-byte EMIF words (`32,768` B), accommodating $N_{\text{cb,max}}$ with `116` words (`7,424` B) of spare headroom.

### 2.2 Zero-Overhead Dual-Channel Slot Interleaving

To automatically balance multi-CB transport blocks 50/50 across TOP and BOT DDR4 channels and avoid any divider/multiplier in address translation, the HARQ Manager stripes by **`absolute_cb_id[0]`**:

```text
Logical 32 KiB Slot Index: absolute_cb_id[16:0]  (0 .. 131,071)
├── Channel Select:        ch_sel              = absolute_cb_id[0]       (0 = TOP, 1 = BOT)
├── Per-Channel Slot ID:   local_slot_id[15:0] = absolute_cb_id[16:1]    (0 .. 65,535)
└── EMIF 512b Word Addr:   amm_address_0[24:0] = { local_slot_id[15:0], word_offset[8:0] }
```

**Exact Bit-Width Alignment Verification**:
- `word_offset[8:0]` = 9 bits → `512` words × `64` B = **`32,768` B (32 KiB)** per slot.
- `local_slot_id[15:0]` = 16 bits → **`65,536` slots** per channel × 32 KiB = **`2 GiB`** (`2^31` B).
- `16 + 9 = 25` bits = **exact width of `amm_address_0[24:0]`**!
- Consecutive code blocks of a segmented PUSCH transport block (`absolute_cb_id = k, k+1, k+2, ...`) naturally alternate TOP / BOT / TOP / BOT, doubling sustained bandwidth and pairing 1-to-1 with a dual `P = 64` LDPC decoder core topology.

### 2.3 Capacity Budget & Closure Recommendation for `TBD-007`

| Configuration Tier | Concurrent 32 KiB CB Contexts | DDR4 Footprint | OCUDU `harq_buffer_size` (KiB) | Supported gNB Workload |
|---|---:|---:|---:|---|
| Single-channel bringup (TOP only) | 65,536 CBs | 2 GiB (TOP) | `2,097,152` | > 32 UEs × 16 HARQ procs × 100 CBs/TB |
| **Dual-channel production (Recommended)** | **131,072 CBs** | **4 GiB (TOP + BOT)** | **`4,194,304`** | Multi-cell 100 MHz 4×4 MIMO with > 2.5× headroom |

- **Recommended Closure for `TBD-007`**:
  - Allocate the full **4 GiB** dual-channel DDR4-2133 address space as **`131,072` flat 32 KiB HARQ CB slots** (`absolute_cb_id ∈ [0, 131071]`), reporting `harq_buffer_size = 4,194,304` KiB via `rte_bbdev_driver_info` (with a CSR cap register allowing runtime clamping to `65,536` or smaller subsets for testing).
  - Any descriptor presenting `absolute_cb_id >= MAX_HARQ_SLOTS` (when HARQ flags are set) is rejected pre-DMA with ABI v1 `Status::INVALID (1)`.

---

## 3. LLR Packing and 512-Bit Burst Alignment

### 3.1 Circular-Buffer LLR Packing Format

Each 512-bit (`64`-byte) Avalon-MM beat stores **64 consecutive circular-buffer LLRs** in natural byte-addressed little-endian order:

```text
amm_data[511:0] at word_offset w (0 <= w < ceil(N_cb / 64)):
  byte 0  (bits [  7:  0]) = cb[64*w +  0]   (int8, symmetric [-127, +127])
  byte 1  (bits [ 15:  8]) = cb[64*w +  1]
  ...
  byte 63 (bits [511:504]) = cb[64*w + 63]
```

- **Zero bit-packing / unpacking hardware**: directly matches the 256-bit PCIe DMA byte stream (2 PCIe beats = 1 EMIF beat) and the 512-bit staging buffer.
- **Tail beat rule**: When `N_cb % 64 != 0`, unused bytes `[N_cb % 64 .. 63]` of the last beat are written as `8'h00` with **`amm_byteenable_0 = 64'hFFFF_FFFF_FFFF_FFFF`** so the EMIF controller never triggers a slow internal ECC read-modify-write cycle.

### 3.2 DRAM Row-Aligned 4 KiB Burst Scheduling

In the verified MS1768 DDR4 organization (`COL = 10`, 64-bit user DQ), a single DRAM row page is:

$$\text{Row Size} = 2^{10} \text{ cols} \times 8 \text{ B} = 8,192 \text{ B} = 8 \text{ KiB} = 128 \text{ Avalon-MM beats}$$

Every 32 KiB HARQ slot therefore occupies **4 consecutive 8 KiB DRAM pages** (spread across banks/rows depending on EMIF address mapping) and **8 aligned 4 KiB (`64`-beat) sub-blocks**.

The HARQ Burst Engine partitions `num_words = ceil(N_cb / 64)` (max `396` words for BG1 $Z=384$) into:
- `floor(num_words / 64)` full **64-beat (`4 KiB`) bursts** (`amm_burstcount_0 = 7'd64`), each strictly aligned to a 4 KiB boundary so it **never crosses an 8 KiB DRAM row boundary**;
- `1` final remainder burst of `num_words % 64` beats (e.g. `396 = 6 × 64 + 12` beats for BG1 $Z=384$).

---

## 4. Micro-Architecture: RMW Combine Pipeline, Validity Tracking, and Isolation

### 4.1 High-Level Block Diagram

```text
                       250 MHz Core Clock Domain (coreclkout_hip)
┌──────────────────────────────────────────────────────────────────────────────┐
│  Queue / Op Scheduler (ABI v1)                                               │
│   ├─ Slot Scoreboard CAM (16 in-flight slots -> per-CB RAW/WAW hazard lock)  │
│   └─ Slot Validity & Owner Table (altera_syncram: 131K × 8b = 52 M20K)       │
└─────────────────────────┬──────────────────────────────┬─────────────────────┘
                          │                              │
            ┌─────────────▼─────────────┐  ┌─────────────▼─────────────┐
            │   Channel 0 Path (TOP)    │  │   Channel 1 Path (BOT)    │
            │  (even absolute_cb_id)    │  │  (odd  absolute_cb_id)    │
            │                           │  │                           │
            │ 32 KiB Dematch Staging    │  │ 32 KiB Dematch Staging    │
            │   RAM (altera_syncram)    │  │   RAM (altera_syncram)    │
            │            │              │  │            │              │
            │   64× sat8 Combine ALU ◄──┼──┼── 64× sat8 Combine ALU    │
            │     │              │      │  │     │              │      │
            │     ▼              ▼      │  │     ▼              ▼      │
            │ LDPC Core 0   Write FIFO  │  │ LDPC Core 1   Write FIFO  │
            │  (P = 64)    (512b async) │  │  (P = 64)    (512b async) │
            └─────▲──────────────┬──────┘  └─────▲──────────────┬──────┘
                  │ Read FIFO    │               │ Read FIFO    │
          ════════╪══════════════╪═══════════════╪══════════════╪════════ CDC Boundary
                  │ (512b async) │               │ (512b async) │   250 MHz ↔ 266.667 MHz
            ┌─────┴──────────────▼──────┐  ┌─────┴──────────────▼──────┐
            │  TOP EMIF Burst Master    │  │  BOT EMIF Burst Master    │
            │  (266.667 MHz, 64-beat)   │  │  (266.667 MHz, 64-beat)   │
            │  u_emif_top (--nodebug)   │  │  u_emif_bot (--nodebug)   │
            │   2 GiB DDR4-2133 + ECC   │  │   2 GiB DDR4-2133 + ECC   │
            └─────────────▲─────────────┘  └─────────────▲─────────────┘
                          └──────────────┬───────────────┘
                                  Shared global_reset_n
                                 (Quaruts Error 18090 rule)
```

### 4.2 Streaming Read-Modify-Write (Combine-In / Combine-Out) Pipeline

For each decoded code block assigned to channel `ch = absolute_cb_id[0]`:

1. **Pre-Execution Validation & Scoreboard Lock (`HARQ-004`)**:
   - Validate `absolute_cb_id < MAX_HARQ_SLOTS` and check the 16-entry in-flight **Slot Scoreboard CAM**.
   - If another active operation is currently holding the same `absolute_cb_id`, stall dispatch of the second operation until the first commits its combine-out write and releases the lock. Operations targeting *different* `absolute_cb_id`s proceed concurrently with zero blocking.
2. **Slot Validity & Owner Table Lookup (`HARQ-003`, `HARQ-004`, `HARQ-005`)**:
   - On-chip `altera_syncram` table (`131,072` entries × 8 bits = `1 Mbit` = **52 M20K**, dual-port):
     `entry = { valid[0], owner_tag[6:0] }` where `owner_tag = harq_id[6:0]` (or `{queue_id[2:0], harq_id[3:0]}`).
   - **Device / Queue Reset (`HARQ-005`)**: A hardware scrubber sweeps the 52 M20K table (`2,048` words × 64 entries/word = **2,048 cycles = 8.2 µs** at 250 MHz) to clear every `valid` bit to `0`. No 4 GiB DDR4 zero-fill is ever needed on reset, yet post-reset reads can never observe stale DRAM contents!
   - **Clear Semantics (`flags[1] = HARQ_CONTEXT_CLEAR`)**: Immediately sets `valid[slot] = 0` prior to processing AND re-asserts `valid[slot] = 0` upon operation teardown/error (`finally` semantics per `docs/fec-device-abi.md`).
   - **Cross-Process Isolation (`HARQ-004`)**: If `HARQ_COMBINE_IN == 1`, `valid[slot] == 1`, and `owner_tag != expected_tag`, the controller raises a CSR `harq_owner_mismatch_cnt` telemetry counter and treats the slot as invalid/error per policy (preventing silent cross-queue/cross-process soft-buffer corruption).
3. **Zero-Read Fast Path (Initial Transmission RV0)**:
   - When `HARQ_COMBINE_IN == 0` OR `valid[slot] == 0` (including when `HARQ_CONTEXT_CLEAR == 1`):
     - **DDR4 read is completely skipped** (`H_old = 0`).
     - The dematched circular buffer `cb_new` loads directly into the LDPC Decoder APP RAM.
     - Simultaneously (when combine-out is enabled and `HARQ_CONTEXT_CLEAR == 0`), `cb_new` streams to the DDR4 Write FIFO in 64-beat bursts, setting `valid[slot] = 1` and storing `owner_tag` once the write bursts are accepted.
4. **Streaming Combine-In + Combine-Out (Retransmissions RV2/RV3/RV1)**:
   - When `HARQ_COMBINE_IN == 1` and `valid[slot] == 1`:
     - Rate dematcher writes `cb_new[0 .. num_words-1]` into the 32 KiB staging `altera_syncram` (overlapped with issuing the DDR4 64-beat read bursts for `H_old[0 .. num_words-1]`).
     - As each 512-bit beat of `H_old` emerges from the Read CDC FIFO (1 beat/cycle @ 250 MHz = 16 GB/s internal rate), **64 parallel 8-bit signed symmetric-saturating adders** compute:
       `H_comb[k] = sat8(H_old[k] + cb_new[k])` (with filler byte lanes masked to `+127`).
     - Every cycle's 512-bit `H_comb` beat fans out simultaneously to:
       1. **LDPC Decoder APP RAM loader** (sign-extended `8b → 10b` into `V[2Z + idx]`);
       2. **DDR4 Writeback CDC FIFO** (combine-out, writing back to the same `absolute_cb_id` slot in 64-beat bursts, fully overlapped with LDPC decoding iterations!).
   - **Rollback / Non-Convergence Consistency**: On a normal `DECODE_FAILED` (LDPC did not converge within `iteration_limit`), the combined HARQ soft buffer `H_comb` **must remain stored** in DDR4 (this is the entire purpose of HARQ IR combining for the next RV retransmission!). Only on invalid descriptor / DMA fault / explicit `HARQ_CONTEXT_CLEAR` is the slot cleared or prevented from updating.

### 4.3 Internal HARQ Memory Loopback (`DEC-007`)

OCUDU's `bbdev_ldpc_decoder.cpp` uses `INTERNAL_HARQ_MEMORY_LOOPBACK` with `IN_ENABLE` / `OUT_ENABLE` to transfer soft buffers directly between host memory and device HARQ DDR4 without running the LDPC decoder. The HARQ Manager supports this directly via a bypass mux on the Staging Buffer:
- **Host → DDR4 Loopback Write**: PCIe Read DMA streams host bytes into Staging RAM → HARQ Manager writes 64-beat bursts to `absolute_cb_id` → marks `valid[slot] = 1`.
- **DDR4 → Host Loopback Read**: HARQ Manager reads `num_words` from `absolute_cb_id` (returning zeros if `valid[slot] == 0`) → Staging RAM → PCIe Write DMA to `dst_addr`.

---

## 5. Bandwidth, Latency, and Resource Budget (`HARQ-007`)

### 5.1 DDR4 Bandwidth vs Target UL Throughput

System ingress ceiling is bounded by MS1768's verified PCIe Gen3 x4 Read DMA (**`3,044 MB/s`** Host → FPGA = `3.044 GLLR/s` at 1 byte/LLR). Sustained dual-channel DDR4-2133 bandwidth with 4 KiB row-aligned bursts is **`~24.0 GB/s`** (`12.0 GB/s` per channel).

| PUSCH Traffic Profile (PCIe x4 Saturated @ `3.044 GB/s` In) | Effective UL Info Tput | DDR4 Read BW | DDR4 Write BW | Total DDR4 BW | Dual-Channel Utilization (`24.0 GB/s`) | Margin |
|---|---:|---:|---:|---:|---:|---:|
| **Nominal 5G NR** (`R=0.50`, 10% BLER re-TX, zero-read RV0) | 1.52 Gbps | 0.46 GB/s | 4.57 GB/s | **5.03 GB/s** | **21.0%** | **4.8×** |
| **Nominal High-Rate** (`R=0.67`, 10% BLER re-TX, zero-read RV0) | 2.03 Gbps | 0.61 GB/s | 6.09 GB/s | **6.70 GB/s** | **27.9%** | **3.6×** |
| **Stress: 100% Retransmissions** (`R=0.50`, full `N_cb` RMW every CB) | 1.52 Gbps | 4.57 GB/s | 4.57 GB/s | **9.13 GB/s** | **38.0%** | **2.6×** |
| **Extreme Stress: 100% Re-TX High-Rate** (`R=0.917`, full `N_cb` RMW) | 2.79 Gbps | 8.37 GB/s | 8.37 GB/s | **16.74 GB/s** | **69.8%** | **1.4×** |

Even under the artificial extreme corner of 100% retransmissions at $R = 0.917$ saturating PCIe Gen3 x4, dual-channel DDR4-2133 retains **> 30% bandwidth headroom**. Under realistic 5G NR PUSCH (10% BLER), DDR4 utilization stays below **28%**.

### 5.2 Per-CB Latency Decomposition (`BG1 Z=384, N_cb = 25,344 B`)

| Phase | Cycles / Time | Exposed vs Overlapped |
|---|---:|---|
| PCIe Read DMA (`E = 16,896 B` @ 3.04 GB/s) | ~5.55 µs | Pipelined with other CBs |
| Rate Dematching (into 32 KiB staging RAM, 250 MHz) | ~1.06 µs (`264` cyc) | Overlapped with DDR4 read issue |
| DDR4 Combine-In Read (`396` beats @ 12.0 GB/s + ~120 ns EMIF lat) | **~2.23 µs** | **Exposed only on re-TX** (`0 µs` on RV0!) |
| 64× `sat8` Combine + APP RAM Load (`396` cyc @ 250 MHz) | ~1.58 µs | Fully pipelined beat-by-beat with DDR4 Read |
| DDR4 Combine-Out Write (`396` beats @ 12.0 GB/s) | ~2.11 µs | **Fully hidden** behind LDPC decode (`4.3–14.9 µs`) |

### 5.3 On-Chip FPGA Resource Estimate (Dual-Channel HARQ Manager on `10AXF40AA`)

| Submodule | M20K (`altera_syncram`) | ALMs | DSPs | Notes |
|---|---:|---:|---:|---|
| 2× EMIF Soft Logic + Reset/CSR Glue | ~140 | ~16,000 | 0 | Verified in `dual_2133` Quartus 26.3 build |
| 2× Async CDC FIFOs (Rd + Wr, 512b × 128) | 64 | ~2,500 | 0 | 250 MHz ↔ 266.667 MHz (`dcfifo` on `altera_syncram`) |
| Slot Validity & Owner Table (`131K × 8b`) | 52 | ~600 | 0 | 8.2 µs hardware reset scrubber |
| 2× Burst Engines + 64× `sat8` Combine ALUs + Scoreboard | 0 | ~4,500 | 0 | Pure combinational/pipelined int8 add+clamp |
| **Total Dual-Channel HARQ Subsystem** | **~256 M20K (9.4%)** | **~23,600 (5.5%)** | **0** | Staging RAMs accounted in Decoder Core budget |

### 5.4 Combined Full-Accelerator Resource Summary (`10AXF40AA`)

Combining PCIe Gen3 x4 DMA (`pcie_fec`), Track A2 51-Z LDPC Encoder, Dual `P = 64` LDPC Decoders (`docs/ldpc-decoder-spec.md §8.2`), and Dual-Channel DDR4-2133 HARQ Manager:

| Subsystem | ALMs | M20K | DSPs |
|---|---:|---:|---:|
| PCIe Gen3 x4 48-bit DMA + Queue Shell (`pcie_fec`) | ~35,000 | ~160 | 0 |
| Track A2 51-Z LDPC Encoder + CRC24B + RM | ~25,000 | ~120 | 0 |
| 2× `P = 64` LDPC Decoder Cores (Frozen `8/10/8 NMS 0.75`) | ~120,000 | 1,056 | 0 |
| Dual-Channel DDR4-2133 HARQ Context Manager | ~23,600 | ~256 | 0 |
| **Projected Full-System Total** | **~203,600 (47.7%)** | **~1,592 (58.7%)** | **0 (0.0%)** |
| **`10AXF40AA` Available** | **427,200** | **2,713** | **1,518** |

Over **50% ALM** and **40% M20K** margin remains on the single-die `10AXF40AA` for timing closure at 250 MHz (core) / 266.667 MHz (EMIF).

---

## 6. Observability, Error Handling, and Verification Plan (`HARQ-005`, `HARQ-007`)

### 6.1 BAR2 CSR Telemetry Registers (HARQ Subsystem)

| CSR Field | Semantics |
|---|---|
| `HARQ_CAP_SLOTS` | Advertised slot count (`131,072` dual-channel / `65,536` single-channel) |
| `DDR_CAL_STATUS` | `{bot_cal_fail, bot_cal_success, top_cal_fail, top_cal_success, scrub_busy}` |
| `DDR_ECC_ERR_CNT[1:0]` | Saturating counters incremented on `ctrl_ecc_user_interrupt_0` (TOP / BOT) |
| `HARQ_RD_BEATS[1:0]` / `HARQ_WR_BEATS[1:0]` | 64-bit beat counters per channel for live bandwidth measurement (`HARQ-007`) |
| `HARQ_COMBINE_HIT_CNT` / `HARQ_ZERO_READ_CNT` | Retransmission RMW hits vs RV0 zero-read fast-path count |
| `HARQ_OWNER_MISMATCH_CNT` | Cross-queue/cross-process `owner_tag` violation counter (`HARQ-004`) |
| `HARQ_MAX_RD_LAT_CYC[1:0]` | High-water mark of EMIF read latency in 250 MHz cycles (`HARQ-007`) |

### 6.2 Track B3 Verification Checklist

1. **Questa Simulation**:
   - Address-mapping unit test verifying even/odd `absolute_cb_id` striping, 4 KiB burst alignment, `64'hFFFF_FFFF_FFFF_FFFF` byte-enable invariance, and tail zero-padding.
   - RMW combine-in/combine-out bit-exactness against `software/bler_sim.py` and `software/nr_ldpc_decoder.HarqCombiner` across RV0 → RV2 → RV3 → RV1 sequences.
   - Concurrency & hazard test: back-to-back ops on the same `absolute_cb_id` (serialized by scoreboard) interleaved with ops on distinct IDs (parallel across TOP/BOT).
   - Reset & clear test: assert `HARQ_CONTEXT_CLEAR` and device reset; verify 8.2 µs scrubber clears validity and prevents stale readback.
   - Internal loopback test (`DEC-007`): round-trip random 25,344-byte LLR vectors host ↔ DDR4.
2. **MS1768 On-Board Validation (Volatile `.sof` via JTAG)**:
   - Verify dual-EMIF `cal_success=1` on both TOP and BOT with `--nodebug` + shared `global_reset_n` integrated alongside `pcie_fec`.
   - Measure sustained dual-channel HARQ RMW bandwidth and P50/P95/P99 latency under concurrent PUSCH decode traffic on the Linux host, closing `HARQ-007`.
