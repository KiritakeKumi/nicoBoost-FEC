# OCUDU 26.04.0 Integration & Usage Guide

`nicoBoost-FEC` provides drop-in Upper-PHY & FEC hardware offload wrappers for **[OCUDU](https://ocudu.org) release `26.04.0`**. Hardware acceleration is completely opt-in at runtime via environment variables (`OCUDU_A10_BDF`); when unset, OCUDU runs its unmodified pure-software (NEON / AVX2 / AVX-512 / generic) implementation.

---

## 1. Offload Architecture & Wrapper Inventory

All wrappers live in `hardware/ms1768-a10/host/ocudu_patch/` and link against the userspace PCIe DMA library `hardware/ms1768-a10/host/liba10fec.{h,c}`:

| Layer | Added Source Files | Hardware Acceleration Unlocked |
|---|---|---|
| **Userspace DMA Driver** | `liba10fec.{h,c}` | 48-bit 2 MiB hugepage DMA, 256 KiB staging RAM, ABI v1.1 (`OP=1..4`), BAR2 HARQ telemetry & `HARQ_SCRUB`, signal-safe ring drain & open-time mid-ring self-heal |
| **Fused PDSCH Tx (Phase 4 + 5A)** | `pdsch_encoder_a10.{h,cpp}` | Submits all code blocks of a TB in **one `a10fec_encode_batch()`** (`OP=1 + DL_SCRAM_MOD`), outputting `ci8_t` modulated symbols directly from FPGA (zero CPU rate matching, scrambling, or QAM modulation) |
| **Fused PUSCH Demodulator (Phase 5B)** | `pusch_demodulator_a10.{h,cpp}` | Batches all data OFDM symbols of a PUSCH slot into **one `a10fec_pusch_rx_fe_batch(UL_DO_EQ)`** (1×1/1×2/1×4 MRC + 2×2/2×4 LMMSE equalizer + Max-Log-MAP soft demapper + 38.211 Gold descrambler), preserving DC zeroing, UCI-on-PUSCH `scrambling_seq`, and hardware post-EQ `sinr_dB` |
| **TB-Level PUSCH Decoder (Phase 4)** | `pusch_decoder_a10.{h,cpp}` | Submits all failed CBs of an UL TB in **one `a10fec_decode_batch()`** across all **4× parallel LDPC decode cores**, hardware `nr_rate_dematcher` + `nr_crc24b` (`DROP_24B`), and live **4 GiB dual-channel DDR4-2133 HARQ IR** |
| **PDSCH Precoder (Opt-In 5B)** | `channel_precoder_a10.{h,cpp}` | Optional `OP=3 PDSCH_PRECODE` (`ci8_t -> cbf16_t`, 1–2 layers × 1–4 ports), gated by `OCUDU_A10_PRECODER=1` & `OCUDU_A10_PRECODER_MIN_RE` |
| **PUSCH DMRS Type 1 CE (Opt-In 5B)** | `dmrs_pusch_estimator_a10.{h,cpp}` | Optional `OP=4 UL_DO_DMRS_CE` (Type 1 LS + CDM + linear interpolation + noise variance), gated by `OCUDU_A10_DMRS_CE=1` & `!compensate_cfo` |
| **Per-CB LDPC Wrappers** | `ldpc_encoder_a10.{h,cpp}`, `ldpc_decoder_a10.{h,cpp}` | Per-CB offload wrappers supporting `ldpc_encoder_benchmark` & `ldpc_decoder_benchmark` across all 51 lifting sizes `Z=2..384` (BG1 & BG2) |

---

## 2. Files Patched in OCUDU 26.04.0

`apply_to_ocudu.sh` backs up every modified file to `<file>.orig` once before editing and applies idempotent factory & CMake hooks to these 11 OCUDU files:

1. `lib/phy/upper/channel_coding/ldpc/CMakeLists.txt` — adds `liba10fec.c`, `ldpc_encoder_a10.cpp`, `ldpc_decoder_a10.cpp` (compiled as `-std=gnu11`).
2. `lib/phy/upper/channel_coding/channel_coding_factories.cpp` — wraps SW LDPC encoder/decoder with `create_ldpc_encoder_a10` / `create_ldpc_decoder_a10` when `OCUDU_A10_BDF` is set.
3. `lib/phy/upper/channel_processors/pusch/CMakeLists.txt` — adds `pusch_decoder_a10.cpp`, `pusch_demodulator_a10.cpp`, and links `ocudu_ldpc`.
4. `lib/phy/upper/channel_processors/pusch/processor_factories.cpp` — selects `create_pusch_decoder_a10` when `OCUDU_A10_BDF` is set and `OCUDU_A10_TB_PUSCH != 0`.
5. `lib/phy/upper/channel_processors/pusch/demodulator_factories.cpp` — wraps SW demodulator with `create_pusch_demodulator_a10` when `OCUDU_A10_PUSCH_DEMOD != 0`.
6. `lib/phy/upper/channel_processors/pdsch/CMakeLists.txt` — adds `pdsch_encoder_a10.cpp` and links `ocudu_ldpc`.
7. `lib/phy/upper/channel_processors/pdsch/factories.cpp` — selects `create_pdsch_encoder_a10` and `create_pdsch_block_processor_a10` when `OCUDU_A10_TB_PDSCH != 0`.
8. `lib/phy/generic_functions/precoding/CMakeLists.txt` — adds `channel_precoder_a10.cpp` and links `ocudu_ldpc`.
9. `lib/phy/generic_functions/precoding/precoding_factories.cpp` — wraps SW precoder with `create_channel_precoder_a10` when `OCUDU_A10_PRECODER=1`.
10. `lib/phy/upper/signal_processors/CMakeLists.txt` — adds `pusch/dmrs_pusch_estimator_a10.cpp` and links `ocudu_ldpc`.
11. `lib/phy/upper/signal_processors/pusch/factories.cpp` — wraps SW DMRS estimator with `create_dmrs_pusch_estimator_a10` when `OCUDU_A10_DMRS_CE=1`.

To revert all modifications cleanly at any time, run `./apply_to_ocudu.sh --ocudu-dir /path/to/ocudu --revert`.

---

## 3. Step-by-Step Installation & Build

### Step 1: Obtain and Pre-Configure OCUDU 26.04.0

Follow the official [OCUDU build documentation](https://ocudu.org) to check out release **`26.04.0`** and configure your CMake `build/` directory (with your desired SDR backend, e.g., UHD, and `CMAKE_BUILD_TYPE=Release`).

```bash
git clone https://gitlab.com/ocudu/ocudu.git /opt/ocudu
cd /opt/ocudu
git checkout release_26_04   # or the exact 26.04.0 release tag
cmake -B build -DCMAKE_BUILD_TYPE=Release -DENABLE_UHD=ON
```

### Step 2: Build & Run Standalone Host Self-Tests First

Before running OCUDU, verify the standalone driver and hardware DMA link:

```bash
cd /path/to/nicoBoost-FEC/hardware/ms1768-a10/host
make

# 1. Pure offline driver unit tests (15/15 PASS, no FPGA or root required)
./test_liba10fec

# 2. Reserve 2 MiB hugepages & run live FPGA DMA self-tests (replace BDF as needed)
echo 4 | sudo tee /proc/sys/vm/nr_hugepages
sudo ./a10_fec_dma_test --encode   0002:01:00.0 16 200
sudo ./a10_fec_dma_test --chain    0002:01:00.0 16 200
sudo ./a10_fec_dma_test --decode   0002:01:00.0 4  200
sudo ./a10_fec_dma_test --harq     0002:01:00.0
sudo ./a10_fec_dma_test --phase5   0002:01:00.0 12 200
```

All five tests should finish with `RESULT PASS`.

### Step 3: Apply the Patch & Build OCUDU

```bash
cd /path/to/nicoBoost-FEC/hardware/ms1768-a10/host/ocudu_patch

# Preview changes without modifying OCUDU
./apply_to_ocudu.sh --ocudu-dir /opt/ocudu --dry-run

# Apply patch and compile gnb + unit tests + benchmarks
./apply_to_ocudu.sh --ocudu-dir /opt/ocudu --build
```

---

## 4. Verification Against Live Hardware

Run OCUDU's own unit tests and benchmarks with `OCUDU_A10_VERIFY=1` to cross-check every hardware result against OCUDU's pure-software NEON/AVX reference:

```bash
# Bit-exact PUSCH & PDSCH unit tests
sudo OCUDU_A10_BDF=0002:01:00.0 OCUDU_A10_VERIFY=1 \
    /opt/ocudu/build/tests/unittests/phy/upper/channel_processors/pusch/pusch_processor_unittest

sudo OCUDU_A10_BDF=0002:01:00.0 OCUDU_A10_VERIFY=1 \
    /opt/ocudu/build/tests/unittests/phy/upper/channel_processors/pdsch/pdsch_processor_unittest

# Full-throughput benchmarks with software verification enabled
sudo OCUDU_A10_BDF=0002:01:00.0 OCUDU_A10_VERIFY=1 \
    /opt/ocudu/build/tests/benchmarks/phy/upper/channel_processors/pdsch/pdsch_processor_benchmark

sudo OCUDU_A10_BDF=0002:01:00.0 OCUDU_A10_VERIFY=1 \
    /opt/ocudu/build/tests/benchmarks/phy/upper/channel_processors/pusch/pusch_processor_benchmark
```

Expected: `compare_mismatch=0` across all DL/LDPC tests and `fallback_tbs=0` for supported 1/2-layer PUSCH configurations.

---

## 5. Runtime Environment Variables

| Variable | Default | Description |
|---|---|---|
| `OCUDU_A10_BDF` | *(unset)* | PCIe BDF of the MS1768 Arria 10 card (e.g. `0002:01:00.0`). Unset disables all hardware offload. |
| `OCUDU_A10_HARQ` | `1` *(when DDR4 ready)* | Enable on-board 4 GiB dual-channel DDR4-2133 HARQ IR soft combining (`0` forces host-side fallback). |
| `OCUDU_A10_TB_PUSCH` | `1` | Enable TB-level 4-core batched `pusch_decoder_a10`. |
| `OCUDU_A10_TB_PDSCH` | `1` | Enable TB-level batched `pdsch_encoder_a10` / `pdsch_block_processor_a10`. |
| `OCUDU_A10_PHASE5A` | `1` *(when cap present)* | Enable fused `OP=1 + DL_SCRAM_MOD` (`ci8_t` output) in `pdsch_block_processor_a10`. |
| `OCUDU_A10_PUSCH_DEMOD` | `1` *(when cap present)* | Enable batched `OP=4 UL_DO_EQ` (MIMO EQ + Soft Demap + Descram) in `pusch_demodulator_a10`. |
| `OCUDU_A10_PRECODER` | `0` *(opt-in)* | Enable `OP=3` hardware PDSCH precoding for RE spans `>= OCUDU_A10_PRECODER_MIN_RE`. |
| `OCUDU_A10_PRECODER_MIN_RE` | `256` | Minimum RE span threshold when `OCUDU_A10_PRECODER=1`. |
| `OCUDU_A10_DMRS_CE` | `0` *(opt-in)* | Enable `OP=4 UL_DO_DMRS_CE` when `!compensate_cfo` (disabled by default to preserve SW TA/CFO tracking on live RF). |
| `OCUDU_A10_VERIFY` | `0` | Cross-check FPGA outputs against pure-SW reference at runtime (for debugging/qualification; disable for live real-time gNB). |

---

## 6. Running `gnb` & Real-Time Thread Pinning

> **RF Compliance Reminder:** Only operate an RF front-end (e.g., USRP B210) inside a shielded RF chamber / cabled attenuator network or under a valid radio frequency license. See [DISCLAIMER.md](../DISCLAIMER.md).

Start OCUDU `gnb` with `OCUDU_A10_BDF` exported:

```bash
echo 4 | sudo tee /proc/sys/vm/nr_hugepages
sudo OCUDU_A10_BDF=0002:01:00.0 /opt/ocudu/build/apps/gnb/gnb -c /path/to/gnb.yml
```

On an 8-core ARM64 `PREEMPT_RT` host (such as Qualcomm SC8280XP / Radxa Dragon Q8B with a USB3 USRP B210), you can optionally pin IRQs and real-time gNB threads using the provided reference script (edit CPU core indices to match your host topology):

```bash
sudo ./hardware/ms1768-a10/host/tune_q8b_rt.sh
```

---

## 7. Troubleshooting

- **`Refusing to open ... iommu_group exists`**: The target PCIe device is behind an active IOMMU. Disable IOMMU translation for that slot (e.g., `iommu=pt`) or use a non-IOMMU root port (see [docs/hardware-setup.md](hardware-setup.md#32-iommu--root-permissions)).
- **`MAP_HUGETLB failed` / `ENOMEM`**: Reserve hugepages (`echo 4 | sudo tee /proc/sys/vm/nr_hugepages`).
- **`FEC magic mismatch` / `0xFFFFFFFF` BAR reads**: Confirm the FPGA is loaded with `pcie_fec.sof`, PCIe link is up (`lspci -d 1172:a768 -vv`), and no link-down error occurred without a bus rescan/re-probe.
- **Process crash during active DMA**: `liba10fec` installs chained `SIGABRT`/`SIGSEGV`/`SIGINT`/`SIGTERM` handlers to drain active DMA rings safely, and `a10fec_open()` self-heals mid-ring states on restart. If the card ever enters an unrecoverable PCIe state, remove the PCI device, reload `.sof` via JTAG, and rescan.
