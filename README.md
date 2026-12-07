# nicoBoost-FEC

**5G NR Upper-PHY & LDPC FEC PCIe Hardware Accelerator for Intel/Altera Arria 10 and OCUDU**

`nicoBoost-FEC` is a clean-room SystemVerilog FPGA accelerator, userspace Linux DMA driver, and [OCUDU](https://ocudu.org) 26.04.0 Upper-PHY offload integration targeting the **Microsoft 1768 (Catapult v3 / Longs Peak)** Intel/Altera **Arria 10 (`10AXF40AA` / `10AT115`)** PCIe FPGA card.

It offloads the most compute-intensive 3GPP TS 38.211 / TS 38.212 5G NR Layer-1 operations—including full-range LDPC encode/decode across all 51 lifting sizes, dual-channel 4 GiB DDR4-2133 HARQ incremental redundancy (IR) soft combining, fused downlink scrambling/QAM modulation, uplink MIMO equalization (MRC/LMMSE), Max-Log-MAP soft demapping, descrambling, and optional PDSCH precoding / DMRS channel estimation—over a single 250 MHz PCIe Gen3 x4 DMA-first architecture with **zero commercial/encrypted baseband IP**.

---

## Key Features

- **Full 3GPP TS 38.212 NR LDPC Encode Chain (`OP=1`)**:
  - BG1 (`46×68`) and BG2 (`42×52`) across **all 51 lifting sizes `Z = 2..384`**, optional CRC-24B attachment, filler handling, circular-buffer rate matching, and bit interleaving.
  - **Fused Downlink Scrambling & QAM Modulation (`OP=1 + DL_SCRAM_MOD`)**: 3GPP TS 38.211 §5.2.1 Gold PRG + QPSK / 16QAM / 64QAM / 256QAM `ci8_t` mapper inline with the encoder (zero DSPs, zero CPU rate-matching/modulation overhead).
- **4× Parallel NR LDPC Decode + 4 GiB Dual-Channel DDR4-2133 HARQ IR (`OP=2`)**:
  - Four concurrent `P=64` layered Normalized Min-Sum (`α = 0.75`, `8/10/8` fixed-point, 0 DSPs) decoder cores with early stopping and hardware CRC-24B CHECK/DROP.
  - Shared `harq_ddr4_mgr` striped across dual 72-bit ECC DDR4-2133 channels (`131,072 × 32 KiB` slots = `4 GiB`), featuring an RV0 zero-read fast path, per-slot owner isolation tags, and an 8.19 µs hardware validity scrubber.
- **Batched Uplink MIMO Equalizer, Soft Demapper & Descrambler (`OP=4`)**:
  - Unified 250 MHz FP24 pipeline supporting `1×1 / 1×2 / 1×4` MRC/ZF and `2×2 / 2×4` analytical LMMSE equalization, 5-way post-EQ SINR telemetry, Max-Log-MAP piecewise-linear soft demapping (QPSK–256QAM), and 38.211 Gold descrambling in a single DMA batch per PUSCH slot.
- **Optional Phase 5B Hardware Units (`OP=3`, `OP=4 UL_DO_DMRS_CE`)**:
  - `nr_pdsch_precoder`: 1–2 layers × 1–4 ports `ci8_t -> cbf16_t` complex precoder.
  - `nr_dmrs_ch_est`: TS 38.211 Type 1 LS DMRS pilot despreading, CDM averaging, linear subcarrier interpolation, and noise variance estimation.
- **DMA-First Batched PCIe Architecture**:
  - `altera_pcie_a10_hip` (Avalon-MM with internal DMA descriptor controller, 48-bit TXS addressing, 256-bit @ 250 MHz, 256 KiB dual-port M20K staging RAM).
  - Crash-hardened userspace driver (`liba10fec`) with chained signal DMA ring draining and open-time ring self-healing.
- **Drop-In OCUDU 26.04.0 Integration**:
  - Transparently wraps OCUDU's PDSCH encoder/block processor, PUSCH demodulator, PUSCH TB decoder, and optional precoder / DMRS estimator, selectable via environment variables (`OCUDU_A10_BDF=...`) with automatic pure-software fallback and bit-exact `OCUDU_A10_VERIFY=1` cross-check mode.
- **Complete Offline Golden Models & Self-Checking Testbenches**:
  - Platform-independent Python 3GPP TS 38.212 / TS 38.211 reference models (`software/`), BLER simulator, OCUDU vector regression suite (1,126+ bit-exact vectors), and SystemVerilog simulation suites (`tb/`, `sim/`, `hardware/ms1768-a10/*/tb/`).

---

## System Architecture

```text
+------------------------------------------------------------------------------+
|  Linux Host (ARM64 / x86_64) — OCUDU 26.04.0 + liba10fec (2 MiB Hugepage)   |
|  - pdsch_encoder_a10      (TB-level fused LDPC + RM + Scram + QAM)           |
|  - pusch_demodulator_a10  (Batched MIMO EQ + Soft Demap + Descram)           |
|  - pusch_decoder_a10      (TB-level 4-core LDPC + DDR4 HARQ IR)              |
|  - channel_precoder_a10 / dmrs_pusch_estimator_a10 (opt-in)                  |
+------------------------------------+-----------------------------------------+
                                     | PCIe Gen3 x4 (48-bit DMA, BAR0/BAR2/BAR4)
+------------------------------------v-----------------------------------------+
|  Arria 10 (10AXF40AA) @ 250 MHz coreclkout_hip                               |
|                                                                              |
|   [PCIe HIP + Internal RD/WR DMA] <---> [256 KiB Dual-Port Staging RAM]      |
|                                                 ^                            |
|   [BAR2 CSRs 0x000..0x14C] <---> [fec_avmm_engine (6-slot OoO Dispatcher)]   |
|                                         |                                    |
|        +--------------------------------+-------------------------------+    |
|        |                                |                               |    |
|  [Slot 0: Enc + 5A]            [Slots 1..4: 4x Dec]          [Slot 5: 5B]    |
|  CRC24B -> LDPC Enc            4x (Rate Dematcher            MIMO Equalizer  |
|  -> Rate Match                 + P=64 NMS Decoder            -> Soft Demap   |
|  -> Gold Scram + QAM           + CRC24B Check/Drop)          -> Descrambler  |
|                                         |                    DMRS CE / Prec  |
|                                [harq_ddr4_mgr]                               |
|                                 /           \                                |
|                      [DDR4-2133 TOP]     [DDR4-2133 BOT]                     |
|                      2 GiB (72b ECC)     2 GiB (72b ECC)                     |
+------------------------------------------------------------------------------+
```

---

## Verified Silicon Utilization & Benchmarks

Measured on **Microsoft 1768 Arria 10 (`10AXF40AA`)** compiled with **Quartus Prime Pro 26.3.0** and tested on an ARM64 **Qualcomm SC8280XP** Linux host (`PREEMPT_RT`, PCIe Gen3 x4):

| Metric | Measured Result |
|---|---|
| **FPGA Resource Utilization** | **42% ALM** (`178,063 / 427,200`), **51% M20K** (`1,385 / 2,713`, incl. 256 KiB staging RAM), **4% DSP** (`60 / 1,518`) |
| **PCIe Gen3 x4 DMA Throughput** | `3,044 MB/s` Host → FPGA / `2,945 MB/s` FPGA → Host (48-bit addressing, 0 errors over 4 GiB soak) |
| **OCUDU `pdsch_processor_benchmark`** (`VERIFY=1`, 8 threads) | `1,056.1 Mbps`, `1,536,000` fused CBs, **`compare_mismatch = 0`** |
| **OCUDU `pusch_processor_benchmark`** (`VERIFY=1`, 8 threads, 100 MHz 4P 256QAM) | `8,000` 1/2-layer slots (`3.77B` LLRs) → `1,408,000` LDPC CBs, **`compare_mismatch = 0`**, `fallback_tbs = 0` |
| **Standalone 2×2 LMMSE 64QAM PUSCH Rx FE** (12 OFDM sym) | `41.78 µs` HW / `72.29 µs` end-to-end P50 |
| **Live 5G NR `n78` 20 MHz 2T2R OTA** (USRP B210, commercial 5G UE) | **107 Mbps DL** (113 Mbps MAC peak, 0% BLER) / **28 Mbps UL** (0% BLER, 0 late HARQs) |

---

## Repository Layout

```text
.
├── LICENSE                          # GNU GPLv3 (core RTL, hardware, driver, models)
├── DISCLAIMER.md                    # 3GPP SEP, RF spectrum compliance, and hardware safety notices
├── THIRD_PARTY_NOTICES.md           # OCUDU, 3GPP, and toolchain attributions
├── docs/
│   ├── hardware-setup.md            # MS1768 Arria 10 hardware, JTAG, and Linux host prerequisites
│   ├── fpga-build.md                # Quartus Prime Pro build flow, JTAG volatile load, and RTL sim
│   ├── ocudu-integration.md         # OCUDU 26.04.0 patch installation, env vars, and verification
│   ├── fec-device-abi.md            # Normative 128B descriptor / 64B completion wire ABI
│   ├── ldpc-decoder-spec.md         # Frozen P=64 layered NMS decoder specification & BLER curves
│   └── phase5-upper-phy-spec.md     # Phase 5A/5B FP24 Upper-PHY algorithms & ABI v1.1 extensions
├── rtl/                             # Portable clean-room SystemVerilog 5G NR PHY & FEC IP blocks
├── hardware/ms1768-a10/
│   ├── README.md                    # BAR0/BAR2/BAR4 register map & staging RAM protocol reference
│   ├── pcie_fec/                    # Quartus Prime Pro project, Qsys/QSF generators, top RTL & TB
│   ├── ddr4_harq/                   # Dual-channel DDR4-2133 HARQ manager RTL, TB, and architecture
│   └── host/                        # liba10fec driver, tests, RT tuning script, and OCUDU patch
├── software/                        # Python 3GPP TS 38.212/38.211 golden models, BLER sim, ABI & tests
├── tb/ & sim/                       # Standalone unit testbenches and golden vector generators
├── profiles/ms1768-a10/             # Hardware target profile definition
├── scripts/                         # RTL simulation, table generation, and profile checks
└── tools/ & tests/                  # Offline DMA loopback validation harness
```

---

## Quick Start

### 1. Run Offline Python & Protocol Tests (No Hardware Required)

```bash
python3 -m unittest discover -s software -v
python3 -m unittest discover -s tests -v
python3 -m software.device_demo
```

### 2. Build the FPGA Bitstream & Load Volatile `.sof`

See [docs/fpga-build.md](docs/fpga-build.md) for full details.

```bash
# On a workstation with Quartus Prime Pro 26.3+ installed (QUARTUS_ROOTDIR or PATH configured):
cd hardware/ms1768-a10/pcie_fec
./scripts/build.sh
# Output: output_files/pcie_fec.sof (load via JTAG volatile SRAM only; NEVER overwrite QSPI Flash!)
```

### 3. Build & Run Host Driver Self-Tests on Linux

```bash
cd hardware/ms1768-a10/host
make
./test_liba10fec                                  # Offline driver unit tests (no root/FPGA)

# With MS1768 loaded & enumerated on PCIe (replace BDF with your device):
echo 4 | sudo tee /proc/sys/vm/nr_hugepages
sudo ./a10_fec_dma_test --encode 0002:01:00.0 16 200
sudo ./a10_fec_dma_test --decode 0002:01:00.0 4 200
sudo ./a10_fec_dma_test --harq   0002:01:00.0
sudo ./a10_fec_dma_test --phase5 0002:01:00.0 12 200
```

### 4. Patch & Run OCUDU 26.04.0

See [docs/ocudu-integration.md](docs/ocudu-integration.md) for the complete installation and verification guide.

```bash
./hardware/ms1768-a10/host/ocudu_patch/apply_to_ocudu.sh \
    --ocudu-dir /path/to/ocudu-26.04.0 --build

OCUDU_A10_BDF=0002:01:00.0 /path/to/ocudu-26.04.0/build/apps/gnb/gnb -c gnb.yml
```

---

## Licensing

`nicoBoost-FEC` uses a layered open-source licensing model:

- **Core FPGA RTL, Hardware Designs, Userspace Driver (`liba10fec`), Golden Models, Testbenches, and Build/Simulation Scripts** (`rtl/`, `hardware/ms1768-a10/pcie_fec/`, `hardware/ms1768-a10/ddr4_harq/`, `hardware/ms1768-a10/host/*.{h,c}`, `software/`, `tb/`, `sim/`, `scripts/`, `tools/`, `tests/`): licensed under the **GNU General Public License v3.0 only (`GPL-3.0-only`)**. See [LICENSE](LICENSE).
- **OCUDU Integration Wrappers** (`hardware/ms1768-a10/host/ocudu_patch/`): licensed under the **BSD 3-Clause Open MPI variant (`BSD-3-Clause-Open-MPI`)** to match upstream OCUDU licensing. Note that compiling and distributing OCUDU linked with `liba10fec` creates a combined work governed by `GPL-3.0-only`.
- **Commercial Dual-Licensing**: Organizations requiring proprietary/closed-source integration or commercial bitstream distribution without GPL-3.0 copyleft obligations may inquire about alternative commercial licensing terms via the repository maintainer.

See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for third-party attributions.

---

## Important Legal & Safety Notice

Before building, flashing, or running any RF/5G experiments with this repository, please read **[DISCLAIMER.md](DISCLAIMER.md)** in full. In particular:

1. **No 3GPP Patent License**: No license to any third-party 3GPP Standard Essential Patents (SEPs) is granted.
2. **RF Spectrum Compliance**: Transmitting 5G NR signals (e.g., Band `n78`) over the air without authorization is illegal in most jurisdictions. Conduct all RF testing inside shielded enclosures/cabled attenuators or under an appropriate radio license.
3. **Hardware & DMA Safety**: Always program volatile `.sof` images over JTAG—never overwrite factory QSPI Flash. The userspace DMA driver operates without IOMMU translation on the target BDF and requires careful host configuration.
