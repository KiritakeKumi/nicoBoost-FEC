# `nicoBoost-FEC` — MS1768 Arria 10 PCIe + DMA-First Batched FEC & Upper-PHY Accelerator (`pcie_fec`)

Target board: **Microsoft 1768 (Catapult v3 / Longs Peak)** — Intel/Altera Arria 10 `10AXF40AA` (`10AT115` silicon, JTAG ID `0x02E060DD`).
Supported hosts: Linux ARM64 (e.g., Qualcomm SC8280XP) and x86_64 with 48-bit physical DMA addressing, no IOMMU on target BDF, and 2 MiB hugepages.

## Directory Layout

- `pcie_fec/` — Quartus Prime Pro 26.3 PCIe#1 + dual-channel DDR4-2133 HARQ + 4× parallel decode + Phase 5 (5A + 5B) Upper-PHY batched accelerator subsystem:
  - `scripts/make_pcie_fec_sys.tcl` — Platform Designer generator (`10AXF40AA`, `altera_pcie_a10_hip` Avalon-MM with DMA, `user_txs_addr_width_hwtcl=48`, 256-bit @ 250 MHz, **256 KiB** dual-port staging RAM, BAR2 `0x100..0x1FF` FEC CSR bridge, 256-bit `fec_ram` bridge, dual 72-bit ECC DDR4-2133 EMIFs `emif_top`/`emif_bot` with `--nodebug` + single shared POR reset `shared_emif_rst` + 512-bit 250 MHz ↔ 266.667 MHz CDC bridges `harq_ch0_bridge`/`harq_ch1_bridge`).
  - `scripts/gen_qsf.py` — Self-contained QSF & `issp_pcie.ip` generator preserving verified MS1768 PCIe#1 + 258 TOP/BOT DDR4-2133 pins (`clk_y4` `J3/K3`, `clk_y3` `AG5/AG6`), `ENABLE_OCT_DONE OFF`, `CRC_ERROR_OPEN_DRAIN ON`, `RESERVE_DATA0_AFTER_CONFIGURATION "USE AS REGULAR IO"` for `leds[1]` (`AH18`), and `AUTO_GLOBAL_REGISTER_CONTROLS OFF` + `GLOBAL_SIGNAL OFF -to "u_sys|rst_controller*|r_sync_rst"`.
  - `scripts/build.ps1` / `scripts/build.sh` — Full Qsys + QSF + Quartus Prime Pro 26.3 compile wrappers.
  - `ms1768_pcie_fec.qpf` / `ms1768_pcie_fec.sdc` — Project and timing constraints (`clk_y4`/`clk_y3` 266.667 MHz EMIF refclks + false paths for EMIF POR/status sync).
  - `rtl/fec_pipe_slices.sv` — Registered Avalon-MM command skid slices (`fec_avmm_cmd_skid`), 2/3-stage 512-bit cross-die EMIF pipes (`fec_avmm_emif_pipe2`/`pipe3`), and 256-bit AXI-Stream skid slice (`fec_axis_skid`) for 250 MHz timing closure.
  - `rtl/fec_avmm_engine.sv` — 250 MHz DMA-first batched FEC + Upper-PHY ABI v1.1 engine (32-bit BAR2 CSR slave, 256-bit staging RAM master, pipelined descriptor validator with extension bytes `80..111` & Completion telemetry bytes `28..43`, concurrent 6-slot out-of-order dispatch & completion drain, loopback/copy mode, DDR4/HARQ status & telemetry CSRs `0x3C..0x4C`, `CTRL[3]` `HARQ_SCRUB`, built-in 250 MHz cycle profiler).
  - `rtl/fec_ldpc_enc_worker.sv` — Pipelined encoder worker bridging `fec_avmm_engine` to `../../../rtl/nr_ldpc_encode_chain.sv` + fused Phase 5A `../../../rtl/nr_qam_modulator.sv` (`OP=1 + DL_SCRAM_MOD=0x04`, native 256-bit @ 250 MHz).
  - `rtl/fec_ldpc_dec_worker.sv` — Pipelined decoder worker bridging `fec_avmm_engine` to `../../../rtl/nr_rate_dematcher.sv` -> logic-register `mid_fifo` -> `../../../rtl/nr_ldpc_decoder_full.sv` (P=64 layered NMS `8/10/8 alpha=0.75`, optional CRC-24B CHECK/DROP, 0 DSPs, live DDR4 HARQ IR combine-in / RV0 fast-path writeback / `HARQ_CONTEXT_CLEAR`).
  - `rtl/fec_phase5_worker.sv` — Dedicated slot-5 Phase 5A/5B worker integrating `../../../rtl/nr_pdsch_precoder.sv` (`OP=3`), `../../../rtl/nr_mimo_equalizer.sv` -> `../../../rtl/nr_qam_demapper.sv` (`OP=4 UL_BYPASS_EQ / UL_DO_EQ` + 5-way SINR telemetry), and `../../../rtl/nr_dmrs_ch_est.sv` (`OP=4 UL_DO_DMRS_CE`).
  - `rtl/fec_unified_worker.sv` — 6-slot multi-core unified dispatcher (1× `fec_ldpc_enc_worker` + `NUM_DEC_CORES=4` parallel `fec_ldpc_dec_worker` + 1× `fec_phase5_worker`) + shared `harq_ddr4_mgr` (131,072 × 32 KiB slots = 4 GiB across TOP ch0 + BOT ch1).
  - `rtl/ms1768_pcie_fec_top.v` / `rtl/pcie_diag.v` — Top-level wrapper integrating `pcie_sys_a`, `fec_avmm_engine` (`STAGING_BYTES=262144`, `HAS_PHASE5A=1`, `HAS_PHASE5B=1`, `HAS_DDR4_HARQ=1`, `NUM_DEC_CORES=4`), `fec_unified_worker`, shared 20-bit EMIF POR counter on `clk_u59`, and `pcie_diag`.
  - `tb/tb_fec_avmm_engine.sv` + `tb/gen_golden_vectors.py` + `tb/gen_phase5_vectors.py` + `run_sim.ps1` — Self-checking RTL testbench (`A10_FEC_AVMM_PASS`).
- `ddr4_harq/` — Standalone dual-channel DDR4-2133 HARQ manager RTL, behavioral dual-EMIF testbench, and architecture specification.
- `host/` — Userspace Linux DMA driver (`liba10fec.{h,c}`), offline tests (`test_liba10fec.c`), hardware DMA verification/benchmark tool (`a10_fec_dma_test.c` + `a10_fec_golden.h`), `Makefile`, OCUDU 26.04.0 patch (`ocudu_patch/`), and `PREEMPT_RT` core-isolation reference script (`tune_q8b_rt.sh`).

---

## PCIe BAR Map (`[1172:a768]`, Gen3 x4/x8, 256-bit @ 250 MHz, 48-bit TXS)

| BAR | Type | Size | Function |
|---|---|---|---|
| **BAR0** | 64-bit prefetchable | 256 MiB window (HIP internal) | Arria 10 HIP internal DMA controllers: Read DMA (`0x000`, Host -> FPGA, EP FIFO `0x01000000`), Write DMA (`0x100`, FPGA -> Host, EP FIFO `0x01002000`) |
| **BAR2** | 32-bit non-prefetchable | 4 KiB | Control & status registers (see table below) |
| **BAR4** | 64-bit prefetchable | 256 KiB (`0x40000`, default for Phase 5; or `64/128 KiB` if configured) | Direct debug/inspection aperture to dual-port 256-bit staging RAM (`ram.s1`) |

### BAR2 Register Map

| BAR2 Offset | Name | Access | Description |
|---|---|---|---|
| `0x000` | `SYSID` | RO | Platform Designer SysID (`0x1768A768`) |
| `0x010` | `LED_PIO` | RW | 8-bit LED output (`leds[7:0]` when `dlup=1`; shows `{fec_err, fec_busy}` when `0`) |
| `0x020` | `STAT_PIO` | RO | `[4:0]` LTSSM, `[9:8]` speed (3=Gen3), `[15:12]` width (4=x4), `[16]` dlup, `[17]` fec_busy, `[18]` fec_err, `[23:20]` port (1), `[24]` DDR4 TOP cal_pass, `[25]` DDR4 TOP cal_fail, `[26]` DDR4 BOT cal_pass, `[27]` DDR4 BOT cal_fail, `[31:28]` build tag (`0x5`) |
| `0x100` | `FEC_MAGIC` | RO | Engine signature: `0x41313046` (`"A10F"`) |
| `0x104` | `FEC_CAPABILITIES` | RO | `[3:0]` ABI_VER (`1`), `[9:4]` features (`bit4=loopback`, `bit5=ext_enc`, `bit6=ext_dec`, `bit7=profiler`, `bit8=phase5a`, `bit9=phase5b`), `[15:8]` `log2(STAGING_BYTES)` (`18` = 256 KiB), `[31:16]` `MAX_BATCH` (`256`) |
| `0x108` | `FEC_CTRL` | RW/W1P | `bit 0`: `START_BATCH` (W1P doorbell); `bit 1`: `SOFT_RESET` (W1P abort & clear FSM); `bit 2`: `LOOPBACK_MODE` (RW); `bit 3`: `HARQ_SCRUB` (W1P invalidate all 131,072 HARQ validity-bitmap slots when idle) |
| `0x10C` | `FEC_STATUS` | RO/W1C | `bit 0`: `BUSY`; `bit 1`: `DONE` (sticky, W1C); `bit 2`: `ERR` (sticky, W1C); `[15:8]`: FSM state |
| `0x110` | `DESC_BASE_OFF` | RW | 32-byte aligned byte offset of 128B ABI v1 descriptor array in staging RAM |
| `0x114` | `COMP_BASE_OFF` | RW | 32-byte aligned byte offset of 64B ABI v1 completion array in staging RAM |
| `0x118` | `BATCH_COUNT` | RW | Number of 128B descriptors to process (`1..MAX_BATCH`) |
| `0x11C` | `COMPLETED_COUNT` | RO | Descriptors completed in current/last batch |
| `0x120` | `TOTAL_OPS_LO` | RO | Monotonic 64-bit completed descriptor counter (bits `[31:0]`) |
| `0x124` | `TOTAL_OPS_HI` | RO | Monotonic 64-bit completed descriptor counter (bits `[63:32]`) |
| `0x128` | `LAST_BATCH_CYCLES` | RO | Hardware profiler: 250 MHz `coreclkout_hip` cycles elapsed for last batch |
| `0x12C` | `ERR_CODE` | RO | Last non-zero 16-bit error code (`0x0001` bad batch cfg, `0x0010` bad magic, `0x0011` bad version, `0x0012` nonzero reserved, `0x0013` bad op_type, `0x0014` bad flags/mode, `0x0015` bad BG/Z/RV/q_m, `0x0016` bad E/Ncb/filler, `0x0017` bad addr/len, `0x0018` staging OOB, `0x0020` worker fail, `0x0021` unsupported) |
| `0x130` | `INVALID_DESC_COUNT` | RO | Monotonic count of rejected ABI v1 descriptors |
| `0x134` | `FEC_ABI_VER` | RO | Direct CSR ABI version (`0x00000001`) |
| `0x138` | `FEC_STAGING_BYTES` | RO | Direct staging RAM capacity in bytes (`262144` = 256 KiB) |
| `0x13C` | `HARQ_DDR4_STATUS` | RO | `[0]` ch0 TOP cal_ok, `[1]` ch0 TOP cal_fail, `[2]` ch1 BOT cal_ok, `[3]` ch1 BOT cal_fail, `[4]` HARQ mgr ready (post-scrub), `[5]` `HAS_DDR4_HARQ` (`1`), `[6]` ch0 ECC irq, `[7]` ch1 ECC irq, `[15:8]` `NUM_DEC_CORES` (`4`), `[31:16]` `harq_combine_hits[15:0]` |
| `0x140` | `HARQ_FAST_PATH_HITS` | RO | Monotonic count of RV0 zero-read HARQ fast-path transactions |
| `0x144` | `HARQ_CH0_BEATS` | RO | TOP DDR4 ch0 512-bit beat counters (`[31:16]` writes, `[15:0]` reads) |
| `0x148` | `HARQ_CH1_BEATS` | RO | BOT DDR4 ch1 512-bit beat counters (`[31:16]` writes, `[15:0]` reads) |
| `0x14C` | `HARQ_ISOLATION_CLEARS` | RO | Monotonic count of `HARQ_CONTEXT_CLEAR` + cross-owner tag-isolation slot clears |

---

## Staging RAM Layout & DMA-First Batched Flow

The dual-port 256-bit M20K staging buffer (`256 KiB` default) connects `pcie.dma_rd_master` + `BAR4` to port `s1` and `pcie.dma_wr_master` + `fec_avmm_engine` (`fec_ram_bridge`) to port `s2`.

```text
Staging RAM (0x00000 .. 0x3FFFF, 256 KiB):
  [DESC_BASE_OFF .. +N*128B)  : N x 128B ABI v1/v1.1 Descriptors (64B-aligned)
  [COMP_BASE_OFF .. +N*64B)   : N x  64B ABI v1/v1.1 Completions (written by FPGA)
  [SRC_BASE      .. +...)     : N x input payloads (each 64B-aligned, src_addr = staging offset)
  [DST_BASE      .. +...)     : N x output payloads (each 64B-aligned, dst_addr = staging offset)
```

1. **Host packs batch** into a contiguous 2 MiB hugepage (descriptors + source payloads).
2. **Read DMA (Host -> FPGA)** via BAR0 `0x000` copies `[DESC .. SRC_END]` into FPGA staging RAM.
3. **Doorbell** via BAR2 writes `DESC_BASE_OFF`, `COMP_BASE_OFF`, `BATCH_COUNT`, and `CTRL = START_BATCH`.
4. **FPGA engine** validates each 128B descriptor against `docs/fec-device-abi.md` / `docs/phase5-upper-phy-spec.md`, dispatches up to 6 concurrent jobs (1× Enc/5A + 4× Dec/HARQ + 1× Phase 5B), and writes 64B completions as workers finish.
5. **Host polls BAR2 `FEC_STATUS`** until `BUSY==0 && (DONE || ERR)`.
6. **Write DMA (FPGA -> Host)** via BAR0 `0x100` copies `[COMP .. DST_END]` back to host hugepage.

For full build, JTAG volatile programming, simulation, and OCUDU integration instructions, see:
- [docs/hardware-setup.md](../../docs/hardware-setup.md)
- [docs/fpga-build.md](../../docs/fpga-build.md)
- [docs/ocudu-integration.md](../../docs/ocudu-integration.md)
