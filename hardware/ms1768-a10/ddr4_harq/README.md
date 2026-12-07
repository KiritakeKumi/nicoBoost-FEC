# MS1768 Arria 10 Dual-Channel DDR4-2133 HARQ Context Manager (Track 3A)

This directory contains the Track 3A RTL, self-checking dual-DDR4 verification suite, and Platform Designer EMIF integration script implementing the architecture frozen in [`ARCHITECTURE.md`](./ARCHITECTURE.md).

## Directory Contents

| File | Description |
|---|---|
| [`ARCHITECTURE.md`](./ARCHITECTURE.md) | Frozen dual-channel DDR4-2133 HARQ architecture, address mapping, and bandwidth/resource budgets. |
| [`rtl/harq_ddr4_mgr.sv`](./rtl/harq_ddr4_mgr.sv) | Synthesizable 250 MHz Dual-Channel DDR4-2133 HARQ Context Manager (`131,072 × 32 KiB` slots = `4 GiB`, 0 DSPs, clean 1R/1W M20K RAMs). |
| [`tb/tb_harq_ddr4_mgr.sv`](./tb/tb_harq_ddr4_mgr.sv) | Self-checking testbench with dual behavioral 512-bit Avalon-MM DDR4-2133 EMIF slaves (variable latency, random `waitrequest`, strict ECC byte-enable & 8 KiB row-boundary assertions) plus live RTL `nr_rate_dematcher` coupling. |
| [`run_sim.ps1`](./run_sim.ps1) | One-command Vivado XSim (or Questa fallback) regression runner (`HARQ_DDR4_MGR_PASS`). |
| [`scripts/make_ddr4_harq_emif.tcl`](./scripts/make_ddr4_harq_emif.tcl) | Quartus Pro 26.3 `qsys-script` reference generating the dual `--nodebug` DDR4-2133 EMIF subsystem with shared `global_reset_n` and 250 MHz ↔ 266.667 MHz 512-bit CDC bridges. |

## Key Design Properties (`rtl/harq_ddr4_mgr.sv`)

- **Zero-Logic Dual-Channel Striping**:
  - `ch = absolute_cb_id[0]` (`0` = TOP / `ch0`, `1` = BOT / `ch1`)
  - `amm_address[24:0] = {absolute_cb_id[16:1], word_offset[8:0]}` (`65,536` slots/ch × `512` words × `64 B` = `2 GiB/ch`, `4 GiB` aggregate)
- **ECC-Clean 4 KiB Bursts**:
  - Row-aligned bursts (`burstcount <= 64` words = `4 KiB`, never crossing `8 KiB` DDR4 page boundaries).
  - `amm_byteenable` is permanently `64'hFFFF_FFFF_FFFF_FFFF`, with unused tail bytes `>= n_llrs` zero-padded, eliminating EMIF internal ECC read-modify-write penalties.
- **256-bit ↔ 512-bit Streaming LLR Interface**:
  - Connects directly to `rtl/nr_rate_dematcher.sv` (`harq_in_*` / `harq_out_*`, 32 signed `int8` LLRs/beat) with store-and-forward 128-entry 512-bit burst FIFOs ensuring bubble-free EMIF bursts and zero read-FIFO overflow under arbitrary backpressure.
- **On-Chip Validity & Owner Isolation (`HARQ-003` / `HARQ-004` / `HARQ-005`)**:
  - **Validity Bitmap**: `2,048 × 64` bits (`131,072` slots, **8 M20K**). Hardware reset and `OP_SCRUB_ALL` clear all 131,072 slots in **2,048 cycles (8.19 µs @ 250 MHz)**.
  - **Owner Tag RAM**: `131,072 × 8` bits (`harq_id[7:0]`, **52 M20K**). Prevents cross-queue / cross-process soft-buffer leakage; tag mismatches invalidate the slot, increment `isolation_clears`, and skip DDR4 reads.
  - **RV0 Zero-Read Fast Path**: When `!valid` or `!flags_combine_in`, DDR4 read is skipped (`slot_was_valid = 0`, `rd_beats` unchanged), eliminating 50% of DDR4 traffic on initial transmissions.
- **Built-in Telemetry Counters**:
  - `rd_beats`, `wr_beats`, `ch0_rd_beats`, `ch1_rd_beats`, `ch0_wr_beats`, `ch1_wr_beats`, `fast_path_hits`, `combine_hits`, `isolation_clears`.

## Estimated Arria 10 (`10AXF40AA`) Footprint (`harq_ddr4_mgr.sv` Standalone)

| Sub-Block | M20K (`512×40` / `2048×10`) | ALMs | DSPs |
|---|---:|---:|---:|
| Validity Bitmap (`2,048 × 64b`, 1R/1W) | 8 | ~150 | 0 |
| Owner Tag RAM (`131,072 × 8b`, 1R/1W) | 52 | ~250 | 0 |
| Read Burst FIFO (`128 × 512b`, 1R/1W) | 16 | ~450 | 0 |
| Write Burst FIFO (`128 × 512b`, 1R/1W) | 16 | ~450 | 0 |
| Dual-Ch Avalon-MM Masters, 256b↔512b Pack/Unpack, FSM & Counters | 0 | ~1,400 | 0 |
| **Total `harq_ddr4_mgr` Core** | **92 M20K (3.4%)** | **~2,700 (0.6%)** | **0 (0.0%)** |

*(When paired with the two `--nodebug` DDR4-2133 EMIF instances and two 512-bit 250 MHz ↔ 266.667 MHz CDC bridges in `make_ddr4_harq_emif.tcl`, total dual-channel DDR4 HARQ subsystem utilization remains ~296 M20K / ~10.9% and ~21K ALMs / ~5.0%, with 0 DSPs.)*

## Running Simulation

```powershell
powershell -ExecutionPolicy Bypass -File .\hardware\ms1768-a10\ddr4_harq\run_sim.ps1
```

Expected result: **0 warnings, 0 errors**, printing `HARQ_DDR4_MGR_PASS` after verifying:
1. Full 131,072-slot hardware reset scrub (`2,048` cycles = `8.19 µs`) and zero-read RV0 fast path (`rd_beats == 0`).
2. Full `25,344`-byte (`BG1 Z=384`, `396` EMIF beats = `6×64 + 12`) write/readback across EVEN (`ch0` TOP) and ODD (`ch1` BOT) slots.
3. Odd stream-beat count (`n_llrs = 990`, 31 stream beats / 16 EMIF words) and tail zero-padding invariance.
4. Live RTL-to-RTL `nr_rate_dematcher` ↔ `harq_ddr4_mgr` multi-RV HARQ IR combining (`RV0 → RV2 → RV3`, bit-exact saturating `sat8` + filler `+127`).
5. Cross-owner (`harq_id`) isolation, `OP_CLEAR_SLOT`, `flags_clear_ctx`, `OP_SCRUB_ALL`, and invalid `n_llrs` deterministic `job_err`.
6. Heavy backpressure stress with simultaneous random EMIF `waitrequest` and 256-bit stream throttling on both channels.

## Phase 3B Hardware Integration Notes

When integrating `ddr4_harq_emif.qsys` + `harq_ddr4_mgr.sv` into `hardware/ms1768-a10/pcie_fec/`:
1. Run `qsys-script --script=scripts/make_ddr4_harq_emif.tcl` and `qsys-generate ddr4_harq_emif.qsys --synthesis=VERILOG`.
2. Connect `harq_ddr4_mgr` `ch0_amm_*` / `ch1_amm_*` directly to `ddr4_harq_emif`'s 250 MHz `ch0_amm` / `ch1_amm` slave ports (shifting 25-bit word addresses left by 6 bits: `{chX_amm_address, 6'b0}`).
3. Drive `global_reset_n` from ONE single power-on / host-reset synchronizer shared by both TOP and BOT EMIFs (mandatory Quartus Error 18090 rule).
4. Use the verified `emif_top_*`, `emif_bot_*`, `clk_y4` (`J3/K3`), and `clk_y3` (`AG5/AG6`) pin assignments generated by `hardware/ms1768-a10/pcie_fec/scripts/gen_qsf.py`.
5. Wire `top_status`, `bot_status`, `top_ecc_irq`, `bot_ecc_irq`, and `harq_ddr4_mgr` telemetry outputs into BAR2 FEC CSRs (`ARCHITECTURE.md §6.1`).
