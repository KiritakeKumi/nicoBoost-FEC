# FPGA Build, Simulation & Programming Guide

This guide explains how to simulate the RTL, build the `pcie_fec.sof` bitstream in Quartus Prime Pro, and load it onto the MS1768 Arria 10 card.

---

## 1. Prerequisites

### For FPGA Bitstream Synthesis
- **Intel/Altera Quartus Prime Pro Edition 26.3.0** (or compatible Pro release with Arria 10 device support)
- **Valid Quartus Prime Pro license** configured via your `LM_LICENSE_FILE` environment variable (or Quartus GUI settings)
- **Python 3.9+** (used by `scripts/gen_qsf.py` to generate `pcie_fec.qsf` and `ip/issp_pcie/issp_pcie.ip`)
- Recommended build host: 32+ GiB RAM, 8+ CPU threads

> **Why `.qsys`, `.qsf`, and `.sof` files are not checked into Git:**
> Generated Platform Designer files and compiled bitstreams are subject to Altera/Intel EDA tool license restrictions and are cleanly regenerated locally from `scripts/make_pcie_fec_sys.tcl` and `scripts/gen_qsf.py`.

### For Offline RTL Simulation & Golden-Model Tests
- **Python 3.9+** with `numpy` (for `software/bler_sim.py` and decoder vector generation)
- One of the following SystemVerilog simulators on `PATH` (or pointed to via environment variables):
  - **Questa / ModelSim** (`vlog` / `vsim`, or set `QUESTA_BIN` / `QUARTUS_ROOTDIR`)
  - **XSim** (`xvlog` / `xelab` / `xsim`, or set `XILINX_VIVADO`)
  - **Verilator** (lint check in `pcie_fec/run_sim.ps1`)

---

## 2. Building the Bitstream (`pcie_fec.sof`)

Ensure Quartus and Platform Designer (`quartus_sh`, `qsys-script`, `qsys-generate`) are on your `PATH`, or export `QUARTUS_ROOTDIR` pointing to your Quartus installation directory (e.g., `/opt/intelFPGA_pro/26.3/quartus` or `C:\altera_pro\26.3\quartus`).

### Option A: Windows PowerShell

```powershell
cd hardware\ms1768-a10\pcie_fec

# Optional: validate Platform Designer IP generation only (fast)
.\scripts\build.ps1 -QsysOnly

# Full compile -> output_files\pcie_fec.sof (256 KiB staging RAM, Phase 5A+5B + 4x Dec + Dual DDR4 HARQ)
.\scripts\build.ps1
```

### Option B: Linux / Git Bash / MSYS2

```bash
cd hardware/ms1768-a10/pcie_fec

# Optional: validate Platform Designer IP generation only
./scripts/build.sh --qsys-only

# Full compile -> output_files/pcie_fec.sof
./scripts/build.sh
```

The build flow performs four automated steps:
1. `python scripts/gen_qsf.py` — creates initial `pcie_fec.qsf` and `ip/issp_pcie/issp_pcie.ip`.
2. `qsys-script --script=scripts/make_pcie_fec_sys.tcl` — builds `pcie_sys_a.qsys` (Arria 10 PCIe HIP + 48-bit DMA + 256 KiB staging RAM + dual `--nodebug` DDR4-2133 EMIFs + 512-bit CDC bridges + BAR2 CSR bridge).
3. `qsys-generate pcie_sys_a.qsys --synthesis=VERILOG` — generates synthesis HDL, followed by a second `gen_qsf.py` pass to register generated IP files.
4. `quartus_sh --flow compile ms1768_pcie_fec -c pcie_fec` — compiles the full design and writes `output_files/pcie_fec.sof` and `build_pcie_fec.log`.

### Build Parameters
- `STAGING_BYTES`: default `262144` (256 KiB, required for full 20 MHz 2R PUSCH slot batching in Phase 5). Valid values: `65536`, `131072`, `262144`.
- `DEVID`: default `0xA768` (paired with Altera dev Vendor ID `0x1172`).

---

## 3. Programming Volatile `.sof` via JTAG

> **WARNING:** Never write to QSPI Flash. Load only volatile `.sof` images to JTAG chain device `@1`.

1. On the Linux PCIe host, remove the previous endpoint instance if currently enumerated:
   ```bash
   echo 1 | sudo tee /sys/bus/pci/devices/<BDF>/remove 2>/dev/null || true
   ```
2. On the JTAG workstation, verify the JTAG chain (`jtagconfig`) and load the `.sof`:
   ```bash
   jtagconfig
   quartus_pgm -m jtag -o "p;hardware/ms1768-a10/pcie_fec/output_files/pcie_fec.sof@1"
   ```
3. On the Linux PCIe host, rescan PCIe (or re-probe the root port on ARM64; see [docs/hardware-setup.md](hardware-setup.md#33-pcie-removal--re-enumeration-after-volatile-jtag-load)) and verify:
   ```bash
   lspci -d 1172:a768 -vv | grep -E "LnkSta:|Region|Control:"
   ```

---

## 4. Running Offline Verification & RTL Simulations

### Python Golden Models & Offline DMA Harness

From the repository root:

```bash
python3 -m unittest discover -s software -v
python3 -m unittest discover -s tests -v
python3 -m software.device_demo
```

### RTL Simulation Suites (PowerShell)

Ensure your SystemVerilog simulator (`vlog`/`vsim` or `xvlog`/`xsim`) is on `PATH` (or set `QUESTA_BIN` / `QUARTUS_ROOTDIR` / `XILINX_VIVADO`):

```powershell
# 1. Hardware profile sanity check
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\check_profiles.ps1

# 2. ABI protocol shell & Python/SV consistency check (prints PASS)
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\check_fec_queue.ps1

# 3. Full-Z (all 51 Z, BG1 & BG2) LDPC encoder RTL check
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\check_nr_ldpc_full.ps1

# 4. Full 38.212 encode chain (CRC24B + LDPC + Rate Matcher + Interleaver)
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\check_nr_ldpc_encode_chain.ps1

# 5. Full-Z P=64 layered NMS decoder + rate dematcher
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\check_nr_ldpc_decoder_full.ps1

# 6. Phase 5A (Gold PRG + QAM Modulator + Soft Demapper) & Phase 5B (FP24 MIMO EQ + DMRS CE + Precoder)
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\check_nr_phase5a.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\check_nr_phase5b.ps1

# 7. Dual-channel DDR4-2133 HARQ manager + live rate dematcher coupling (prints HARQ_DDR4_MGR_PASS)
powershell -NoProfile -ExecutionPolicy Bypass -File hardware\ms1768-a10\ddr4_harq\run_sim.ps1

# 8. Integrated Avalon-MM FEC + Upper-PHY engine (loopback, 11 enc, 5 dec, 4x parallel, DDR4 HARQ, 7 Phase 5 golden jobs; prints A10_FEC_AVMM_PASS)
powershell -NoProfile -ExecutionPolicy Bypass -File hardware\ms1768-a10\pcie_fec\run_sim.ps1
```
