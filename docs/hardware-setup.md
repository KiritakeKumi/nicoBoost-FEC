# Hardware & Host Platform Setup (MS1768 Arria 10)

This guide covers the FPGA hardware, JTAG programming constraints, Linux host requirements, and mandatory Arria 10 engineering rules for `nicoBoost-FEC`.

---

## 1. Supported FPGA Hardware

| Parameter | Specification |
|---|---|
| **Board** | Microsoft 1768 (Catapult v3 / Longs Peak) PCIe Accelerator Card |
| **FPGA Device** | Intel/Altera Arria 10 (`10AXF40AA` build target; `10AT115` silicon, JTAG ID `0x02E060DD`) |
| **PCIe Interface** | Edge-connector PCIe#1 (Gen3 x8 capable; verified Gen3 x4/x8 link, 256-bit @ 250 MHz, 48-bit TXS DMA) |
| **PCIe IDs (Default Dev)** | Vendor `0x1172` (Altera development default), Device `0xA768` (`1172:a768`), SysID `0x1768A768` |
| **On-Board DDR4** | Dual-channel 72-bit (64-bit data + 8-bit ECC) DDR4-2133, `2 GiB × 2 = 4 GiB` aggregate (`266.667 MHz` refclk) |
| **JTAG Interface** | On-board FT232H (`0403:6014`) or external compatible JTAG programmer (e.g., `jtag-mpsse-blaster` / USB-Blaster) |
| **Cooling** | Active airflow is **mandatory** (server card heatsink expects forced airflow; verify thermal stability under load) |

> **CRITICAL — Volatile `.sof` Loading Only (Do Not Overwrite QSPI Flash):**
> Always configure the FPGA into volatile SRAM using a `.sof` file over JTAG. **Never erase or overwrite the on-board QSPI Flash** unless you have verified double backups and full board recovery procedures. Overwriting factory flash can permanently brick the card.

---

## 2. Verified Hardware Baseline

On the MS1768 Arria 10 card with the `pcie_fec` design:

- **PCIe Link**: Clean Gen3 x4 (or x8 on x8 slots) L0 link, Equalization Phase 1–3 complete, `LaneErrStat=0`, zero AER errors.
- **DMA Throughput**: `altera_pcie_a10_hip` (Avalon-MM with internal DMA descriptor controller, 48-bit TXS, 256-bit @ 250 MHz):
  - Host → FPGA (Read DMA): **~3,044 MB/s**
  - FPGA → Host (Write DMA): **~2,945 MB/s**
  - Supports host physical addresses `>= 4 GiB` (verified on 48-bit ARM64/x86_64 memory maps).
- **Dual-Channel DDR4-2133**: Both TOP (`ch0`, `clk_y4` `PIN_J3/K3`) and BOT (`ch1`, `clk_y3` `PIN_AG5/AG6`) channels calibrate cleanly at 2133 MT/s with 8-bit ECC enabled. *(Note: DDR4-2400 is not viable on MS1768; keep `PHY_DDR4_MEM_CLK_FREQ_MHZ = 1066.667`.)*

---

## 3. Linux Host Requirements

`liba10fec` is a Linux userspace PCIe DMA driver tested on both ARM64 (e.g., Qualcomm SC8280XP / Radxa Dragon Q8B running `PREEMPT_RT`) and standard Linux PCIe Root Complexes.

### 3.1 Hugepages (2 MiB)

`liba10fec` allocates one contiguous, `mlock()`-pinned 2 MiB hugepage (`MAP_HUGETLB`) per open handle for DMA descriptor tables and staging transfers. Reserve at least 4 hugepages before running host tests or OCUDU:

```bash
echo 4 | sudo tee /proc/sys/vm/nr_hugepages
grep HugePages_ /proc/meminfo
```

### 3.2 IOMMU & Root Permissions

`liba10fec` translates the 2 MiB hugepage's physical address via `/proc/self/pagemap` and maps PCIe BARs via `/sys/bus/pci/devices/<BDF>/resource{0,2}`. As a safety invariant, **`liba10fec` refuses to open any device that has an active `/sys/bus/pci/devices/<BDF>/iommu_group`** (because raw physical addresses would fault or corrupt DMA under an active IOMMU).

- **Required**:
  - Run as `root` (or with `CAP_SYS_ADMIN` / `CAP_SYS_RAWIO` / `CAP_IPC_LOCK` and sysfs access).
  - Ensure the target PCIe slot/BDF is configured without IOMMU translation (e.g., `iommu=pt` / `intel_iommu=off` / `amd_iommu=off` on x86_64, or a non-IOMMU `dma-coherent` PCIe Root Port on ARM64).
  - `liba10fec` automatically verifies that `hugepage_phys + 2 MiB` fits inside the 48-bit TXS window and enables PCI `COMMAND |= 0x0006` (`Memory Space` + `Bus Master`).

### 3.3 PCIe Removal & Re-Enumeration After Volatile JTAG Load

Because volatile SRAM configuration clears on power cycle / PCIe slot reset and drops the PCIe link while reprogramming:

1. **Before reprogramming `.sof` over JTAG**, cleanly remove the existing PCIe endpoint from Linux so the Root Port does not trigger link-down error recovery:
   ```bash
   echo 1 | sudo tee /sys/bus/pci/devices/<BDF>/remove 2>/dev/null || true
   ```
2. **Program `pcie_fec.sof`** into volatile SRAM via JTAG (see [docs/fpga-build.md](fpga-build.md)).
3. **Re-enumerate the PCIe bus** without rebooting:
   - On standard x86_64 / PCIe systems:
     ```bash
     echo 1 | sudo tee /sys/bus/pci/rescan
     ```
   - On Qualcomm SC8280XP (e.g., Root Port `0002` / `1c20000.pcie`, where warm reboot leaves the root port unbound until the FPGA is loaded):
     ```bash
     echo 1c20000.pcie | sudo tee /sys/bus/platform/drivers_probe
     ```
4. **Verify clean enumeration**:
   ```bash
   lspci -d 1172:a768 -vv | grep -E "LnkSta:|Region|Control:|UESta:|CESta:"
   ```
   Confirm `Speed 8GT/s, Width x4` (or `x8`), BAR0/BAR2/BAR4 assigned, and zero fatal/uncorrectable AER errors.

---

## 4. Mandatory Arria 10 / Quartus Engineering Constraints

If you modify the Platform Designer system (`make_pcie_fec_sys.tcl`) or QSF constraints (`gen_qsf.py`), you **must** preserve these verified MS1768 Arria 10 rules:

1. **`user_txs_addr_width_hwtcl >= 48`**: A 32-bit TXS window truncates host physical addresses `>= 4 GiB` and can trigger fatal bus errors or SoC resets.
2. **Single Shared EMIF `global_reset_n` (Quartus Error 18090)**: TOP and BOT DDR4 EMIFs occupy the same I/O column and must share a single reset bridge (`shared_emif_rst`).
3. **Both EMIFs Must Use `--nodebug` (Quartus Error 19874)**: Disable `DIAG_DDR4_EXPORT_SEQ_AVALON_SLAVE` and `DIAG_DDR4_EX_DESIGN_ISSP_EN`; calibration status and ECC interrupts are exported via BAR2 CSRs instead.
4. **Pin Multiplexing (`AH18` / `leds[1]`)**: `PIN_AH18` shares the Active Serial `DATA0` pin; QSF must retain `RESERVE_DATA0_AFTER_CONFIGURATION "USE AS REGULAR IO"`.
5. **Qsys Reset Recovery Timing**: Keep `AUTO_GLOBAL_REGISTER_CONTROLS OFF` and `GLOBAL_SIGNAL OFF -to "u_sys|rst_controller*|r_sync_rst"` in `gen_qsf.py` for clean `+0.682 ns` Recovery timing and reliable PCIe Gen3 link training.
6. **DMA-First Architecture**: BAR0 is reserved for the Arria 10 HIP internal DMA controllers, BAR2 for 32-bit FEC CSRs/doorbell/telemetry, and all bulk data transfers flow over 256-bit Avalon-MM DMA into the dual-port staging RAM.
