# Legal, Patent, RF Compliance & Safety Disclaimer

**PLEASE READ THIS DISCLAIMER CAREFULLY BEFORE BUILDING, MODIFYING, OR OPERATING `nicoBoost-FEC`.**

---

## 1. No Warranty & Limitation of Liability

This project (including all RTL, FPGA build scripts, userspace drivers, software models, OCUDU integration patches, and documentation) is provided **"AS IS"**, without warranty of any kind, express or implied, including but not limited to the warranties of merchantability, fitness for a particular purpose, and non-infringement, as further detailed in [LICENSE](LICENSE).

In no event shall the authors or copyright holders be liable for any claim, damages, hardware failure, system crash, data loss, or regulatory liability arising from the use or inability to use this project.

---

## 2. 3GPP Standard Essential Patents (SEPs)

`nicoBoost-FEC` is an independent clean-room implementation of physical-layer algorithms specified in 3GPP technical specifications (including 3GPP TS 38.211 and TS 38.212).

- The open-source licenses applicable to this repository (`GPL-3.0-only` and `BSD-3-Clause-Open-MPI`) grant copyright and contributor patent rights **solely with respect to contributions owned or licensable by the project contributors**.
- **No license, express or implied, is granted to any third-party 3GPP Standard Essential Patents (SEPs) or other third-party intellectual property.**
- Users and commercial distributors are solely responsible for determining whether third-party patent licenses are required for their intended manufacture, use, sale, or distribution.

---

## 3. Radio Frequency (RF) Spectrum & Regulatory Compliance

This project is designed to accelerate a 5G NR base station (`gNB`) physical layer. When paired with an SDR or RF front-end (e.g., USRP B210 operating in Band `n78` or any other cellular band), **unauthorized over-the-air radio transmission is strictly prohibited by law in most jurisdictions** and may cause severe interference to commercial mobile networks and emergency services.

- **You MUST conduct all RF experiments exclusively inside certified RF-shielded enclosures / anechoic chambers, over cabled RF attenuator networks, or within radio spectrum for which you hold a valid license or experimental authorization** from your local telecommunications regulator (e.g., SRRC in China, FCC in the United States, CE/ETSI authorities in Europe, etc.).
- You assume **100% sole legal responsibility** for complying with all applicable radio spectrum, electromagnetic compatibility (EMC), and telecommunications regulations.

---

## 4. Hardware Safety, QSPI Flash & Non-IOMMU DMA Risks

1. **Volatile `.sof` Programming Only (QSPI Flash Risk)**:
   - This project is designed exclusively for **volatile SRAM (`.sof`) programming over JTAG**.
   - **Never erase or overwrite the on-board QSPI Flash** of a Microsoft 1768 (or any other FPGA card) unless you have verified backups and full hardware recovery capability. Flashing incorrect images can permanently render hardware inoperable.
2. **Active Thermal Management**:
   - Server-class FPGA accelerator cards such as the Microsoft 1768 rely on forced airflow. Operating the FPGA under sustained 250 MHz LDPC/Upper-PHY and dual-DDR4 workloads without adequate cooling can cause permanent thermal damage.
3. **Userspace Physical-Memory DMA (No IOMMU)**:
   - `liba10fec` performs PCIe bus-master DMA directly to locked 2 MiB host hugepages via physical addresses (`/proc/self/pagemap`) without IOMMU translation on the target BDF.
   - Misconfiguration, hardware faults, or unauthorized modifications to DMA descriptors can cause host kernel panics, silent memory corruption, or hard machine resets. Do not run on production hosts storing critical data.

---

## 5. Non-Affiliation & Trademark Notice

`nicoBoost-FEC` is an independent open-source project and is **not affiliated with, endorsed by, sponsored by, or officially supported by**:

- Microsoft Corporation (Microsoft 1768, Project Catapult)
- Intel Corporation / Altera Corporation (Arria 10, Quartus Prime, Platform Designer, Questa)
- Qualcomm Incorporated (Snapdragon / SC8280XP)
- National Instruments / Ettus Research (USRP)
- The Linux Foundation / OCUDU Ecosystem Foundation (OCUDU)
- 3GPP / ETSI

All product names, model numbers, logos, and trademarks mentioned in this repository are the property of their respective owners and are used strictly for descriptive hardware/software interoperability identification.

---

## 6. Third-Party EDA Tool Licensing & PCIe IDs

- Building FPGA bitstreams requires your own properly licensed installation of Intel/Altera Quartus Prime Pro. This repository does **not** redistribute Quartus software, vendor-generated IP HDL, or compiled bitstreams (`.sof`).
- The default PCIe Device/Vendor ID (`1172:a768`) uses Altera's standard development Vendor ID (`0x1172`) for laboratory prototyping only. Any commercial or production deployment must use a properly assigned PCI-SIG Vendor ID and Device ID.
