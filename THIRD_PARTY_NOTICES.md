# Third-Party Notices & Attributions

`nicoBoost-FEC` is primarily licensed under the **GNU General Public License v3.0 only (`GPL-3.0-only`)** (see [LICENSE](LICENSE)). Certain components, integration wrappers, and derived numeric tables carry specific attributions or licenses noted below.

---

## 1. OCUDU Integration Wrappers (`BSD-3-Clause-Open-MPI`)

The OCUDU 26.04.0 Upper-PHY wrapper source files in `hardware/ms1768-a10/host/ocudu_patch/` (`*_a10.h`, `*_a10.cpp`) are licensed under the **BSD 3-Clause Open MPI variant (`BSD-3-Clause-Open-MPI`)** to match upstream OCUDU.

- **Upstream Project**: OCUDU (Open Centralized Unit / Distributed Unit), hosted by the OCUDU Ecosystem Foundation / Linux Foundation (<https://ocudu.org>).
- **Upstream License**: `BSD-3-Clause-Open-MPI`.
- **Combined Binary Notice**: Linking `ocudu_patch/` and `liba10fec.{h,c}` (`GPL-3.0-only`) into OCUDU produces a combined binary work whose distribution is governed by `GPL-3.0-only`.

---

## 2. 3GPP TS 38.212 Numeric Base-Graph Tables & Regression Vectors

- `software/nr_ldpc_tables.py` contains the standard 3GPP TS 38.212 Table 5.3.2-1 / 5.3.2-2 / 5.3.2-3 LDPC base-graph shift matrices (BG1 and BG2 across all 51 lifting sizes), mechanically extracted for accuracy from OCUDU 26.04.0 (`BSD-3-Clause-Open-MPI`) via `software/tools/extract_ldpc_tables.py`.
- `software/vectors/ocudu_regression.txt` and `software/vectors/ocudu_decoder_reference.txt` contain test vectors dumped using `software/tools/ocudu_ldpc_vectors.cpp` against OCUDU 26.04.0 for bit-exact interoperability verification.

---

## 3. 3GPP Technical Specifications

Algorithmic specifications implemented in clean-room RTL and Python reference models correspond to publicly available 3GPP specifications:

- **3GPP TS 38.211**: NR Physical channels and modulation (Gold sequence PRG, QPSK/16/64/256QAM constellations, Type 1 DMRS).
- **3GPP TS 38.212**: NR Multiplexing and channel coding (CRC-24A/B, code-block segmentation, LDPC BG1/BG2 coding, circular-buffer rate matching, bit interleaving).

3GPP specifications are copyright of the 3GPP Organizational Partners (ARIB, ATIS, CCSA, ETSI, TSDSI, TTA, TTC). No 3GPP specification text or figures are redistributed in this repository.

---

## 4. Intel / Altera Quartus Prime Pro & Platform Designer

`hardware/ms1768-a10/pcie_fec/scripts/make_pcie_fec_sys.tcl`, `hardware/ms1768-a10/ddr4_harq/scripts/make_ddr4_harq_emif.tcl`, and `hardware/ms1768-a10/pcie_fec/scripts/gen_qsf.py` invoke standard Intel/Altera Platform Designer IP components (`altera_pcie_a10_hip`, `altera_emif`, `altera_avalon_onchip_memory2`, `altera_in_system_sources_probes`, etc.) locally at build time inside the user's own licensed Quartus Prime Pro environment. No vendor-generated IP RTL or bitstreams are distributed in this repository.
