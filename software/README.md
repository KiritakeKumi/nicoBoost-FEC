# Platform-Independent 5G NR Golden Models, ABI & Regression Suite

This directory provides pure-Python, platform-independent golden reference models for every hardware block in `nicoBoost-FEC`, together with the executable ABI serializer and OCUDU 26.04.0 regression vectors.

## Module Overview

- `nr_ldpc_tables.py` — Full 3GPP TS 38.212 BG1/BG2 shift tables across all 51 lifting sizes `Z = 2..384` (8 lifting sets `i_LS = 0..7`).
- `nr_ldpc.py` — Bit-exact 3GPP TS 38.212 CRC-24A/B, code-block segmentation, BG1/BG2 LDPC encoding, circular-buffer rate matching, and bit interleaving (verified **1,126/1,126 zero-mismatch** against OCUDU 26.04.0).
- `nr_ldpc_decoder.py` — Rate dematching, saturating 8-bit HARQ IR soft combiner, and layered Normalized Min-Sum (`α = 0.75`) decoder cross-checked against OCUDU decoder and HARQ vectors.
- `bler_sim.py` — Fixed-point vs. floating-point AWGN BLER and multi-RV HARQ IR simulation harness used to freeze the `8/10/8` hardware decoder architecture (`docs/ldpc-decoder-spec.md`).
- `nr_phy_phase5.py` — Bit-exact Python + FP24 reference models for Phase 5A & 5B: TS 38.211 Gold PRG, QPSK–256QAM `ci8_t` modulator, Max-Log-MAP piecewise-linear soft demapper, 1/2-layer MRC/LMMSE MIMO equalizer, Type 1 DMRS channel estimator, and PDSCH precoder (`docs/phase5-upper-phy-spec.md`).
- `protocol.py` — Executable ABI v1 128-byte descriptor / 64-byte completion serializer matching `rtl/fec_protocol.svh`.
- `device.py`, `mock_pmd.py`, `device_demo.py` — Offline end-to-end encode/decode/HARQ device model and runnable demo.
- `vectors/` & `tools/` — Checked-in OCUDU 26.04.0 regression vectors and vector extraction / cross-check utilities.

## Running Tests

From the repository root:

```bash
python3 -m unittest discover -s software -v
python3 -m software.device_demo
```
