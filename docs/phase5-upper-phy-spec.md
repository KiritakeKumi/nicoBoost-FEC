# `nicoBoost-FEC` Phase 5 Specification — Fused Upper-PHY Offload (Plan A: 5A + 5B)

Status: **FROZEN FOR PHASE 5 RTL & OCUDU IMPLEMENTATION** (2026-12-07)
Target Silicon: Microsoft 1768 Arria 10 (`10AXF40AA` / `10AT115`, 250 MHz `coreclkout_hip`)

---

## 1. Scope & Clean-Room Design Principles

Phase 5 extends `nicoBoost-FEC` from a 3GPP TS 38.212 LDPC/HARQ accelerator into a
**Fused PUSCH Rx / PDSCH Tx Upper-PHY inline accelerator** harnessing Arria 10's
1,518 hardened 18×18/27×27 DSP blocks while maintaining 100% backward compatibility
with ABI v1 (`OP_LDPC_ENCODE = 1`, `OP_LDPC_DECODE = 2`) and zero commercial/vendor IP:

- **Phase 5A (Modulation / Soft Demapping + TS 38.211 Gold Scrambling)**:
  - **DL**: Fused `38.211 Gold Scrambler + QPSK/16/64/256QAM ci8_t Mapper` appended to
    `nr_ldpc_encode_chain` (`OP_LDPC_ENCODE` with `FEC_FLAG_DL_SCRAM_MOD = 0x04`).
  - **UL**: Streaming `Max-Log-MAP Piecewise-Linear QPSK/16/64/256QAM Soft Demapper +
    38.211 Gold Descrambler` (standalone `FEC_FLAG_UL_BYPASS_EQ = 0x08` or fused with 5B).
- **Phase 5B (Hardened-DSP MIMO Equalizer, DMRS Channel Estimator, & PDSCH Precoder)**:
  - **UL Equalizer (`nr_mimo_equalizer.sv`)**: 1-layer `1×1/1×2/1×4` MRC/ZF and 2-layer
    `2×2/2×4` analytical LMMSE MIMO equalizer streaming at 1 RE/cycle @ 250 MHz directly
    into the 5A soft demapper & descrambler (`OP_PUSCH_RX_FE = 4`, `FEC_FLAG_UL_DO_EQ = 0x10`).
  - **UL DMRS CE (`nr_dmrs_ch_est.sv`)**: TS 38.211 Type 1 LS pilot despreading, 2-RE CDM/OCC
    averaging, frequency-domain linear interpolation across `12 * nof_prb` subcarriers, and
    per-port noise variance estimation (`OP_PUSCH_RX_FE = 4`, `FEC_FLAG_UL_DO_DMRS_CE = 0x20`).
  - **DL Precoder (`nr_pdsch_precoder.sv`)**: 1–2 layer × 1–4 port `ci8_t -> cbf16_t`
    complex precoding (`OP_PDSCH_PRECODE = 3`).
- **Staging RAM Upgrade**: `128 KiB -> 256 KiB` (`+64 M20K`, total ~55% M20K), enabling
  an entire 20 MHz 2R PUSCH slot (`Y + H + LLR`) in a single PCIe Gen3 x4 DMA batch.

All algorithms follow clean-room textbook methods matching OCUDU 26.04.0 (`BSD-3-Clause-Open-MPI`).

---

## 2. Unified Hardware Floating-Point Format: FP24 (`rtl/nr_fp24_ops.sv`)

- Bit layout (`logic [23:0]`): `{sign[23], exp[22:15], mant[14:0]}` (IEEE-754 FP32 exponent
  bias `127`, 16-bit significand `{1'b1, mant[14:0]}`, subnormals flushed to zero,
  `exp == 8'hFF` denotes inf/NaN).
- Exact zero-logic conversions:
  - `bf16_to_fp24(bf16) = {bf16, 8'd0}` (`cbf16_t` = `{bf16 im, bf16 re}` little-endian `[15:0]=re, [31:16]=im`).
  - `fp32_to_fp24(fp32) = fp32[31:8]` (flush `exp==0` to `24'd0`).
  - `fp24_to_bf16(fp24)`: round-to-nearest-even from bit 7 down to `fp24[23:8]`.
  - `fp24_to_fp32(fp24) = {fp24, 8'd0}`.
- Pipelined 250 MHz primitives (pure portable SystemVerilog inferring Arria 10 18×18 DSPs):
  - `fp24_mul` (2 cycles, 1 DSP): `16u × 16u -> 32u` product, normalize shift 0/1, round.
  - `fp24_add` (3 cycles, 0 DSP): align smaller exponent, 17-bit signed add/sub, LZC normalize.
  - `fp24_rcp` (6 cycles, 2 DSPs): 256-entry initial reciprocal ROM (`r0`) + 1 Newton-Raphson
    iteration `r1 = r0 * (2.0 - x * r0)` yielding ~15-bit accuracy across `1e-35 .. 1e+35`.

---

## 3. Exact Mathematical Definitions (Matching OCUDU 26.04.0)

### 3.1 TS 38.211 §5.2.1 Gold Sequence (`rtl/nr_gold_prg.sv`)
- $x_1(0)=1, x_1(1..30)=0$; $x_2(i) = (c_{\text{init}} \gg i) \ \& \ 1$ for $i=0..30$.
- $x_1(n+31) = x_1(n+3) \oplus x_1(n)$; $x_2(n+31) = x_2(n+3) \oplus x_2(n+2) \oplus x_2(n+1) \oplus x_2(n)$.
- Output $c(n) = x_1(n + 1600 + \text{offset}) \oplus x_2(n + 1600 + \text{offset})$.
- Hardware jump engine applies precomputed 31×31 GF(2) matrices $M_1^{1600}, M_2^{1600}$
  followed by 21-bit binary exponentiation for `offset[20:0]` (`<= 22` cycles @ 250 MHz).
- Bit packing: bit $k$ of byte $B = \lfloor k/8 \rfloor$ is MSB-first (`byte[7 - (k % 8)]`),
  identical to OCUDU `bit_buffer` / `pseudo_random_generator_impl.cpp`.

### 3.2 TS 38.211 §5.1 QAM `ci8_t` Modulator (`rtl/nr_qam_modulator.sv`)
- Matches `modulation_mapper_lut_impl.cpp` (`ci8_table`, raw integer levels before `1/sqrt(P)` scaling):
  - For symbol index $i \in [0, 2^{Q_m}-1]$ (MSB-first extraction of $Q_m$ bits):
    `real = 0; imag = 0; offset = -1;`
    for $j = 0 .. (Q_m/2 - 1)$:
      `real = (real + offset) * (((i >> (2*j + 1)) & 1) ? +1 : -1)`
      `imag = (imag + offset) * (((i >> (2*j + 0)) & 1) ? +1 : -1)`
      `offset *= 2`
  - Packed output per symbol: 2 bytes `{int8(imag), int8(real)}` (little-endian: byte 0 = `real`, byte 1 = `imag`).

### 3.3 Max-Log-MAP Piecewise-Linear QAM Soft Demapper (`rtl/nr_qam_demapper.sv`)
- Matches `demodulation_mapper_{qpsk,qam16,qam64,qam256}.cpp` + `log_likelihood_ratio.h`:
  - `LLR_MAX = 120`, `RANGE_LIMIT_FLOAT = 20.0`, quantization scale `6.0 = 120.0 / 20.0`.
  - If `!(noise_var > 0)` or `isinf(noise_var)` -> all `q_m` LLRs for that RE = `0`.
  - Otherwise `rcp_n = 1.0 / noise_var`, and for each axis `v ∈ {re, im}` and bit-pair `p ∈ {0..q_m/2-1}`:
    - `idx = clamp(floor(v / INTERVAL_WIDTH_p) + NOF_INTERVALS_p/2, 0, NOF_INTERVALS_p - 1)`
    - `l_val = (SLOPE_p[idx] * v + INTERCEPT_p[idx]) * rcp_n`
    - `q = clamp(round(l_val * 6.0), -120, +120)` (int8)
    - Output bit ordering per symbol: `[b0(re), b1(im), b2(re), b3(im), ...]` (`q_m` int8 LLRs).
  - Gold descrambling: if `scram_en && c[bit_idx] == 1`, `llr_out = -llr_in`.

### 3.4 MIMO Equalizer (`rtl/nr_mimo_equalizer.sv`)
- **1-Layer (`1×1, 1×2, 1×4`)** — exact match to `equalize_zf_1xn.h`:
  - $d = \text{tx\_scaling} \cdot \sum_{p=0}^{P-1} |h_p|^2$, $\nu = \sum_{p=0}^{P-1} |h_p|^2 \sigma_p^2$, $z = \sum_{p=0}^{P-1} y_p h_p^*$.
  - If $d > 0$ finite and $\nu > 0$ finite: $\hat{x} = z / d$, $\hat{\sigma}^2 = \nu / d^2$; else $\hat{x} = 0$, $\hat{\sigma}^2 = +\infty$.
- **2-Layer (`2×2, 2×4`)** — exact match to `equalize_mmse_mxn_simd.h`:
  - $\sigma^2 = \max_p \sigma_p^2$.
  - Gram matrix $G = H^H H + \sigma^2 I_2$: $g_{00} = \sum_p |h_{p0}|^2 + \sigma^2$, $g_{11} = \sum_p |h_{p1}|^2 + \sigma^2$, $g_{01} = \sum_p h_{p0}^* h_{p1}$.
  - $\det = g_{00} g_{11} - |g_{01}|^2$, $\text{inv\_det} = 1 / \det$.
  - Matched filter $z_l = \sum_p h_{pl}^* y_p$; $w_0 = \text{inv\_det}(g_{11} z_0 - g_{01} z_1)$, $w_1 = \text{inv\_det}(-g_{01}^* z_0 + g_{00} z_1)$.
  - Unbiased LLR rescaling (algebraically identical to `equalize_mmse_mxn_simd.h`):
    - $c_0 = 1 - \sigma^2 \cdot g_{11} \cdot \text{inv\_det}$, $c_1 = 1 - \sigma^2 \cdot g_{00} \cdot \text{inv\_det}$.
    - $\hat{x}_l = w_l / c_l$, $\hat{\sigma}_l^2 = (1 / c_l) - 1$.
  - Output interleaved by layer per RE: `[layer0(re_i), layer1(re_i)]`.

### 3.5 DMRS Type 1 Channel Estimator (`rtl/nr_dmrs_ch_est.sv`)
- Supports TS 38.211 Type 1 DMRS (6 pilots/PRB on even subcarriers `k = 0,2,4,6,8,10` for CDM group 0),
  `nof_layers ∈ {1, 2}`, `nof_ports ∈ {1, 2, 4}`, `nof_prb ∈ [1..275]`.
- Generates DMRS pilot $r(m) = \frac{1}{\sqrt{2}}((1 - 2c(2m)) + j(1 - 2c(2m+1)))$ via `nr_gold_prg`.
- For layer 0 (`w_f = [+1, +1]`): raw LS $\tilde{h}_0(m) = \beta \cdot y_{\text{pilot}}(m) \cdot r^*(m)$.
- For layer 1 (`w_f = [+1, -1]`): raw LS $\tilde{h}_1(m) = \beta \cdot (-1)^{m \bmod 2} \cdot y_{\text{pilot}}(m) \cdot r^*(m)$.
- When `occ_en` (2 layers on same CDM group): 2-RE CDM pair average $\bar{h}_l(2k) = \bar{h}_l(2k+1) = \frac{1}{2}(\tilde{h}_l(2k) + \tilde{h}_l(2k+1))$.
- Frequency-domain linear interpolation across all `12 * nof_prb` subcarriers:
  - Even SC `2m`: `H[2m] = h_bar[m]`
  - Odd SC `2m+1` (`m < 6*nof_prb - 1`): `H[2m+1] = 0.5 * (h_bar[m] + h_bar[m+1])`
  - Last SC `12*nof_prb - 1`: `H[12*nof_prb - 1] = h_bar[6*nof_prb - 1]` (edge hold)
- Noise variance per Rx port: $\hat{\sigma}_p^2 = \frac{1}{N_{\text{pilot}}} \sum_m |y_{\text{pilot},p}(m) - \frac{1}{\beta} \sum_l \hat{H}_{p,l}(2m) w_{f,l}(m) r(m)|^2$.

### 3.6 PDSCH Precoder (`rtl/nr_pdsch_precoder.sv`)
- Matches `channel_precoder_generic.cpp::apply_layer_map_and_precoding`:
  - Input: `nof_re * nof_layers` `ci8_t` symbols (layer-interleaved: `in[nof_layers * i + l]`).
  - Precoding weights `W[p][l]` (`cbf16_t`, pre-scaled by host with `modulation_scaling * tx_power_scale`).
  - Output: `out[p][i] = cbf16(sum_{l=0}^{L-1} float(in[L*i + l]) * W[p][l])` (port-planar `cbf16_t`).

---

## 4. Backward-Compatible ABI v1.1 Descriptor & Completion Layout

- `FEC_PROTOCOL_VERSION = 1`, `FEC_CSR_ABI_VERSION = 1` (unchanged!).
- `BAR2 0x104` `FEC_CAPABILITIES`: `bit 8` = `CAP_PHASE5A`, `bit 9` = `CAP_PHASE5B`.
- `op_type` (byte 6): `1 = LDPC_ENCODE`, `2 = LDPC_DECODE`, `3 = PDSCH_PRECODE`, `4 = PUSCH_RX_FE`.
- `flags` (byte 7):
  - `0x01`: `HARQ_COMBINE_IN`
  - `0x02`: `HARQ_CONTEXT_CLEAR`
  - `0x04`: `DL_SCRAM_MOD` (for `OP_LDPC_ENCODE`: fuse Gold scramble + QAM `ci8_t` modulation)
  - `0x08`: `UL_BYPASS_EQ` (for `OP_PUSCH_RX_FE`: Phase 5A standalone demap + descramble)
  - `0x10`: `UL_DO_EQ` (for `OP_PUSCH_RX_FE`: Phase 5B equalizer + 5A demap + descramble)
  - `0x20`: `UL_DO_DMRS_CE` (for `OP_PUSCH_RX_FE`: Phase 5B DMRS Type 1 channel estimator)
- Descriptor extension bytes `80..127` (must be 0 when unused by plain v1 encode/decode):
  - `OP_LDPC_ENCODE` + `DL_SCRAM_MOD`: `80..83` = `scram_c_init`, `84..87` = `scram_offset`.
  - `OP_PDSCH_PRECODE`: `40`=`nof_layers`, `41`=`nof_ports`, `44..47`=`nof_re`, `80..111`=`W[0..3][0..1]` (`cbf16_t`).
  - `OP_PUSCH_RX_FE`: `40`=`nof_layers`, `41`=`nof_ports`, `42`=`dmrs_cfg`, `44..47`=`nof_re` (or `nof_prb`), `54`=`q_m`, `56`=`scram_en`, `80..83`=`scram_c_init`, `84..87`=`scram_offset`, `88..91`=`tx_scaling_fp32`, `96..111`=`noise_var[0..3]` (`fp32`).
- Completion telemetry bytes `28..43` (when `status == OK` on `OP_PUSCH_RX_FE`):
  - `UL_BYPASS_EQ` / `UL_DO_EQ`: `28..31` = `sinr_nvar_sum` (`fp32`), `32..35` = `sinr_valid_cnt` (`uint32`).
  - `UL_DO_DMRS_CE`: `28..43` = estimated `noise_var[0..3]` (4 × `fp32`).
