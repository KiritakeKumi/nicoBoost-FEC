# SPDX-License-Identifier: GPL-3.0-only
"""nicoBoost-FEC Phase 5 (5A + 5B) Clean-Room Upper-PHY Golden Reference.

Implements exact textbook 3GPP TS 38.211 / OCUDU 26.04.0 reference math AND
bit-exact FP24 (1s + 8e + 15m) hardware models for RTL verification:
  - FP24 arithmetic (fp24_mul, fp24_add, fp24_rcp, bf16/fp32 conversions)
  - TS 38.211 §5.2.1 Gold PRG + GF(2) binary-exponentiation jump matrices
  - TS 38.211 §5.1 QPSK/16/64/256QAM ci8_t modulator (exact OCUDU LUT)
  - Max-Log-MAP piecewise-linear QPSK/16/64/256QAM soft demapper (LLR_MAX=120)
  - 1-layer MRC/ZF (1x1/1x2/1x4) & 2-layer LMMSE (2x2/2x4) MIMO equalizer
  - TS 38.211 Type 1 DMRS LS channel estimator + CDM pair avg + linear interp
  - 1-2 layer x 1-4 port PDSCH ci8_t -> cbf16_t complex precoder
"""
from __future__ import annotations

import math
import struct
from typing import List, Sequence, Tuple

# -----------------------------------------------------------------------------
# 1. Unified FP24 (1s + 8e + 15m) Bit-Exact Hardware Floating-Point Model
# -----------------------------------------------------------------------------
FP24_POS_INF = 0x7F8000
FP24_NEG_INF = 0xFF8000
FP24_ZERO = 0x000000
FP24_ONE = 0x3F8000
FP24_TWO = 0x400000


def fp32_to_bits(x: float) -> int:
    return struct.unpack("<I", struct.pack("<f", float(x)))[0]


def bits_to_fp32(u: int) -> float:
    return struct.unpack("<f", struct.pack("<I", u & 0xFFFFFFFF))[0]


def fp32_to_fp24(x: float) -> int:
    u = fp32_to_bits(x)
    exp = (u >> 23) & 0xFF
    sign = (u >> 31) & 1
    if exp == 0:
        return 0
    if exp == 0xFF:
        return (sign << 23) | (0xFF << 15)
    # Round-to-nearest-even from bit 7 down to bit 8
    top24 = (u >> 8) & 0xFFFFFF
    lsb = top24 & 1
    rnd = (u >> 7) & 1
    sticky = 1 if (u & 0x7F) != 0 else 0
    if rnd and (lsb or sticky):
        top24 += 1
        if (top24 & 0x7FFFFF) >= 0x7F8000:
            return (sign << 23) | (0xFF << 15)
    return top24 & 0xFFFFFF


def fp24_to_fp32(h: int) -> float:
    h &= 0xFFFFFF
    exp = (h >> 15) & 0xFF
    if exp == 0:
        return 0.0
    return bits_to_fp32(h << 8)


def fp32_to_bf16(x: float) -> int:
    u = fp32_to_bits(x)
    exp = (u >> 23) & 0xFF
    sign = (u >> 31) & 1
    if exp == 0:
        return 0
    if exp == 0xFF:
        return (sign << 15) | (0xFF << 7)
    top16 = (u >> 16) & 0xFFFF
    lsb = top16 & 1
    rnd = (u >> 15) & 1
    sticky = 1 if (u & 0x7FFF) != 0 else 0
    if rnd and (lsb or sticky):
        top16 += 1
    return top16 & 0xFFFF


def bf16_to_fp24(b: int) -> int:
    b &= 0xFFFF
    exp = (b >> 7) & 0xFF
    if exp == 0:
        return 0
    return (b << 8) & 0xFFFFFF


def bf16_to_fp32(b: int) -> float:
    return bits_to_fp32((b & 0xFFFF) << 16)


def fp24_to_bf16(h: int) -> int:
    h &= 0xFFFFFF
    exp = (h >> 15) & 0xFF
    sign = (h >> 23) & 1
    if exp == 0:
        return 0
    if exp == 0xFF:
        return (sign << 15) | (0xFF << 7)
    top16 = (h >> 8) & 0xFFFF
    lsb = top16 & 1
    rnd = (h >> 7) & 1
    sticky = 1 if (h & 0x7F) != 0 else 0
    if rnd and (lsb or sticky):
        top16 += 1
        if (top16 & 0x7FFF) >= 0x7F80:
            return (sign << 15) | (0xFF << 7)
    return top16 & 0xFFFF


def fp24_neg(h: int) -> int:
    if ((h >> 15) & 0xFF) == 0:
        return 0
    return (h ^ 0x800000) & 0xFFFFFF


def fp24_is_zero(h: int) -> bool:
    return ((h >> 15) & 0xFF) == 0


def fp24_is_inf(h: int) -> bool:
    return ((h >> 15) & 0xFF) == 0xFF


def fp24_mul(a: int, b: int) -> int:
    """Bit-exact hardware FP24 multiply (16u x 16u -> 1 Arria 10 18x18 DSP)."""
    sa, ea, ma = (a >> 23) & 1, (a >> 15) & 0xFF, a & 0x7FFF
    sb, eb, mb = (b >> 23) & 1, (b >> 15) & 0xFF, b & 0x7FFF
    sr = sa ^ sb
    if ea == 0 or eb == 0:
        return 0
    if ea == 0xFF or eb == 0xFF:
        return (sr << 23) | (0xFF << 15)
    sig_a = 0x8000 | ma
    sig_b = 0x8000 | mb
    prod = sig_a * sig_b  # 32-bit unsigned in [2^30, 2^32 - 1]
    exp_sum = ea + eb - 127
    if prod & (1 << 31):
        mant = (prod >> 16) & 0x7FFF
        rnd = (prod >> 15) & 1
        exp_r = exp_sum + 1
    else:
        mant = (prod >> 15) & 0x7FFF
        rnd = (prod >> 14) & 1
        exp_r = exp_sum
    # Round-to-nearest-up (matches fast single-cycle DSP output rounding)
    if rnd:
        mant += 1
        if mant >= 0x8000:
            mant = 0
            exp_r += 1
    if exp_r <= 0:
        return 0
    if exp_r >= 0xFF:
        return (sr << 23) | (0xFF << 15)
    return (sr << 23) | (exp_r << 15) | (mant & 0x7FFF)


def fp24_add(a: int, b: int) -> int:
    """Bit-exact hardware FP24 add/sub (3-cycle pipelined, 0 DSP)."""
    sa, ea, ma = (a >> 23) & 1, (a >> 15) & 0xFF, a & 0x7FFF
    sb, eb, mb = (b >> 23) & 1, (b >> 15) & 0xFF, b & 0x7FFF
    if ea == 0xFF:
        return (sa << 23) | (0xFF << 15)
    if eb == 0xFF:
        return (sb << 23) | (0xFF << 15)
    if ea == 0:
        return 0 if eb == 0 else (b & 0xFFFFFF)
    if eb == 0:
        return a & 0xFFFFFF

    sig_a = 0x8000 | ma
    sig_b = 0x8000 | mb
    # Order so (s_big, e_big, m_big) has larger magnitude
    if (ea > eb) or (ea == eb and sig_a >= sig_b):
        s_big, e_big, m_big = sa, ea, sig_a
        s_sml, e_sml, m_sml = sb, eb, sig_b
    else:
        s_big, e_big, m_big = sb, eb, sig_b
        s_sml, e_sml, m_sml = sa, ea, sig_a

    diff = e_big - e_sml
    # Keep 2 guard bits (18-bit aligned significands)
    m_big_g = m_big << 2
    if diff >= 18:
        m_sml_g = 0
    else:
        m_sml_g = (m_sml << 2) >> diff

    if s_big == s_sml:
        mag = m_big_g + m_sml_g  # up to 19 bits
        if mag & (1 << 18):
            e_r = e_big + 1
            mant = (mag >> 3) & 0x7FFF
            rnd = (mag >> 2) & 1
        else:
            e_r = e_big
            mant = (mag >> 2) & 0x7FFF
            rnd = (mag >> 1) & 1
    else:
        mag = m_big_g - m_sml_g
        if mag == 0:
            return 0
        # Normalize left until bit 17 is 1
        lzc = 0
        while (mag & (1 << 17)) == 0 and lzc < 18:
            mag <<= 1
            lzc += 1
        e_r = e_big - lzc
        mant = (mag >> 2) & 0x7FFF
        rnd = (mag >> 1) & 1

    if rnd:
        mant += 1
        if mant >= 0x8000:
            mant = 0
            e_r += 1
    if e_r <= 0:
        return 0
    if e_r >= 0xFF:
        return (s_big << 23) | (0xFF << 15)
    return (s_big << 23) | (e_r << 15) | (mant & 0x7FFF)


def fp24_sub(a: int, b: int) -> int:
    return fp24_add(a, fp24_neg(b))


def _build_rcp_lut() -> List[int]:
    """256-entry initial reciprocal mantissa LUT for 1 / (1 + (i+0.5)/256) in [0.5, 1.0)."""
    lut = []
    for i in range(256):
        x = 1.0 + (i + 0.5) / 256.0
        r = 1.0 / x  # in (0.5, 1.0)
        # Represent as FP24 with exp = 126 (i.e. 2^-1 * (1 + m/32768))
        # Wait: r in (0.5, 1.0) -> 2*r in (1.0, 2.0) -> mant = round((2*r - 1) * 32768)
        m = int(round((2.0 * r - 1.0) * 32768.0))
        m = max(0, min(0x7FFF, m))
        lut.append(m)
    return lut


FP24_RCP_LUT = _build_rcp_lut()


def fp24_rcp(a: int) -> int:
    """Bit-exact hardware FP24 reciprocal: 256-entry LUT + 1 Newton-Raphson step."""
    sa, ea, ma = (a >> 23) & 1, (a >> 15) & 0xFF, a & 0x7FFF
    if ea == 0:
        return (sa << 23) | (0xFF << 15)
    if ea == 0xFF:
        return 0
    idx = (ma >> 7) & 0xFF
    if ma == 0:
        # Exact power of 2: 1 / 2^(ea-127) = 2^(127-ea) = exp (254 - ea)
        er = 254 - ea
        if er <= 0:
            return 0
        if er >= 0xFF:
            return (sa << 23) | (0xFF << 15)
        return (sa << 23) | (er << 15)
    # Initial seed r0 in [1.0, 2.0) * 2^(126 - ea) => exp_r0 = 253 - ea
    er0 = 253 - ea
    if er0 <= 1:
        return 0
    if er0 >= 0xFE:
        return (sa << 23) | (0xFF << 15)
    # Compute NR in normalized [1, 2) range so intermediate never overflows/underflows!
    x_norm = (127 << 15) | ma
    r0_norm = (126 << 15) | FP24_RCP_LUT[idx]
    # r1_norm = r0_norm * (2.0 - x_norm * r0_norm)
    xr = fp24_mul(x_norm, r0_norm)
    two_minus_xr = fp24_sub(FP24_TWO, xr)
    r1_norm = fp24_mul(r0_norm, two_minus_xr)
    er1_norm = (r1_norm >> 15) & 0xFF
    mr1 = r1_norm & 0x7FFF
    # Adjust exponent by -(ea - 127)
    er_final = er1_norm - (ea - 127)
    if er_final <= 0:
        return 0
    if er_final >= 0xFF:
        return (sa << 23) | (0xFF << 15)
    return (sa << 23) | (er_final << 15) | mr1


# -----------------------------------------------------------------------------
# 2. TS 38.211 §5.2.1 Gold Sequence + GF(2) Binary-Exponentiation Jump Matrices
# -----------------------------------------------------------------------------
def _gf2_mat_vec(mat: Sequence[int], vec: int) -> int:
    out = 0
    for i, row in enumerate(mat):
        if bin(row & vec).count("1") & 1:
            out |= 1 << i
    return out


def _gf2_mat_mul(a: Sequence[int], b: Sequence[int]) -> List[int]:
    # Transpose b for column extraction
    b_cols = [0] * 31
    for r in range(31):
        for c in range(31):
            if (b[r] >> c) & 1:
                b_cols[c] |= 1 << r
    out = [0] * 31
    for r in range(31):
        v = 0
        for c in range(31):
            if bin(a[r] & b_cols[c]).count("1") & 1:
                v |= 1 << c
        out[r] = v
    return out


def _build_gold_step1_mats() -> Tuple[List[int], List[int]]:
    """State bit i holds x(n+i) for i=0..30.
    Next state: bit i' = bit (i+1) for i=0..29; bit 30 = feedback.
      x1(n+31) = x1(n+3) ^ x1(n)
      x2(n+31) = x2(n+3) ^ x2(n+2) ^ x2(n+1) ^ x2(n)
    """
    m1 = [(1 << (i + 1)) for i in range(30)] + [(1 << 3) | (1 << 0)]
    m2 = [(1 << (i + 1)) for i in range(30)] + [(1 << 3) | (1 << 2) | (1 << 1) | (1 << 0)]
    return m1, m2


def _build_gold_jump_tables(max_pow: int = 21) -> Tuple[List[List[int]], List[List[int]], int, List[int]]:
    m1_1, m2_1 = _build_gold_step1_mats()
    p1 = [m1_1]
    p2 = [m2_1]
    for _ in range(1, max_pow):
        p1.append(_gf2_mat_mul(p1[-1], p1[-1]))
        p2.append(_gf2_mat_mul(p2[-1], p2[-1]))

    # Precompute exact M^1600
    def mat_pow(pows: List[List[int]], n: int) -> List[int]:
        res = [1 << i for i in range(31)]
        for b in range(len(pows)):
            if (n >> b) & 1:
                res = _gf2_mat_mul(pows[b], res)
        return res

    m1_1600 = mat_pow(p1, 1600)
    m2_1600 = mat_pow(p2, 1600)
    x1_nc = _gf2_mat_vec(m1_1600, 1)  # x1(0)=1, x1(1..30)=0
    return p1, p2, x1_nc, m2_1600


GOLD_P1, GOLD_P2, GOLD_X1_NC, GOLD_M2_NC = _build_gold_jump_tables(21)


def gold_init_state(c_init: int, offset: int = 0) -> Tuple[int, int]:
    """Return 31-bit (x1, x2) states at index (1600 + offset)."""
    x1 = GOLD_X1_NC
    x2 = _gf2_mat_vec(GOLD_M2_NC, c_init & 0x7FFFFFFF)
    off = offset & ((1 << 21) - 1)
    for b in range(21):
        if (off >> b) & 1:
            x1 = _gf2_mat_vec(GOLD_P1[b], x1)
            x2 = _gf2_mat_vec(GOLD_P2[b], x2)
    return x1, x2


def gold_generate_bits(c_init: int, length: int, offset: int = 0) -> List[int]:
    """Generate TS 38.211 §5.2.1 Gold sequence c(offset .. offset + length - 1)."""
    x1, x2 = gold_init_state(c_init, offset)
    out = [0] * length
    for i in range(length):
        out[i] = (x1 ^ x2) & 1
        f1 = ((x1 >> 3) ^ x1) & 1
        f2 = ((x2 >> 3) ^ (x2 >> 2) ^ (x2 >> 1) ^ x2) & 1
        x1 = (x1 >> 1) | (f1 << 30)
        x2 = (x2 >> 1) | (f2 << 30)
    return out


# -----------------------------------------------------------------------------
# 3. Phase 5A: TS 38.211 QAM ci8_t Modulator & Max-Log-MAP Soft Demapper
# -----------------------------------------------------------------------------
def build_qam_ci8_table(q_m: int) -> List[Tuple[int, int]]:
    """Exact match to OCUDU modulation_mapper_lut_impl.cpp modulator_table_s::ci8_table."""
    assert q_m in (2, 4, 6, 8)
    tbl: List[Tuple[int, int]] = []
    for i in range(1 << q_m):
        offset = -1
        real = 0
        imag = 0
        for j in range(q_m // 2):
            real += offset
            imag += offset
            offset *= 2
            real *= 1 if ((i >> (2 * j + 1)) & 1) else -1
            imag *= 1 if ((i >> (2 * j + 0)) & 1) else -1
        tbl.append((real, imag))
    return tbl


QAM_CI8_TABLES = {qm: build_qam_ci8_table(qm) for qm in (2, 4, 6, 8)}
QAM_SCALING = {
    2: 1.0 / math.sqrt(2.0),
    4: 1.0 / math.sqrt(10.0),
    6: 1.0 / math.sqrt(42.0),
    8: 1.0 / math.sqrt(170.0),
}


def dl_scramble_modulate_ci8(coded_bits_msb: bytes, e_bits: int, q_m: int,
                             c_init: int, offset: int = 0) -> bytes:
    """Fused DL 38.211 Gold Scramble + QAM ci8_t Mapper (exact match to OCUDU)."""
    assert e_bits % q_m == 0
    seq = gold_generate_bits(c_init, e_bits, offset)
    # Extract MSB-first bits and XOR with Gold sequence
    scrambled = [0] * e_bits
    for k in range(e_bits):
        b = (coded_bits_msb[k >> 3] >> (7 - (k & 7))) & 1
        scrambled[k] = b ^ seq[k]

    tbl = QAM_CI8_TABLES[q_m]
    out = bytearray()
    for s in range(e_bits // q_m):
        idx = 0
        for j in range(q_m):
            idx = (idx << 1) | scrambled[s * q_m + j]
        re_i, im_i = tbl[idx]
        out.append(re_i & 0xFF)
        out.append(im_i & 0xFF)
    return bytes(out)


# Exact OCUDU demodulation_mapper_{qpsk,qam16,qam64,qam256}.cpp interval tables
_S2 = 1.0 / math.sqrt(2.0)
_S10 = 1.0 / math.sqrt(10.0)
_S42 = 1.0 / math.sqrt(42.0)
_S170 = 1.0 / math.sqrt(170.0)

DEMAP_TABLES = {
    2: [
        (1e9, 1, [4.0 * _S2], [0.0]),  # 2*sqrt(2) = 4/sqrt(2)
    ],
    4: [
        (2.0 * _S10, 4, [8.0 * _S10, 4.0 * _S10, 4.0 * _S10, 8.0 * _S10],
         [0.8, 0.0, 0.0, -0.8]),
        (1e9, 2, [4.0 * _S10, -4.0 * _S10], [0.8, 0.8]),  # handled symmetrically via abs(v)
    ],
    6: [
        (2.0 * _S42, 8,
         [16 * _S42, 12 * _S42, 8 * _S42, 4 * _S42, 4 * _S42, 8 * _S42, 12 * _S42, 16 * _S42],
         [24 / 21, 12 / 21, 4 / 21, 0.0, 0.0, -4 / 21, -12 / 21, -24 / 21]),
        (2.0 * _S42, 8,
         [8 * _S42, 4 * _S42, 4 * _S42, 8 * _S42, -8 * _S42, -4 * _S42, -4 * _S42, -8 * _S42],
         [20 / 21, 8 / 21, 8 / 21, 12 / 21, 12 / 21, 8 / 21, 8 / 21, 20 / 21]),
        (4.0 * _S42, 4,
         [4 * _S42, -4 * _S42, 4 * _S42, -4 * _S42],
         [12 / 21, -4 / 21, -4 / 21, 12 / 21]),
    ],
    8: [
        (2.0 * _S170, 16,
         [k * _S170 for k in (32, 28, 24, 20, 16, 12, 8, 4, 4, 8, 12, 16, 20, 24, 28, 32)],
         [c / 85.0 for c in (112, 84, 60, 40, 24, 12, 4, 0, 0, -4, -12, -24, -40, -60, -84, -112)]),
        (2.0 * _S170, 16,
         [k * _S170 for k in (16, 12, 8, 4, 4, 8, 12, 16, -16, -12, -8, -4, -4, -8, -12, -16)],
         [c / 85.0 for c in (88, 60, 36, 16, 16, 28, 36, 40, 40, 36, 28, 16, 16, 36, 60, 88)]),
        (2.0 * _S170, 16,
         [k * _S170 for k in (8, 4, 4, 8, -8, -4, -4, -8, 8, 4, 4, 8, -8, -4, -4, -8)],
         [c / 85.0 for c in (52, 24, 24, 44, -20, -8, -8, -12, -12, -8, -8, -20, 44, 24, 24, 52)]),
        (4.0 * _S170, 8,
         [k * _S170 for k in (4, -4, 4, -4, 4, -4, 4, -4)],
         [c / 85.0 for c in (28, -20, 12, -4, -4, 12, -20, 28)]),
    ],
}

LLR_MAX = 120
LLR_RANGE_LIMIT = 20.0
LLR_SCALE = LLR_MAX / LLR_RANGE_LIMIT  # 6.0


def quantize_llr(val: float) -> int:
    if not math.isfinite(val):
        return 0
    if val >= LLR_RANGE_LIMIT:
        return LLR_MAX
    if val <= -LLR_RANGE_LIMIT:
        return -LLR_MAX
    q = int(math.floor(val * LLR_SCALE + 0.5)) if val >= 0 else -int(math.floor(-val * LLR_SCALE + 0.5))
    return max(-LLR_MAX, min(LLR_MAX, q))


def _demap_axis_fp32(v: float, rcp_n: float, q_m: int) -> List[int]:
    if rcp_n == 0.0 or not math.isfinite(v):
        return [0] * (q_m // 2)
    out = []
    if q_m == 2:
        out.append(quantize_llr(4.0 * _S2 * v * rcp_n))
    elif q_m == 4:
        g = 4.0 * _S10 * v
        if abs(v) > 2.0 * _S10:
            l0 = (2.0 * g - (0.8 if v >= 0 else -0.8)) * rcp_n
        else:
            l0 = g * rcp_n
        l1 = (0.8 - abs(g)) * rcp_n
        out.extend([quantize_llr(l0), quantize_llr(l1)])
    else:
        for width, n_int, slopes, intercepts in DEMAP_TABLES[q_m]:
            idx = int(math.floor(v / width)) + (n_int // 2)
            idx = max(0, min(n_int - 1, idx))
            l_val = (slopes[idx] * v + intercepts[idx]) * rcp_n
            out.append(quantize_llr(l_val))
    return out


def ul_demap_descramble_fp32(symbols: Sequence[complex], noise_vars: Sequence[float],
                             q_m: int, scram_en: bool = True,
                             c_init: int = 0, offset: int = 0) -> List[int]:
    """Exact FP32 OCUDU Max-Log-MAP soft demapper + 38.211 Gold descrambler."""
    n_re = len(symbols)
    llrs: List[int] = []
    for i in range(n_re):
        nv = noise_vars[i]
        rcp_n = (1.0 / nv) if (math.isfinite(nv) and nv > 0.0) else 0.0
        re_bits = _demap_axis_fp32(symbols[i].real, rcp_n, q_m)
        im_bits = _demap_axis_fp32(symbols[i].imag, rcp_n, q_m)
        for p in range(q_m // 2):
            llrs.append(re_bits[p])
            llrs.append(im_bits[p])
    if scram_en:
        seq = gold_generate_bits(c_init, len(llrs), offset)
        for k in range(len(llrs)):
            if seq[k]:
                llrs[k] = -llrs[k]
    return llrs


def fp24_to_llr_s8(h: int) -> int:
    """Hardware FP24 (already multiplied by 6.0) -> signed int8 in [-120, +120]."""
    sign = (h >> 23) & 1
    exp = (h >> 15) & 0xFF
    mant = h & 0x7FFF
    if exp == 0 or exp < 126:
        return 0
    if exp == 0xFF or exp >= 134:
        return -LLR_MAX if sign else LLR_MAX
    # Value is (1.mant) * 2^(exp - 127), exp in [126..133]
    sig = 0x8000 | mant  # Q1.15
    shift = 133 - exp    # 0..7 -> align binary point to bit 22-shift? Let's compute integer + half bit:
    # sig has bit 15 = 2^0. Multiplying by 2^(exp-127): integer bit 0 is at bit (15 - (exp - 127)) = (142 - exp)
    frac_bits = 142 - exp  # 9..16
    mag = (sig + (1 << (frac_bits - 1))) >> frac_bits
    if mag > LLR_MAX:
        mag = LLR_MAX
    return -mag if sign else mag


def ul_demap_descramble_fp24(symbols_fp24: Sequence[Tuple[int, int]],
                             nvars_fp24: Sequence[int],
                             q_m: int, scram_en: bool = True,
                             c_init: int = 0, offset: int = 0) -> List[int]:
    """Bit-exact hardware FP24 Max-Log-MAP soft demapper + Gold descrambler."""
    scale6 = fp32_to_fp24(LLR_SCALE)
    inv_w = {
        4: fp32_to_fp24(1.0 / (2.0 * _S10)),
        6: (fp32_to_fp24(1.0 / (2.0 * _S42)), fp32_to_fp24(1.0 / (4.0 * _S42))),
        8: (fp32_to_fp24(1.0 / (2.0 * _S170)), fp32_to_fp24(1.0 / (4.0 * _S170))),
    }

    def floor_idx(v_h: int, inv_w_h: int, n_int: int) -> int:
        # Compute scaled = v * inv_w in FP24, extract floor(scaled) + n_int/2 clamped to [0, n_int-1]
        sc = fp24_mul(v_h, inv_w_h)
        s = (sc >> 23) & 1
        e = (sc >> 15) & 0xFF
        m = sc & 0x7FFF
        half = n_int // 2
        if e < 127:
            fl = -1 if (s and e != 0) else 0
        elif e >= 131:
            fl = -16 if s else 15
        else:
            # e in 127..130 => integer part in [1..15]
            frac_b = 142 - e
            sig = 0x8000 | m
            ipart = sig >> frac_b
            has_frac = (sig & ((1 << frac_b) - 1)) != 0
            fl = (-ipart - (1 if has_frac else 0)) if s else ipart
        return max(0, min(n_int - 1, fl + half))

    llrs: List[int] = []
    for i, (re_h, im_h) in enumerate(symbols_fp24):
        nv_h = nvars_fp24[i]
        if fp24_is_zero(nv_h) or fp24_is_inf(nv_h) or ((nv_h >> 23) & 1):
            llrs.extend([0] * q_m)
            continue
        rcp6 = fp24_mul(fp24_rcp(nv_h), scale6)
        re_out: List[int] = []
        im_out: List[int] = []
        for axis_h, dst in ((re_h, re_out), (im_h, im_out)):
            if q_m == 2:
                lv = fp24_mul(fp24_mul(fp32_to_fp24(4.0 * _S2), axis_h), rcp6)
                dst.append(fp24_to_llr_s8(lv))
            elif q_m == 4:
                idx = floor_idx(axis_h, inv_w[4], 4)
                _, _, sl0, ic0 = DEMAP_TABLES[4][0]
                l0 = fp24_mul(fp24_add(fp24_mul(fp32_to_fp24(sl0[idx]), axis_h), fp32_to_fp24(ic0[idx])), rcp6)
                abs_v = axis_h & 0x7FFFFF
                l1 = fp24_mul(fp24_sub(fp32_to_fp24(0.8), fp24_mul(fp32_to_fp24(4.0 * _S10), abs_v)), rcp6)
                dst.extend([fp24_to_llr_s8(l0), fp24_to_llr_s8(l1)])
            else:
                iw_narrow, iw_wide = inv_w[q_m]
                for pidx, (_, n_int, slopes, intercepts) in enumerate(DEMAP_TABLES[q_m]):
                    iw = iw_wide if pidx == (q_m // 2 - 1) else iw_narrow
                    idx = floor_idx(axis_h, iw, n_int)
                    lin = fp24_add(fp24_mul(fp32_to_fp24(slopes[idx]), axis_h), fp32_to_fp24(intercepts[idx]))
                    dst.append(fp24_to_llr_s8(fp24_mul(lin, rcp6)))
        for p in range(q_m // 2):
            llrs.append(re_out[p])
            llrs.append(im_out[p])
    if scram_en:
        seq = gold_generate_bits(c_init, len(llrs), offset)
        for k in range(len(llrs)):
            if seq[k]:
                llrs[k] = -llrs[k]
    return llrs


# -----------------------------------------------------------------------------
# 4. Phase 5B: MIMO Equalizer (1-layer MRC/ZF & 2-layer LMMSE), DMRS CE, Precoder
# -----------------------------------------------------------------------------
def _c_mul_fp24(ar: int, ai: int, br: int, bi: int) -> Tuple[int, int]:
    return (
        fp24_sub(fp24_mul(ar, br), fp24_mul(ai, bi)),
        fp24_add(fp24_mul(ar, bi), fp24_mul(ai, br)),
    )


def _c_conj_mul_fp24(ar: int, ai: int, br: int, bi: int) -> Tuple[int, int]:
    """conj(a) * b"""
    return (
        fp24_add(fp24_mul(ar, br), fp24_mul(ai, bi)),
        fp24_sub(fp24_mul(ar, bi), fp24_mul(ai, br)),
    )


def equalize_mimo_fp24(
    y_ports_bf16: Sequence[Sequence[Tuple[int, int]]],
    h_ports_layers_bf16: Sequence[Sequence[Sequence[Tuple[int, int]]]],
    noise_vars_fp32: Sequence[float],
    tx_scaling: float = 1.0,
) -> Tuple[List[Tuple[int, int]], List[int], float, int]:
    """Bit-exact FP24 MIMO Equalizer: 1-layer (1/2/4 ports) & 2-layer LMMSE (2/4 ports).
    y_ports_bf16[p][re] = (re_bf16, im_bf16)
    h_ports_layers_bf16[p][l][re] = (re_bf16, im_bf16)
    Returns: (eq_sym_fp24[re*L + l], eq_nvar_fp24[re*L + l], sinr_nvar_sum, sinr_valid_cnt)
    """
    n_ports = len(y_ports_bf16)
    n_layers = len(h_ports_layers_bf16[0])
    n_re = len(y_ports_bf16[0])
    nv_h = [fp32_to_fp24(v) for v in noise_vars_fp32]
    tx_h = fp32_to_fp24(tx_scaling)
    eq_syms: List[Tuple[int, int]] = []
    eq_nvars: List[int] = []
    sinr_sum = 0.0
    sinr_cnt = 0

    if n_layers == 1:
        for i in range(n_re):
            ch_mod_sq = 0
            nvar_acc = 0
            acc_r, acc_i = 0, 0
            for p in range(n_ports):
                yr = bf16_to_fp24(y_ports_bf16[p][i][0])
                yi = bf16_to_fp24(y_ports_bf16[p][i][1])
                hr = bf16_to_fp24(h_ports_layers_bf16[p][0][i][0])
                hi = bf16_to_fp24(h_ports_layers_bf16[p][0][i][1])
                norm_sq = fp24_add(fp24_mul(hr, hr), fp24_mul(hi, hi))
                if not fp24_is_zero(norm_sq) and not fp24_is_inf(norm_sq) and not fp24_is_zero(nv_h[p]):
                    ch_mod_sq = fp24_add(ch_mod_sq, norm_sq)
                    nvar_acc = fp24_add(nvar_acc, fp24_mul(norm_sq, nv_h[p]))
                    # y * conj(h)
                    pr = fp24_add(fp24_mul(yr, hr), fp24_mul(yi, hi))
                    pi = fp24_sub(fp24_mul(yi, hr), fp24_mul(yr, hi))
                    acc_r = fp24_add(acc_r, pr)
                    acc_i = fp24_add(acc_i, pi)
            d_pinv = fp24_mul(tx_h, ch_mod_sq)
            if fp24_is_zero(d_pinv) or fp24_is_inf(d_pinv) or fp24_is_zero(nvar_acc):
                eq_syms.append((0, 0))
                eq_nvars.append(FP24_POS_INF)
            else:
                d_rcp = fp24_rcp(d_pinv)
                eq_syms.append((fp24_mul(acc_r, d_rcp), fp24_mul(acc_i, d_rcp)))
                nv_out = fp24_mul(nvar_acc, fp24_mul(d_rcp, d_rcp))
                eq_nvars.append(nv_out)
                if not fp24_is_inf(nv_out):
                    sinr_sum += fp24_to_fp32(nv_out)
                    sinr_cnt += 1
    else:
        assert n_layers == 2 and n_ports in (2, 4)
        nv_max = max(noise_vars_fp32)
        nv_m_h = fp32_to_fp24(nv_max)
        for i in range(n_re):
            g00, g11, g01_r, g01_i = 0, 0, 0, 0
            z0_r, z0_i, z1_r, z1_i = 0, 0, 0, 0
            for p in range(n_ports):
                yr = bf16_to_fp24(y_ports_bf16[p][i][0])
                yi = bf16_to_fp24(y_ports_bf16[p][i][1])
                h0r, h0i = bf16_to_fp24(h_ports_layers_bf16[p][0][i][0]), bf16_to_fp24(h_ports_layers_bf16[p][0][i][1])
                h1r, h1i = bf16_to_fp24(h_ports_layers_bf16[p][1][i][0]), bf16_to_fp24(h_ports_layers_bf16[p][1][i][1])
                g00 = fp24_add(g00, fp24_add(fp24_mul(h0r, h0r), fp24_mul(h0i, h0i)))
                g11 = fp24_add(g11, fp24_add(fp24_mul(h1r, h1r), fp24_mul(h1i, h1i)))
                c01r, c01i = _c_conj_mul_fp24(h0r, h0i, h1r, h1i)
                g01_r = fp24_add(g01_r, c01r)
                g01_i = fp24_add(g01_i, c01i)
                m0r, m0i = _c_conj_mul_fp24(h0r, h0i, yr, yi)
                m1r, m1i = _c_conj_mul_fp24(h1r, h1i, yr, yi)
                z0_r, z0_i = fp24_add(z0_r, m0r), fp24_add(z0_i, m0i)
                z1_r, z1_i = fp24_add(z1_r, m1r), fp24_add(z1_i, m1i)
            valid = (not fp24_is_zero(g00)) and (not fp24_is_zero(g11)) and (not fp24_is_zero(nv_m_h))
            g00_n = fp24_add(g00, nv_m_h)
            g11_n = fp24_add(g11, nv_m_h)
            g01_sq = fp24_add(fp24_mul(g01_r, g01_r), fp24_mul(g01_i, g01_i))
            det = fp24_sub(fp24_mul(g00_n, g11_n), g01_sq)
            if (not valid) or fp24_is_zero(det) or fp24_is_inf(det) or ((det >> 23) & 1):
                eq_syms.extend([(0, 0), (0, 0)])
                eq_nvars.extend([FP24_POS_INF, FP24_POS_INF])
                continue
            inv_det = fp24_rcp(det)
            # w0 = inv_det * (g11_n * z0 - g01 * z1)
            t0r, t0i = _c_mul_fp24(g01_r, g01_i, z1_r, z1_i)
            w0_r = fp24_mul(inv_det, fp24_sub(fp24_mul(g11_n, z0_r), t0r))
            w0_i = fp24_mul(inv_det, fp24_sub(fp24_mul(g11_n, z0_i), t0i))
            # w1 = inv_det * (-conj(g01) * z0 + g00_n * z1)
            t1r, t1i = _c_conj_mul_fp24(g01_r, g01_i, z0_r, z0_i)
            w1_r = fp24_mul(inv_det, fp24_sub(fp24_mul(g00_n, z1_r), t1r))
            w1_i = fp24_mul(inv_det, fp24_sub(fp24_mul(g00_n, z1_i), t1i))
            # Unbiased LLR scaling: c_l = 1 - nv * (G^-1)_{ll}
            c0 = fp24_sub(FP24_ONE, fp24_mul(nv_m_h, fp24_mul(g11_n, inv_det)))
            c1 = fp24_sub(FP24_ONE, fp24_mul(nv_m_h, fp24_mul(g00_n, inv_det)))
            for (wr, wi), c_l in (((w0_r, w0_i), c0), ((w1_r, w1_i), c1)):
                if fp24_is_zero(c_l) or ((c_l >> 23) & 1):
                    eq_syms.append((0, 0))
                    eq_nvars.append(FP24_POS_INF)
                else:
                    cr = fp24_rcp(c_l)
                    eq_syms.append((fp24_mul(wr, cr), fp24_mul(wi, cr)))
                    nv_l = fp24_sub(cr, FP24_ONE)
                    eq_nvars.append(nv_l)
                    if not fp24_is_inf(nv_l):
                        sinr_sum += fp24_to_fp32(nv_l)
                        sinr_cnt += 1
    return eq_syms, eq_nvars, sinr_sum, sinr_cnt


def dmrs_type1_ch_est_fp24(
    rx_pilots_bf16: Sequence[Sequence[Tuple[int, int]]],
    nof_prb: int,
    nof_layers: int,
    c_init: int,
    pilot_offset: int = 0,
    beta_scale: float = 1.0,
) -> Tuple[List[List[List[Tuple[int, int]]]], List[float]]:
    """Bit-exact FP24 TS 38.211 Type 1 DMRS LS Channel Estimator + CDM + Linear Freq Interp.
    rx_pilots_bf16[port][m] for m in 0 .. 6*nof_prb-1 (even SCs in each PRB).
    Returns: (h_est_bf16[port][layer][sc] for sc in 0..12*nof_prb-1, noise_vars_fp32[port]).
    """
    n_ports = len(rx_pilots_bf16)
    n_pil = 6 * nof_prb
    n_sc = 12 * nof_prb
    occ_en = (nof_layers == 2)
    seq = gold_generate_bits(c_init, 2 * n_pil, 2 * pilot_offset)
    inv_sqrt2 = fp32_to_fp24(_S2)
    beta_h = fp32_to_fp24(beta_scale)
    inv_beta_h = fp24_rcp(beta_h)
    half_h = fp32_to_fp24(0.5)
    inv_npil_h = fp24_rcp(fp32_to_fp24(float(n_pil)))

    # Precompute DMRS QPSK pilots r(m)
    pil_r = [fp24_neg(inv_sqrt2) if seq[2 * m] else inv_sqrt2 for m in range(n_pil)]
    pil_i = [fp24_neg(inv_sqrt2) if seq[2 * m + 1] else inv_sqrt2 for m in range(n_pil)]

    h_out: List[List[List[Tuple[int, int]]]] = []
    nvars_out: List[float] = []

    for p in range(n_ports):
        # Step 1: LS despread per layer
        h_ls = [[(0, 0) for _ in range(n_pil)] for _ in range(nof_layers)]
        for m in range(n_pil):
            yr = bf16_to_fp24(rx_pilots_bf16[p][m][0])
            yi = bf16_to_fp24(rx_pilots_bf16[p][m][1])
            # y * conj(r)
            dr = fp24_add(fp24_mul(yr, pil_r[m]), fp24_mul(yi, pil_i[m]))
            di = fp24_sub(fp24_mul(yi, pil_r[m]), fp24_mul(yr, pil_i[m]))
            dr = fp24_mul(dr, beta_h)
            di = fp24_mul(di, beta_h)
            h_ls[0][m] = (dr, di)
            if nof_layers == 2:
                if m & 1:
                    h_ls[1][m] = (fp24_neg(dr), fp24_neg(di))
                else:
                    h_ls[1][m] = (dr, di)

        # Step 2: 2-RE CDM pair averaging when occ_en (cancels orthogonal layer)
        h_bar = [[(0, 0) for _ in range(n_pil)] for _ in range(nof_layers)]
        for l in range(nof_layers):
            if occ_en:
                for m in range(0, n_pil, 2):
                    ar = fp24_mul(fp24_add(h_ls[l][m][0], h_ls[l][m + 1][0]), half_h)
                    ai = fp24_mul(fp24_add(h_ls[l][m][1], h_ls[l][m + 1][1]), half_h)
                    h_bar[l][m] = (ar, ai)
                    h_bar[l][m + 1] = (ar, ai)
            else:
                h_bar[l] = list(h_ls[l])

        # Step 3: Linear frequency interpolation across 12 * nof_prb subcarriers
        port_layers: List[List[Tuple[int, int]]] = []
        for l in range(nof_layers):
            sc_vec: List[Tuple[int, int]] = [(0, 0)] * n_sc
            for m in range(n_pil):
                sc_vec[2 * m] = (fp24_to_bf16(h_bar[l][m][0]), fp24_to_bf16(h_bar[l][m][1]))
                if m + 1 < n_pil:
                    mr = fp24_mul(fp24_add(h_bar[l][m][0], h_bar[l][m + 1][0]), half_h)
                    mi = fp24_mul(fp24_add(h_bar[l][m][1], h_bar[l][m + 1][1]), half_h)
                    sc_vec[2 * m + 1] = (fp24_to_bf16(mr), fp24_to_bf16(mi))
                else:
                    sc_vec[2 * m + 1] = sc_vec[2 * m]
            port_layers.append(sc_vec)
        h_out.append(port_layers)

        # Step 4: Noise variance estimation from pilot residual
        err_acc = 0
        for m in range(n_pil):
            yr = bf16_to_fp24(rx_pilots_bf16[p][m][0])
            yi = bf16_to_fp24(rx_pilots_bf16[p][m][1])
            pred_r, pred_i = 0, 0
            for l in range(nof_layers):
                hr, hi = h_bar[l][m]
                if l == 1 and (m & 1):
                    hr, hi = fp24_neg(hr), fp24_neg(hi)
                sr, si = _c_mul_fp24(hr, hi, pil_r[m], pil_i[m])
                pred_r = fp24_add(pred_r, fp24_mul(sr, inv_beta_h))
                pred_i = fp24_add(pred_i, fp24_mul(si, inv_beta_h))
            er = fp24_sub(yr, pred_r)
            ei = fp24_sub(yi, pred_i)
            err_acc = fp24_add(err_acc, fp24_add(fp24_mul(er, er), fp24_mul(ei, ei)))
        nvars_out.append(fp24_to_fp32(fp24_mul(err_acc, inv_npil_h)))

    return h_out, nvars_out


def pdsch_precode_fp24(
    ci8_symbols: bytes,
    nof_re: int,
    nof_layers: int,
    nof_ports: int,
    weights_bf16: Sequence[Sequence[Tuple[int, int]]],
) -> List[List[Tuple[int, int]]]:
    """Bit-exact FP24 PDSCH Layer-Map & Complex Precoding (ci8_t -> cbf16_t)."""
    assert len(ci8_symbols) == nof_re * nof_layers * 2
    out: List[List[Tuple[int, int]]] = [[(0, 0)] * nof_re for _ in range(nof_ports)]
    for i in range(nof_re):
        for p in range(nof_ports):
            acc_r, acc_i = 0, 0
            for l in range(nof_layers):
                off = (i * nof_layers + l) * 2
                sr_i = struct.unpack("b", ci8_symbols[off:off + 1])[0]
                si_i = struct.unpack("b", ci8_symbols[off + 1:off + 2])[0]
                sr_h = fp32_to_fp24(float(sr_i))
                si_h = fp32_to_fp24(float(si_i))
                wr_h = bf16_to_fp24(weights_bf16[p][l][0])
                wi_h = bf16_to_fp24(weights_bf16[p][l][1])
                pr, pi = _c_mul_fp24(sr_h, si_h, wr_h, wi_h)
                acc_r = fp24_add(acc_r, pr)
                acc_i = fp24_add(acc_i, pi)
            out[p][i] = (fp24_to_bf16(acc_r), fp24_to_bf16(acc_i))
    return out
