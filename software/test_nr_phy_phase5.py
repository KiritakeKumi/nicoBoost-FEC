# SPDX-License-Identifier: GPL-3.0-only
"""Unit tests verifying nicoBoost-FEC Phase 5 (5A + 5B) golden models."""
from __future__ import annotations

import cmath
import math
import random
import struct
import unittest

from software.nr_phy_phase5 import (
    QAM_SCALING,
    bf16_to_fp32,
    dl_scramble_modulate_ci8,
    dmrs_type1_ch_est_fp24,
    equalize_mimo_fp24,
    fp24_add,
    fp24_mul,
    fp24_rcp,
    fp24_to_fp32,
    fp32_to_bf16,
    fp32_to_fp24,
    gold_generate_bits,
    pdsch_precode_fp24,
    ul_demap_descramble_fp24,
    ul_demap_descramble_fp32,
)


def _gold_naive(c_init: int, length: int, offset: int = 0) -> list[int]:
    total = 1600 + offset + length
    x1 = [0] * (total + 31)
    x2 = [0] * (total + 31)
    x1[0] = 1
    for i in range(31):
        x2[i] = (c_init >> i) & 1
    for n in range(total):
        x1[n + 31] = x1[n + 3] ^ x1[n]
        x2[n + 31] = x2[n + 3] ^ x2[n + 2] ^ x2[n + 1] ^ x2[n]
    return [x1[1600 + offset + i] ^ x2[1600 + offset + i] for i in range(length)]


class TestPhase5Golden(unittest.TestCase):
    def test_fp24_arithmetic_accuracy(self) -> None:
        rng = random.Random(20261207)
        for _ in range(300):
            a = rng.uniform(-100.0, 100.0)
            b = rng.uniform(-100.0, 100.0)
            ah, bh = fp32_to_fp24(a), fp32_to_fp24(b)
            # Mul
            got_m = fp24_to_fp32(fp24_mul(ah, bh))
            exp_m = a * b
            self.assertLess(abs(got_m - exp_m), max(1e-3, 3e-4 * abs(exp_m)))
            # Add
            got_a = fp24_to_fp32(fp24_add(ah, bh))
            exp_a = a + b
            self.assertLess(abs(got_a - exp_a), max(1e-3, 3e-4 * (abs(a) + abs(b))))
            # Reciprocal across huge dynamic range (1e-12 .. 1e+12)
            v = (10.0 ** rng.uniform(-12.0, 12.0)) * rng.choice([-1.0, 1.0])
            got_r = fp24_to_fp32(fp24_rcp(fp32_to_fp24(v)))
            exp_r = 1.0 / v
            self.assertLess(abs(got_r - exp_r) / abs(exp_r), 3e-4)

    def test_gold_prg_jump_exact(self) -> None:
        for c_init, offset, length in [
            (0, 0, 128),
            (0x12345678, 0, 256),
            ((0x4601 << 15) + 1, 137, 192),
            (0x7FFFFFFF, 8193, 64),
        ]:
            self.assertEqual(
                gold_generate_bits(c_init, length, offset),
                _gold_naive(c_init, length, offset),
            )

    def test_qam_mod_demap_roundtrip_and_fp24_parity(self) -> None:
        rng = random.Random(42)
        for q_m in (2, 4, 6, 8):
            n_re = 64
            e_bits = n_re * q_m
            raw_bytes = bytes(rng.getrandbits(8) for _ in range((e_bits + 7) // 8))
            c_init = (0x4601 << 15) + 1
            ci8 = dl_scramble_modulate_ci8(raw_bytes, e_bits, q_m, c_init, offset=48)
            scale = QAM_SCALING[q_m]
            nvar = 0.001  # 30 dB SNR -> 0 bit errors even on 256QAM
            syms_c = []
            syms_fp24 = []
            for i in range(n_re):
                re_i, im_i = struct.unpack("bb", ci8[2 * i:2 * i + 2])
                xr = re_i * scale + rng.gauss(0.0, math.sqrt(nvar / 2))
                xi = im_i * scale + rng.gauss(0.0, math.sqrt(nvar / 2))
                syms_c.append(complex(xr, xi))
                syms_fp24.append((fp32_to_fp24(xr), fp32_to_fp24(xi)))
            llrs_fp32 = ul_demap_descramble_fp32(syms_c, [nvar] * n_re, q_m, True, c_init, offset=48)
            llrs_fp24 = ul_demap_descramble_fp24(syms_fp24, [fp32_to_fp24(nvar)] * n_re, q_m, True, c_init, offset=48)
            max_diff = max(abs(a - b) for a, b in zip(llrs_fp32, llrs_fp24))
            self.assertLessEqual(max_diff, 1)
            # Check hard bits match original raw_bytes across ALL QPSK/16/64/256QAM!
            for k in range(e_bits):
                orig_bit = (raw_bytes[k >> 3] >> (7 - (k & 7))) & 1
                hard_bit = 1 if llrs_fp24[k] < 0 else 0
                self.assertEqual(hard_bit, orig_bit)

    def test_mimo_equalizer_1x2_and_2x2_lmmse(self) -> None:
        rng = random.Random(99)
        # 1-layer 2-Rx MRC
        n_re = 32
        y = [[], []]
        h = [[[]], [[]]]
        tx = [complex(rng.choice([-1, 1]) * QAM_SCALING[2], rng.choice([-1, 1]) * QAM_SCALING[2]) for _ in range(n_re)]
        for i in range(n_re):
            for p in range(2):
                hp = complex(rng.uniform(0.4, 1.2), rng.uniform(-0.8, 0.8))
                yp = hp * tx[i]
                h[p][0].append((fp32_to_bf16(hp.real), fp32_to_bf16(hp.imag)))
                y[p].append((fp32_to_bf16(yp.real), fp32_to_bf16(yp.imag)))
        eq_s, eq_nv, s_sum, s_cnt = equalize_mimo_fp24(y, h, [0.01, 0.01])
        self.assertEqual(s_cnt, n_re)
        for i in range(n_re):
            got = complex(fp24_to_fp32(eq_s[i][0]), fp24_to_fp32(eq_s[i][1]))
            self.assertLess(abs(got - tx[i]), 0.03)

        # 2-layer 2x2 LMMSE (well-conditioned channel)
        y2 = [[], []]
        h2 = [[[], []], [[], []]]
        tx2 = [
            (complex(0.707, -0.707), complex(-0.707, 0.707))
            for _ in range(n_re)
        ]
        for i in range(n_re):
            H = [[complex(1.0, 0.2), complex(0.1, -0.3)], [complex(-0.2, 0.4), complex(0.9, -0.1)]]
            for p in range(2):
                yp = H[p][0] * tx2[i][0] + H[p][1] * tx2[i][1]
                y2[p].append((fp32_to_bf16(yp.real), fp32_to_bf16(yp.imag)))
                for l in range(2):
                    h2[p][l].append((fp32_to_bf16(H[p][l].real), fp32_to_bf16(H[p][l].imag)))
        eq2, nv2, _, cnt2 = equalize_mimo_fp24(y2, h2, [0.005, 0.005])
        self.assertEqual(cnt2, 2 * n_re)
        for i in range(n_re):
            g0 = complex(fp24_to_fp32(eq2[2 * i][0]), fp24_to_fp32(eq2[2 * i][1]))
            g1 = complex(fp24_to_fp32(eq2[2 * i + 1][0]), fp24_to_fp32(eq2[2 * i + 1][1]))
            self.assertLess(abs(g0 - tx2[i][0]), 0.05)
            self.assertLess(abs(g1 - tx2[i][1]), 0.05)

    def test_dmrs_type1_ch_est_and_pdsch_precode(self) -> None:
        # 2-layer 2-Rx Type 1 DMRS on 4 PRBs (noiseless flat channel -> exact recovery!)
        nof_prb = 4
        n_pil = 6 * nof_prb
        c_init = 0x13579B
        seq = gold_generate_bits(c_init, 2 * n_pil, 0)
        s2 = 1.0 / math.sqrt(2.0)
        H_true = [[complex(0.8, -0.3), complex(-0.4, 0.6)], [complex(0.5, 0.7), complex(0.9, 0.2)]]
        rx_pil = [[], []]
        for m in range(n_pil):
            r = complex((1 - 2 * seq[2 * m]) * s2, (1 - 2 * seq[2 * m + 1]) * s2)
            wf1 = -1.0 if (m & 1) else 1.0
            for p in range(2):
                y = (H_true[p][0] + H_true[p][1] * wf1) * r
                rx_pil[p].append((fp32_to_bf16(y.real), fp32_to_bf16(y.imag)))
        h_est, nvars = dmrs_type1_ch_est_fp24(rx_pil, nof_prb, 2, c_init, 0, 1.0)
        for p in range(2):
            self.assertLess(nvars[p], 1e-3)
            for l in range(2):
                for sc in range(12 * nof_prb):
                    got = complex(bf16_to_fp32(h_est[p][l][sc][0]), bf16_to_fp32(h_est[p][l][sc][1]))
                    self.assertLess(abs(got - H_true[p][l]), 0.03)

        # PDSCH 2x2 precoder
        ci8 = bytes([1 & 0xFF, (-1) & 0xFF, 3 & 0xFF, (-3) & 0xFF])  # 1 RE, 2 layers
        W = [
            [(fp32_to_bf16(0.5), fp32_to_bf16(0.0)), (fp32_to_bf16(0.0), fp32_to_bf16(0.5))],
            [(fp32_to_bf16(0.0), fp32_to_bf16(-0.5)), (fp32_to_bf16(0.5), fp32_to_bf16(0.0))],
        ]
        prec = pdsch_precode_fp24(ci8, 1, 2, 2, W)
        # Port 0: (1-j)*0.5 + (3-3j)*(0.5j) = (0.5-0.5j) + (1.5+1.5j) = 2.0 + 1.0j
        p0 = complex(bf16_to_fp32(prec[0][0][0]), bf16_to_fp32(prec[0][0][1]))
        self.assertLess(abs(p0 - complex(2.0, 1.0)), 0.05)


if __name__ == "__main__":
    unittest.main()
