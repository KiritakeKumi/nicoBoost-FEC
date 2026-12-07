# SPDX-License-Identifier: GPL-3.0-only
"""Generate bit-exact golden test vectors for nicoBoost-FEC Phase 5B RTL verification:
  1. nr_mimo_equalizer (1x1, 1x2, 1x4 MRC/ZF + 2x2, 2x4 LMMSE, incl. edge/singular REs)
  2. nr_dmrs_ch_est    (1L & 2L OCC/CDM on nof_prb=4 and 51, non-zero pilot_offset & beta!=1)
  3. nr_pdsch_precoder (1x1, 1x2, 2x2, 2x4 ci8_t [-15..+15] -> cbf16_t)
"""
from __future__ import annotations

import argparse
import math
import os
import random
import struct
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from software.nr_phy_phase5 import (
    QAM_SCALING,
    bf16_to_fp32,
    dmrs_type1_ch_est_fp24,
    equalize_mimo_fp24,
    fp24_add,
    fp24_is_inf,
    fp24_to_fp32,
    fp32_to_bf16,
    fp32_to_bits,
    fp32_to_fp24,
    gold_generate_bits,
    pdsch_precode_fp24,
)


def _c_to_bf16(z: complex) -> tuple[int, int]:
    return fp32_to_bf16(z.real), fp32_to_bf16(z.imag)


def gen_equalizer_vectors(out_dir: str) -> int:
    rng = random.Random(20260501)
    cases = []

    # Case 0: 1x1 MRC/ZF with normal REs + zero-channel RE + tx_scaling != 1.0
    n_re = 48
    y = [[]]
    h = [[[]]]
    for i in range(n_re):
        if i in (0, 17, 47):
            hp = 0.0 + 0.0j
            yp = complex(rng.uniform(-1, 1), rng.uniform(-1, 1))
        else:
            tx = complex(rng.choice([-3, -1, 1, 3]) * QAM_SCALING[4],
                         rng.choice([-3, -1, 1, 3]) * QAM_SCALING[4])
            hp = complex(rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5))
            if abs(hp) < 0.2:
                hp += 0.5
            yp = hp * tx + complex(rng.gauss(0, 0.05), rng.gauss(0, 0.05))
        y[0].append(_c_to_bf16(yp))
        h[0][0].append(_c_to_bf16(hp))
    cases.append(("eq_1x1", 1, 1, 0.875, [0.02, 0.0, 0.0, 0.0], y, h))

    # Case 1: 1x2 MRC/ZF with partial zero-channel port, all-zero RE, unequal nvar
    n_re = 48
    y = [[], []]
    h = [[[]], [[]]]
    for i in range(n_re):
        tx = complex(rng.choice([-7, -5, -3, -1, 1, 3, 5, 7]) * QAM_SCALING[6],
                     rng.choice([-7, -5, -3, -1, 1, 3, 5, 7]) * QAM_SCALING[6])
        for p in range(2):
            if i == 5 or (i == 12 and p == 0) or (i == 13 and p == 1):
                hp = 0.0 + 0.0j
            else:
                hp = complex(rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2))
            yp = hp * tx + complex(rng.gauss(0, 0.04), rng.gauss(0, 0.04))
            y[p].append(_c_to_bf16(yp))
            h[p][0].append(_c_to_bf16(hp))
    cases.append(("eq_1x2", 1, 2, 1.0, [0.015, 0.035, 0.0, 0.0], y, h))

    # Case 2: 1x4 MRC/ZF with one port nvar=0 (abnormal skip!), dead ports, tx_scaling=0.707
    n_re = 64
    y = [[] for _ in range(4)]
    h = [[[]] for _ in range(4)]
    for i in range(n_re):
        tx = complex(rng.uniform(-1.0, 1.0), rng.uniform(-1.0, 1.0))
        for p in range(4):
            if i == 10 or (i == 22 and p in (0, 1, 3)):
                hp = 0.0 + 0.0j
            else:
                hp = complex(rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5))
            yp = hp * tx + complex(rng.gauss(0, 0.03), rng.gauss(0, 0.03))
            y[p].append(_c_to_bf16(yp))
            h[p][0].append(_c_to_bf16(hp))
    cases.append(("eq_1x4", 1, 4, 0.70710678, [0.01, 0.025, 0.0, 0.018], y, h))

    # Case 3: 2x2 LMMSE (well-conditioned + rank-1/singular + zero-layer + all-zero REs)
    n_re = 64
    y = [[], []]
    h = [[[], []], [[], []]]
    for i in range(n_re):
        tx0 = complex(rng.choice([-1, 1]) * QAM_SCALING[2], rng.choice([-1, 1]) * QAM_SCALING[2])
        tx1 = complex(rng.choice([-1, 1]) * QAM_SCALING[2], rng.choice([-1, 1]) * QAM_SCALING[2])
        if i == 4:
            # Zero layer 0 channel
            H = [[0.0j, 0.8 + 0.2j], [0.0j, -0.5 + 0.7j]]
        elif i == 9:
            # Zero layer 1 channel
            H = [[0.9 - 0.1j, 0.0j], [0.4 + 0.6j, 0.0j]]
        elif i == 15:
            # Rank-1 identical columns (high interference, still positive regularized det)
            c = 0.7 + 0.3j
            H = [[c, c], [c, c]]
        elif i == 23:
            # All-zero channel
            H = [[0.0j, 0.0j], [0.0j, 0.0j]]
        else:
            H = [
                [complex(rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2)),
                 complex(rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2))],
                [complex(rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2)),
                 complex(rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2))],
            ]
        for p in range(2):
            yp = H[p][0] * tx0 + H[p][1] * tx1 + complex(rng.gauss(0, 0.04), rng.gauss(0, 0.04))
            y[p].append(_c_to_bf16(yp))
            for l in range(2):
                h[p][l].append(_c_to_bf16(H[p][l]))
    cases.append(("eq_2x2", 2, 2, 1.0, [0.008, 0.012, 0.0, 0.0], y, h))

    # Case 4: 2x4 LMMSE (4 Rx ports, unequal nvar across 4 ports -> nv_max = 0.04, singular & normal)
    n_re = 64
    y = [[] for _ in range(4)]
    h = [[[], []] for _ in range(4)]
    for i in range(n_re):
        tx0 = complex(rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2))
        tx1 = complex(rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2))
        for p in range(4):
            if i == 7:
                h0, h1 = 0.0j, 0.0j
            elif i == 31:
                h0 = complex(rng.uniform(-1.0, 1.0), rng.uniform(-1.0, 1.0))
                h1 = 0.0j
            else:
                h0 = complex(rng.uniform(-1.3, 1.3), rng.uniform(-1.3, 1.3))
                h1 = complex(rng.uniform(-1.3, 1.3), rng.uniform(-1.3, 1.3))
            yp = h0 * tx0 + h1 * tx1 + complex(rng.gauss(0, 0.05), rng.gauss(0, 0.05))
            y[p].append(_c_to_bf16(yp))
            h[p][0].append(_c_to_bf16(h0))
            h[p][1].append(_c_to_bf16(h1))
    cases.append(("eq_2x4", 2, 4, 1.0, [0.015, 0.040, 0.009, 0.022], y, h))

    # Case 5: 2x2 with zero noise variance -> all REs invalid (sinr_valid_cnt == 0)
    n_re = 8
    y = [[_c_to_bf16(0.5 + 0.2j) for _ in range(n_re)] for _ in range(2)]
    h = [[[_c_to_bf16(1.0 + 0.0j) for _ in range(n_re)],
          [_c_to_bf16(0.0 + 1.0j) for _ in range(n_re)]] for _ in range(2)]
    cases.append(("eq_2x2_nv0", 2, 2, 1.0, [0.0, 0.0, 0.0, 0.0], y, h))

    # Case 6..9: Boundary N=1, N=2, N=3 (tests 3-way SINR accumulator flush) & 2x2 N=1
    cases.append(("eq_1x1_n1", 1, 1, 1.0, [0.05, 0.0, 0.0, 0.0],
                  [[_c_to_bf16(0.6 - 0.4j)]], [[[_c_to_bf16(0.9 + 0.3j)]]]))
    cases.append(("eq_1x2_n2", 1, 2, 1.0, [0.02, 0.03, 0.0, 0.0],
                  [[_c_to_bf16(0.5 + 0.5j), _c_to_bf16(-0.3 + 0.8j)],
                   [_c_to_bf16(0.2 - 0.7j), _c_to_bf16(0.6 + 0.1j)]],
                  [[[_c_to_bf16(1.0 + 0.1j), _c_to_bf16(0.7 - 0.2j)]],
                   [[_c_to_bf16(0.4 + 0.8j), _c_to_bf16(-0.5 + 0.6j)]]]))
    cases.append(("eq_1x4_n3", 1, 4, 1.0, [0.01, 0.02, 0.03, 0.04],
                  [[_c_to_bf16(0.3 + 0.1j * p + 0.2j * i) for i in range(3)] for p in range(4)],
                  [[[_c_to_bf16(0.8 - 0.1j * p + 0.1 * i) for i in range(3)]] for p in range(4)]))
    cases.append(("eq_2x2_n1", 2, 2, 1.0, [0.01, 0.02, 0.0, 0.0],
                  [[_c_to_bf16(0.4 + 0.7j)], [_c_to_bf16(-0.5 + 0.3j)]],
                  [[[_c_to_bf16(1.0 + 0.2j)], [_c_to_bf16(0.1 - 0.4j)]],
                   [[_c_to_bf16(-0.2 + 0.5j)], [_c_to_bf16(0.9 - 0.1j)]]]))

    path = os.path.join(out_dir, "eq_vectors.txt")
    with open(path, "w", encoding="ascii") as f:
        f.write(f"{len(cases)}\n")
        for name, n_layers, n_ports, tx_sc, nvars, y_p, h_pl in cases:
            n_re = len(y_p[0])
            eq_syms, eq_nvars, sinr_sum, sinr_cnt = equalize_mimo_fp24(
                y_p, h_pl, nvars[:n_ports], tx_scaling=tx_sc
            )
            tx_h = fp32_to_fp24(tx_sc)
            nv_h = [fp32_to_fp24(v) for v in nvars]
            sinr_sum_bits = fp32_to_bits(sinr_sum)
            f.write(
                f"{name} {n_re} {n_layers} {n_ports} {tx_h:06x} "
                f"{nv_h[0]:06x} {nv_h[1]:06x} {nv_h[2]:06x} {nv_h[3]:06x} "
                f"{sinr_cnt} {sinr_sum_bits:08x}\n"
            )
            for i in range(n_re):
                vals = []
                for p in range(4):
                    if p < n_ports:
                        yr, yi = y_p[p][i]
                        h0r, h0i = h_pl[p][0][i]
                        h1r, h1i = h_pl[p][1][i] if n_layers == 2 else (0, 0)
                    else:
                        yr = yi = h0r = h0i = h1r = h1i = 0
                    vals.append(f"{yr:04x} {yi:04x} {h0r:04x} {h0i:04x} {h1r:04x} {h1i:04x}")
                f.write(" ".join(vals) + "\n")
            for k in range(n_re * n_layers):
                er, ei = eq_syms[k]
                env = eq_nvars[k]
                f.write(f"{er:06x} {ei:06x} {env:06x}\n")
    return len(cases)


def gen_dmrs_vectors(out_dir: str) -> int:
    rng = random.Random(20260502)
    configs = [
        # (name, nof_prb, nof_layers, c_init, pilot_offset, beta_scale, noise_std)
        ("dmrs_1prb_2l_min",       1, 2, 0x000001,   3, 1.0,        0.02),
        ("dmrs_4prb_1l_clean",     4, 1, 0x13579B,   0, 1.0,        0.0),
        ("dmrs_4prb_2l_occ",       4, 2, 0x2468ACE, 17, 1.41421356, 0.04),
        ("dmrs_51prb_1l_20mhz",   51, 1, 0x7654321,103, 0.85,       0.05),
        ("dmrs_51prb_2l_20mhz",   51, 2, 0x5A3C9E1,255, 1.25,       0.06),
        ("dmrs_275prb_2l_100mhz",275, 2, 0x3F1E2D3,511, 0.70710678, 0.03),
    ]
    s2 = 1.0 / math.sqrt(2.0)

    path = os.path.join(out_dir, "dmrs_vectors.txt")
    with open(path, "w", encoding="ascii") as f:
        f.write(f"{len(configs)}\n")
        for name, nof_prb, nof_layers, c_init, pil_off, beta, nstd in configs:
            n_pil = 6 * nof_prb
            n_sc = 12 * nof_prb
            seq = gold_generate_bits(c_init, 2 * n_pil, 2 * pil_off)
            rx_pil = []
            for m in range(n_pil):
                r = complex((1 - 2 * seq[2 * m]) * s2, (1 - 2 * seq[2 * m + 1]) * s2)
                # Mildly frequency-selective channel across PRBs
                ang0 = 0.03 * m + 0.4
                ang1 = -0.025 * m + 1.1
                h0 = 0.9 * complex(math.cos(ang0), math.sin(ang0))
                h1 = 0.75 * complex(math.cos(ang1), math.sin(ang1))
                wf1 = -1.0 if (m & 1) else 1.0
                if nof_layers == 1:
                    y = (1.0 / beta) * h0 * r
                else:
                    y = (1.0 / beta) * (h0 + wf1 * h1) * r
                if nstd > 0.0:
                    y += complex(rng.gauss(0, nstd), rng.gauss(0, nstd))
                rx_pil.append(_c_to_bf16(y))

            h_est, nvars = dmrs_type1_ch_est_fp24(
                [rx_pil], nof_prb, nof_layers, c_init, pil_off, beta
            )
            beta_h = fp32_to_fp24(beta)
            nv_bits = fp32_to_bits(nvars[0])
            f.write(
                f"{name} {nof_prb} {nof_layers} {c_init:08x} {pil_off} {beta_h:06x} {nv_bits:08x}\n"
            )
            for m in range(n_pil):
                f.write(f"{rx_pil[m][0]:04x} {rx_pil[m][1]:04x}\n")
            for l in range(nof_layers):
                for sc in range(n_sc):
                    hr, hi = h_est[0][l][sc]
                    f.write(f"{l} {hr:04x} {hi:04x}\n")
    return len(configs)


def gen_precoder_vectors(out_dir: str) -> int:
    rng = random.Random(20260503)
    configs = [
        ("prec_1x1_n1", 1, 1, 1),
        ("prec_1x1",   64, 1, 1),
        ("prec_1x2",   64, 1, 2),
        ("prec_2x2",   64, 2, 2),
        ("prec_2x4",  128, 2, 4),
    ]
    ci8_vals = list(range(-15, 16))  # Full [-15..+15] including 0 and all 256QAM odd levels

    path = os.path.join(out_dir, "prec_vectors.txt")
    with open(path, "w", encoding="ascii") as f:
        f.write(f"{len(configs)}\n")
        for name, nof_re, nof_layers, nof_ports in configs:
            W = []
            for p in range(4):
                row = []
                for l in range(2):
                    if p < nof_ports and l < nof_layers:
                        wr = fp32_to_bf16(rng.uniform(-0.85, 0.85))
                        wi = fp32_to_bf16(rng.uniform(-0.85, 0.85))
                    else:
                        wr, wi = 0, 0
                    row.append((wr, wi))
                W.append(row)

            ci8 = bytearray()
            syms_in = []
            for i in range(nof_re):
                if i < len(ci8_vals):
                    l0r = ci8_vals[i]
                    l0i = ci8_vals[(len(ci8_vals) - 1) - i]
                else:
                    l0r = rng.choice(ci8_vals)
                    l0i = rng.choice(ci8_vals)
                if nof_layers == 2:
                    l1r = rng.choice(ci8_vals)
                    l1i = rng.choice(ci8_vals)
                    ci8.extend([l0r & 0xFF, l0i & 0xFF, l1r & 0xFF, l1i & 0xFF])
                else:
                    l1r = rng.choice(ci8_vals)  # non-zero junk to verify DUT ignores l1 in 1L mode!
                    l1i = rng.choice(ci8_vals)
                    ci8.extend([l0r & 0xFF, l0i & 0xFF])
                syms_in.append((l0r & 0xFF, l0i & 0xFF, l1r & 0xFF, l1i & 0xFF))

            W_active = [[W[p][l] for l in range(nof_layers)] for p in range(nof_ports)]
            prec = pdsch_precode_fp24(bytes(ci8), nof_re, nof_layers, nof_ports, W_active)

            w_str = " ".join(f"{W[p][l][0]:04x} {W[p][l][1]:04x}" for p in range(4) for l in range(2))
            f.write(f"{name} {nof_re} {nof_layers} {nof_ports} {w_str}\n")
            for i in range(nof_re):
                l0r, l0i, l1r, l1i = syms_in[i]
                out_str = " ".join(
                    f"{prec[p][i][0]:04x} {prec[p][i][1]:04x}" if p < nof_ports else "0000 0000"
                    for p in range(4)
                )
                f.write(f"{l0r:02x} {l0i:02x} {l1r:02x} {l1i:02x} {out_str}\n")
    return len(configs)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", required=True)
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    n_eq = gen_equalizer_vectors(args.out_dir)
    n_dmrs = gen_dmrs_vectors(args.out_dir)
    n_prec = gen_precoder_vectors(args.out_dir)
    print(f"Generated Phase 5B vectors: eq={n_eq}, dmrs={n_dmrs}, prec={n_prec} in {args.out_dir}")


if __name__ == "__main__":
    main()
