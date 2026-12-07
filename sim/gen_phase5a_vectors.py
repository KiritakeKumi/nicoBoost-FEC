# SPDX-License-Identifier: GPL-3.0-only
"""Generate bit-exact golden test vectors for Phase 5A RTL verification (sim/tb_nr_phase5a.sv).

Uses software/nr_phy_phase5.py directly as the single source of truth for:
  1. FP24 arithmetic (fp24_mul, fp24_add, fp24_rcp)
  2. TS 38.211 Gold PRG (nr_gold_prg, OUT_BITS=64 and OUT_BITS=8)
  3. DL Gold Scrambler + QAM ci8_t Modulator (nr_qam_modulator)
  4. UL Max-Log-MAP QAM Soft Demapper + Gold Descrambler (nr_qam_demapper)
  5. End-to-End Modulator -> Channel -> Demapper roundtrip
"""
from __future__ import annotations

import argparse
import math
import os
import random
import struct
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from software.nr_phy_phase5 import (  # noqa: E402
    FP24_NEG_INF,
    FP24_ONE,
    FP24_POS_INF,
    FP24_TWO,
    FP24_ZERO,
    QAM_CI8_TABLES,
    QAM_SCALING,
    dl_scramble_modulate_ci8,
    fp24_add,
    fp24_mul,
    fp24_rcp,
    fp32_to_fp24,
    gold_generate_bits,
    ul_demap_descramble_fp24,
)


def dl_modulate_ci8_noscram(coded_bits_msb: bytes, e_bits: int, q_m: int) -> bytes:
    """Reference QAM ci8_t mapper with scram_en=0."""
    assert e_bits % q_m == 0
    tbl = QAM_CI8_TABLES[q_m]
    out = bytearray()
    for s in range(e_bits // q_m):
        idx = 0
        for j in range(q_m):
            k = s * q_m + j
            b = (coded_bits_msb[k >> 3] >> (7 - (k & 7))) & 1
            idx = (idx << 1) | b
        re_i, im_i = tbl[idx]
        out.append(re_i & 0xFF)
        out.append(im_i & 0xFF)
    return bytes(out)


def bytes_to_256b_beats_hex(data: bytes) -> list[str]:
    """Pack little-endian byte stream into 256-bit (64 hex char) beats, zero-padded."""
    n_beats = (len(data) + 31) // 32
    beats = []
    for b in range(n_beats):
        chunk = data[b * 32:(b + 1) * 32]
        chunk = chunk + bytes(32 - len(chunk))
        # Little-endian: byte 0 is LSB [7:0], byte 31 is MSB [255:248]
        val = int.from_bytes(chunk, "little")
        beats.append(f"{val:064x}")
    return beats


def gen_fp24_vectors(out_dir: Path) -> dict[str, int]:
    rng = random.Random(20261207)

    # Corner operands
    corners = [
        FP24_ZERO,
        0x800000,  # -0.0
        FP24_ONE,
        0xBF8000,  # -1.0
        FP24_TWO,
        0xC00000,  # -2.0
        fp32_to_fp24(0.5),
        fp32_to_fp24(-0.5),
        fp32_to_fp24(3.14159265),
        fp32_to_fp24(-3.14159265),
        fp32_to_fp24(1e-12),
        fp32_to_fp24(-1e-12),
        fp32_to_fp24(1e12),
        fp32_to_fp24(-1e12),
        fp32_to_fp24(2.0 ** -60),
        fp32_to_fp24(2.0 ** 60),
        fp32_to_fp24(2.0 ** 120),
        fp32_to_fp24(2.0 ** -120),
        FP24_POS_INF,
        FP24_NEG_INF,
        0x3F8001,  # 1 + 1 ulp
        0x3FFFFF,  # 2 - 1 ulp
        0x7F7FFF,  # max finite
        0x008000,  # min normal (exp=1, mant=0)
        0x008001,  # min normal + 1 ulp
    ]

    mul_vecs: list[tuple[int, int, int]] = []
    add_vecs: list[tuple[int, int, int]] = []
    rcp_vecs: list[tuple[int, int]] = []

    # Corner pairs for mul & add
    for i in range(len(corners)):
        a = corners[i]
        b = corners[(i * 7 + 3) % len(corners)]
        mul_vecs.append((a, b, fp24_mul(a, b)))
        add_vecs.append((a, b, fp24_add(a, b)))
        # Exact cancellation & self-add
        neg_a = (a ^ 0x800000) if ((a >> 15) & 0xFF) != 0 else 0
        add_vecs.append((a, neg_a, fp24_add(a, neg_a)))
        add_vecs.append((a, a, fp24_add(a, a)))

    # Corner values for rcp (note: exclude exp==252 non-pow2? Check exact range!)
    for a in corners:
        rcp_vecs.append((a, fp24_rcp(a)))

    # Specific powers of 2 for rcp
    for exp_p in range(-120, 121, 5):
        h = fp32_to_fp24(math.ldexp(1.0, exp_p))
        rcp_vecs.append((h, fp24_rcp(h)))
        h_neg = fp32_to_fp24(-math.ldexp(1.0, exp_p))
        rcp_vecs.append((h_neg, fp24_rcp(h_neg)))

    # 200 randomized tests for mul, add, rcp across huge dynamic range (1e-12..1e+12)
    for _ in range(200):
        a = fp32_to_fp24(rng.uniform(-100.0, 100.0))
        b = fp32_to_fp24(rng.uniform(-100.0, 100.0))
        mul_vecs.append((a, b, fp24_mul(a, b)))
        add_vecs.append((a, b, fp24_add(a, b)))

        v_mag = 10.0 ** rng.uniform(-12.0, 12.0)
        v = fp32_to_fp24(v_mag * rng.choice([-1.0, 1.0]))
        rcp_vecs.append((v, fp24_rcp(v)))

    # Additional close-exponent add tests (trigger LZC normalization)
    for _ in range(50):
        base = rng.uniform(0.5, 10.0)
        delta = rng.uniform(-0.05, 0.05)
        a = fp32_to_fp24(base)
        b = fp32_to_fp24(-(base + delta))
        add_vecs.append((a, b, fp24_add(a, b)))

    with open(out_dir / "fp24_mul.txt", "w", encoding="ascii") as f:
        f.write(f"{len(mul_vecs)}\n")
        for a, b, y in mul_vecs:
            f.write(f"{a:06x} {b:06x} {y:06x}\n")

    with open(out_dir / "fp24_add.txt", "w", encoding="ascii") as f:
        f.write(f"{len(add_vecs)}\n")
        for a, b, y in add_vecs:
            f.write(f"{a:06x} {b:06x} {y:06x}\n")

    with open(out_dir / "fp24_rcp.txt", "w", encoding="ascii") as f:
        f.write(f"{len(rcp_vecs)}\n")
        for a, y in rcp_vecs:
            f.write(f"{a:06x} {y:06x}\n")

    return {"mul": len(mul_vecs), "add": len(add_vecs), "rcp": len(rcp_vecs)}


def gen_gold_vectors(out_dir: Path) -> int:
    c_inits = [0, 0x12345678, (0x4601 << 15) + 1, 0x7FFFFFFF]
    offsets = [0, 137, 8193]
    cases = []
    for ci in c_inits:
        for off in offsets:
            bits = gold_generate_bits(ci, 256, off)
            # Pack into 4 x 64-bit words where word[k] = bits[w*64 + k]
            words64 = []
            for w in range(4):
                val = 0
                for k in range(64):
                    val |= (bits[w * 64 + k] & 1) << k
                words64.append(val)
            cases.append((ci, off, words64))

    with open(out_dir / "gold_vecs.txt", "w", encoding="ascii") as f:
        f.write(f"{len(cases)}\n")
        for ci, off, words64 in cases:
            f.write(f"{ci:08x} {off:06x} " + " ".join(f"{w:016x}" for w in words64) + "\n")
    return len(cases)


def gen_mod_vectors(out_dir: Path) -> int:
    rng = random.Random(5100)
    configs = [
        # (q_m, e_bits, scram_en, c_init, offset, bp_mode)
        # QPSK
        (2, 2,   0, 0,                  0,   0),
        (2, 10,  1, 0x12345678,         0,   1),
        (2, 32,  1, (0x4601 << 15) + 1, 48,  2),
        (2, 258, 1, 0x7FFFFFFF,         137, 1),
        (2, 520, 0, 0,                  0,   2),
        # 16QAM
        (4, 4,   0, 0,                  0,   0),
        (4, 28,  1, 0x12345678,         48,  1),
        (4, 64,  1, (0x4601 << 15) + 1, 0,   2),
        (4, 276, 1, 0x7FFFFFFF,         137, 1),
        (4, 540, 1, 0x00ABCDEF,         48,  2),
        # 64QAM (non-aligned 6-bit & 256-bit straddling!)
        (6, 6,   0, 0,                  0,   0),
        (6, 42,  1, 0x12345678,         0,   1),
        (6, 96,  1, (0x4601 << 15) + 1, 48,  2),
        (6, 258, 1, 0x7FFFFFFF,         137, 1),
        (6, 270, 1, (0x4601 << 15) + 1, 48,  2),
        (6, 600, 0, 0,                  0,   1),
        # 256QAM
        (8, 8,   0, 0,                  0,   0),
        (8, 56,  1, 0x12345678,         137, 1),
        (8, 128, 1, (0x4601 << 15) + 1, 48,  2),
        (8, 264, 1, 0x7FFFFFFF,         0,   1),
        (8, 640, 1, 0x55AA1234,         137, 2),
    ]

    with open(out_dir / "mod_vecs.txt", "w", encoding="ascii") as f:
        f.write(f"{len(configs)}\n")
        for q_m, e_bits, scram_en, c_init, offset, bp_mode in configs:
            n_bytes = (e_bits + 7) // 8
            raw = bytearray(rng.getrandbits(8) for _ in range(n_bytes))
            # Zero unused trailing bits in last byte for cleanliness
            rem_b = e_bits & 7
            if rem_b != 0:
                mask = (0xFF << (8 - rem_b)) & 0xFF
                raw[-1] &= mask
            raw_bytes = bytes(raw)
            if scram_en:
                ci8 = dl_scramble_modulate_ci8(raw_bytes, e_bits, q_m, c_init, offset)
            else:
                ci8 = dl_modulate_ci8_noscram(raw_bytes, e_bits, q_m)

            in_beats = bytes_to_256b_beats_hex(raw_bytes)
            out_beats = bytes_to_256b_beats_hex(ci8)
            f.write(f"{q_m} {e_bits} {scram_en} {c_init:08x} {offset} {bp_mode} {len(in_beats)} {len(out_beats)}\n")
            for b in in_beats:
                f.write(f"{b}\n")
            for b in out_beats:
                f.write(f"{b}\n")
    return len(configs)


def gen_demap_vectors(out_dir: Path) -> int:
    rng = random.Random(5200)
    configs = [
        # (q_m, nof_re, scram_en, c_init, offset, bp_mode, inject_corners)
        # QPSK
        (2, 1,  0, 0,                  0,   0, 0),
        (2, 7,  1, 0x12345678,         0,   1, 1),
        (2, 16, 1, (0x4601 << 15) + 1, 48,  2, 0),
        (2, 33, 1, 0x7FFFFFFF,         137, 1, 1),
        # 16QAM
        (4, 1,  0, 0,                  0,   0, 0),
        (4, 7,  1, 0x12345678,         48,  1, 1),
        (4, 8,  1, (0x4601 << 15) + 1, 0,   2, 0),
        (4, 21, 1, 0x7FFFFFFF,         137, 1, 1),
        # 64QAM (test exact 32B & 6-byte spillover tails!)
        (6, 1,  0, 0,                  0,   0, 0),
        (6, 5,  1, 0x12345678,         0,   1, 0),
        (6, 6,  1, (0x4601 << 15) + 1, 48,  2, 1),  # 36B = 32B + 4B spill!
        (6, 11, 1, 0x7FFFFFFF,         137, 1, 1),  # 66B = 32+32+2B spill!
        (6, 16, 1, 0x11223344,         48,  2, 0),  # 96B = exact 3 beats!
        (6, 37, 0, 0,                  0,   1, 1),
        # 256QAM
        (8, 1,  0, 0,                  0,   0, 0),
        (8, 3,  1, 0x12345678,         137, 1, 1),
        (8, 4,  1, (0x4601 << 15) + 1, 48,  2, 0),  # exact 32B = 1 beat
        (8, 13, 1, 0x7FFFFFFF,         0,   1, 1),
        (8, 40, 1, 0x55AA1234,         137, 2, 1),
    ]

    with open(out_dir / "demap_vecs.txt", "w", encoding="ascii") as f:
        f.write(f"{len(configs)}\n")
        for q_m, nof_re, scram_en, c_init, offset, bp_mode, inject_corners in configs:
            syms = []
            nvars = []
            for i in range(nof_re):
                if inject_corners and i < 6:
                    if i == 0:
                        re_h, im_h, nv_h = fp32_to_fp24(0.5), fp32_to_fp24(-0.5), FP24_ZERO
                    elif i == 1:
                        re_h, im_h, nv_h = fp32_to_fp24(0.3), fp32_to_fp24(0.7), FP24_POS_INF
                    elif i == 2:
                        re_h, im_h, nv_h = fp32_to_fp24(-0.9), fp32_to_fp24(0.2), fp32_to_fp24(-0.05)
                    elif i == 3:
                        re_h, im_h, nv_h = fp32_to_fp24(1.4), fp32_to_fp24(-1.4), fp32_to_fp24(1e-5)
                    elif i == 4:
                        re_h, im_h, nv_h = fp32_to_fp24(0.0), fp32_to_fp24(-0.0), fp32_to_fp24(0.02)
                    else:
                        re_h, im_h, nv_h = fp32_to_fp24(5.0), fp32_to_fp24(-5.0), fp32_to_fp24(1e4)
                else:
                    re_h = fp32_to_fp24(rng.uniform(-1.6, 1.6))
                    im_h = fp32_to_fp24(rng.uniform(-1.6, 1.6))
                    nv_h = fp32_to_fp24(10.0 ** rng.uniform(-3.0, 0.5))
                syms.append((re_h, im_h))
                nvars.append(nv_h)

            llrs = ul_demap_descramble_fp24(syms, nvars, q_m, bool(scram_en), c_init, offset)
            llr_bytes = bytes(x & 0xFF for x in llrs)
            out_beats = bytes_to_256b_beats_hex(llr_bytes)

            f.write(f"{q_m} {nof_re} {scram_en} {c_init:08x} {offset} {bp_mode} {len(out_beats)}\n")
            for i in range(nof_re):
                re_h, im_h = syms[i]
                nv_h = nvars[i]
                # Pack per-RE expected 64-bit LLR word
                re_word = 0
                for k in range(q_m):
                    re_word |= (llrs[i * q_m + k] & 0xFF) << (k * 8)
                f.write(f"{re_h:06x} {im_h:06x} {nv_h:06x} {re_word:016x}\n")
            for b in out_beats:
                f.write(f"{b}\n")
    return len(configs)


def gen_e2e_vectors(out_dir: Path) -> int:
    rng = random.Random(5300)
    cases = [
        (2, 64, (0x4601 << 15) + 1, 48,  0.01),
        (4, 48, 0x12345678,         137, 0.005),
        (6, 53, 0x7FFFFFFF,         48,  0.002),
        (8, 45, (0x4601 << 15) + 1, 137, 0.001),
    ]
    with open(out_dir / "e2e_vecs.txt", "w", encoding="ascii") as f:
        f.write(f"{len(cases)}\n")
        for q_m, n_re, c_init, offset, nvar in cases:
            e_bits = n_re * q_m
            n_bytes = (e_bits + 7) // 8
            raw = bytearray(rng.getrandbits(8) for _ in range(n_bytes))
            rem_b = e_bits & 7
            if rem_b != 0:
                raw[-1] &= (0xFF << (8 - rem_b)) & 0xFF
            raw_bytes = bytes(raw)
            ci8 = dl_scramble_modulate_ci8(raw_bytes, e_bits, q_m, c_init, offset)

            scale = QAM_SCALING[q_m]
            nv_h = fp32_to_fp24(nvar)
            noise_re_h = []
            noise_im_h = []
            syms_fp24 = []
            for i in range(n_re):
                re_i, im_i = struct.unpack("bb", ci8[2 * i:2 * i + 2])
                nr = fp32_to_fp24(rng.gauss(0.0, math.sqrt(nvar / 2.0)))
                ni = fp32_to_fp24(rng.gauss(0.0, math.sqrt(nvar / 2.0)))
                noise_re_h.append(nr)
                noise_im_h.append(ni)
                # Exact hardware channel model: fp24_add(fp24_mul(s8_to_fp24(ci8), scale_fp24), noise_fp24)
                xr = fp24_add(fp24_mul(fp32_to_fp24(float(re_i)), fp32_to_fp24(scale)), nr)
                xi = fp24_add(fp24_mul(fp32_to_fp24(float(im_i)), fp32_to_fp24(scale)), ni)
                syms_fp24.append((xr, xi))

            llrs = ul_demap_descramble_fp24(syms_fp24, [nv_h] * n_re, q_m, True, c_init, offset)
            # Sanity check: 0 bit errors!
            for k in range(e_bits):
                orig_bit = (raw_bytes[k >> 3] >> (7 - (k & 7))) & 1
                hard_bit = 1 if llrs[k] < 0 else 0
                assert hard_bit == orig_bit, f"E2E golden mismatch q_m={q_m} k={k}"

            in_beats = bytes_to_256b_beats_hex(raw_bytes)
            llr_bytes = bytes(x & 0xFF for x in llrs)
            out_beats = bytes_to_256b_beats_hex(llr_bytes)
            scale_h = fp32_to_fp24(scale)
            f.write(
                f"{q_m} {n_re} {e_bits} {c_init:08x} {offset} {scale_h:06x} {nv_h:06x} "
                f"{len(in_beats)} {len(out_beats)}\n"
            )
            for b in in_beats:
                f.write(f"{b}\n")
            for i in range(n_re):
                f.write(f"{noise_re_h[i]:06x} {noise_im_h[i]:06x}\n")
            for b in out_beats:
                f.write(f"{b}\n")
    return len(cases)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", type=Path, required=True)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    fp_cnts = gen_fp24_vectors(args.out_dir)
    gold_cnt = gen_gold_vectors(args.out_dir)
    mod_cnt = gen_mod_vectors(args.out_dir)
    demap_cnt = gen_demap_vectors(args.out_dir)
    e2e_cnt = gen_e2e_vectors(args.out_dir)

    print(
        f"Generated Phase 5A vectors in {args.out_dir}: "
        f"fp24(mul={fp_cnts['mul']}, add={fp_cnts['add']}, rcp={fp_cnts['rcp']}), "
        f"gold={gold_cnt}, mod={mod_cnt}, demap={demap_cnt}, e2e={e2e_cnt}"
    )


if __name__ == "__main__":
    main()
