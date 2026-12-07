# SPDX-License-Identifier: GPL-3.0-only
"""Generate comprehensive golden vectors for nr_ldpc_encode_chain (CRC-24B +
Filler Padding + Full NR LDPC Encoder + 3GPP TS 38.212 5.4.2 Rate Matcher & Bit
Interleaver) directly from software/nr_ldpc.py.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import random
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "software"))

import nr_ldpc as ldpc
import nr_ldpc_tables as tables

DATA_WIDTH = 256


@dataclass(frozen=True)
class ChainCase:
    name: str
    bg: int
    z: int
    rv: int
    q_m: int
    e: int
    ncb: int          # 0 means full n_short * Z
    n_filler: int
    crc_req: int      # 0 = NONE, 1 = ATTACH_24B
    rm_bypass: int    # 0 = normal RM, 1 = force bypass


def _pack_lsb_first(bits: list[int], width: int = DATA_WIDTH, poison_tail: bool = False) -> list[int]:
    if not bits:
        return []
    n_words = (len(bits) + width - 1) // width
    words = [0] * n_words
    for idx, b in enumerate(bits):
        if b:
            words[idx // width] |= 1 << (idx % width)
    # Optionally set non-zero garbage in unused upper bits of the final input beat
    # to prove the RTL strictly masks bits >= payload_bits to 0.
    if poison_tail and (len(bits) % width) != 0:
        tail = len(bits) % width
        for bit_i in range(tail, width):
            if bit_i % 2 == 0:
                words[-1] |= 1 << bit_i
    return words


def build_cases() -> list[ChainCase]:
    cases: list[ChainCase] = [
        # --- Small Z=2: all 4 RVs, all 5 q_m, filler, limited Ncb, multi-wrap E > Ncb ---
        ChainCase("bg1_z2_rv0_qm1_bypass",    1, 2,   0, 1, 132,   0,   0,  0, 0),
        ChainCase("bg1_z2_rv0_qm2_full",      1, 2,   0, 2, 66,    0,   0,  0, 0),
        ChainCase("bg1_z2_rv1_qm4_lim_wrap",  1, 2,   1, 4, 196,   66,  0,  0, 0),
        ChainCase("bg1_z2_rv2_qm6_filler",    1, 2,   2, 6, 180,   100, 12, 0, 0),
        ChainCase("bg1_z2_rv3_qm8_crc24b",    1, 2,   3, 8, 160,   0,   4,  1, 0),
        ChainCase("bg1_z2_zero_payload_crc",  1, 2,   1, 2, 100,   0,   20, 1, 0), # K=44, F=20, CRC=24 -> payload=0
        ChainCase("bg2_z2_rv0_qm2_wrap",      2, 2,   0, 2, 220,   80,  4,  0, 0),
        ChainCase("bg2_z2_rv3_qm6_lim",       2, 2,   3, 6, 126,   72,  6,  0, 0),

        # --- Z=15 (non-power-of-2, non-byte-aligned, CRC straddle & exact-256 boundary) ---
        ChainCase("bg1_z15_rv0_qm1_crc",      1, 15,  0, 1, 990,   0,   10, 1, 0), # K=330, F=10, payload=296 (tail=40)
        ChainCase("bg1_z15_exact256_crc",     1, 15,  1, 4, 800,   0,   50, 1, 0), # K=330, F=50, payload=256 (tail=0!)
        ChainCase("bg1_z15_straddle248_crc",  1, 15,  2, 6, 900,   750, 58, 1, 0), # K=330, F=58, payload=248 (CRC straddles 256!)
        ChainCase("bg1_z15_straddle255_crc",  1, 15,  3, 8, 1200,  700, 51, 1, 0), # K=330, F=51, payload=255 (CRC straddles 256!)
        ChainCase("bg1_z15_nonbyte_nocrc",    1, 15,  2, 6, 972,   0,   17, 0, 0), # K=330, F=17, payload=313
        ChainCase("bg2_z15_rv0_qm4_crc",      2, 15,  0, 4, 600,   0,   13, 1, 0), # K=150, F=13, payload=113
        ChainCase("bg2_z15_rv1_qm6_wrap",     2, 15,  1, 6, 1500,  500, 35, 1, 0), # E > Ncb wrap with filler
        ChainCase("bg2_z15_rv2_qm8_filler",   2, 15,  2, 8, 720,   600, 77, 0, 0),

        # --- Z=88 (i_LS=5, mid-size n78) ---
        ChainCase("bg1_z88_rv0_qm2_crc",      1, 88,  0, 2, 4000,  0,   200, 1, 0),
        ChainCase("bg1_z88_rv1_qm6_lim_wrap", 1, 88,  1, 6, 6600,  4400,312, 1, 0),
        ChainCase("bg1_z88_rv3_qm8_nocrc",    1, 88,  3, 8, 5200,  0,   0,   0, 0),
        ChainCase("bg2_z88_rv2_qm4_crc",      2, 88,  2, 4, 3600,  3200,150, 1, 0),
        ChainCase("bg2_z88_rv3_qm6_nocrc",    2, 88,  3, 6, 4800,  0,   99,  0, 0),

        # --- Z=256 (i_LS=0, power-of-2, exact 256-bit aligned) ---
        ChainCase("bg1_z256_rv0_qm4_crc",     1, 256, 0, 4, 12000, 0,   232, 1, 0), # K=5632, F=232 -> payload=5376 (exact 21*256!)
        ChainCase("bg1_z256_rv2_qm6_wrap",    1, 256, 2, 6, 18000, 14000, 512, 1, 0),
        ChainCase("bg1_z256_rv3_qm8_nocrc",   1, 256, 3, 8, 16896, 0,   0,   0, 0),
        ChainCase("bg2_z256_rv1_qm2_crc",     2, 256, 1, 2, 10000, 9600, 128, 1, 0),
        ChainCase("bg2_z256_rv2_qm6_nocrc",   2, 256, 2, 6, 12960, 0,   300, 0, 0),

        # --- Z=352 (i_LS=5, real OCUDU n78 lifting size) ---
        ChainCase("bg1_z352_rv0_qm1_bypass",  1, 352, 0, 1, 23232, 0,   0,   0, 1),
        ChainCase("bg1_z352_rv0_qm6_crc",     1, 352, 0, 6, 18000, 0,   120, 1, 0),
        ChainCase("bg1_z352_rv2_qm6_lim_wrap",1, 352, 2, 6, 24000, 20000, 400, 1, 0),
        ChainCase("bg1_z352_rv3_qm8_nocrc",   1, 352, 3, 8, 23232, 0,   0,   0, 0),
        ChainCase("bg2_z352_rv1_qm4_crc",     2, 352, 1, 4, 16000, 15000, 220, 1, 0),
        ChainCase("bg2_z352_rv3_qm8_nocrc",   2, 352, 3, 8, 17600, 0,   64,  0, 0),

        # --- Z=384 (i_LS=1, maximum 3GPP / real OCUDU n78 8448-bit CB) ---
        ChainCase("bg1_z384_rv0_qm1_bypass",  1, 384, 0, 1, 25344, 0,   0,   0, 0), # auto-bypass identity
        ChainCase("bg1_z384_rv0_qm1_rm_force",1, 384, 0, 1, 25000, 0,   0,   0, 0), # exercises q_m=1 inside RM
        ChainCase("bg1_z384_rv0_qm2_crc",     1, 384, 0, 2, 20000, 0,   24,  1, 0),
        ChainCase("bg1_z384_rv1_qm4_crc",     1, 384, 1, 4, 24000, 0,   64,  1, 0),
        ChainCase("bg1_z384_rv0_qm6_crc",     1, 384, 0, 6, 25344, 0,   0,   1, 0), # full 8424b + CRC24B, 64QAM
        ChainCase("bg1_z384_rv2_qm6_lim_wrap",1, 384, 2, 6, 28800, 22000, 384, 1, 0), # limited Ncb + wrap + filler + CRC
        ChainCase("bg1_z384_rv0_qm8_nocrc",   1, 384, 0, 8, 25344, 0,   0,   0, 0), # full 8448b, 256QAM
        ChainCase("bg1_z384_rv3_qm8_crc",     1, 384, 3, 8, 25344, 0,   100, 1, 0), # RV=3, 256QAM, filler, CRC
        ChainCase("bg2_z384_rv0_qm1_bypass",  2, 384, 0, 1, 19200, 0,   0,   0, 0),
        ChainCase("bg2_z384_rv1_qm4_crc",     2, 384, 1, 4, 19200, 0,   80,  1, 0),
        ChainCase("bg2_z384_rv2_qm6_crc",     2, 384, 2, 6, 18000, 16000, 256, 1, 0),
        ChainCase("bg2_z384_rv3_qm8_wrap",    2, 384, 3, 8, 20480, 17000, 128, 0, 0),
    ]
    return cases


def generate(out_path: Path) -> None:
    cases = build_cases()
    rng = random.Random(20261206)
    hex_chars = DATA_WIDTH // 4
    lines: list[str] = []

    for c in cases:
        kb = ldpc.SYSTEMATIC_COLUMNS[c.bg]
        n_short = tables.BASE_GRAPHS[c.bg]["n_short"]
        k_bits = kb * c.z
        k_prime = k_bits - c.n_filler
        payload_len = k_prime - (24 if c.crc_req == 1 else 0)
        assert payload_len >= 0, f"Invalid case {c.name}: payload_len={payload_len}"

        payload_bits = [rng.randint(0, 1) for _ in range(payload_len)]
        if c.crc_req == 1:
            cb_info = ldpc.attach_crc(payload_bits, "24B")
        else:
            cb_info = list(payload_bits)
        assert len(cb_info) == k_prime

        block: list[int | None] = cb_info + [None] * c.n_filler
        full_cw = ldpc.encode_code_block(block, c.bg, c.z)
        assert not any(ldpc.syndrome(full_cw, c.bg, c.z)), f"Syndrome failed on {c.name}"
        short_cw = ldpc.puncture_systematic(full_cw, c.z)

        if c.rm_bypass:
            # Raw shortened codeword with filler positions as 0
            out_bits = [0 if b is None else int(b) for b in short_cw]
        else:
            lim = None if c.ncb == 0 else c.ncb
            out_bits = ldpc.rate_match(short_cw, c.e, c.rv, c.bg, c.z, c.q_m, limited_buffer_size=lim)

        in_words = _pack_lsb_first(payload_bits, DATA_WIDTH, poison_tail=True)
        out_words = _pack_lsb_first(out_bits, DATA_WIDTH, poison_tail=False)

        bg_flag = 1 if c.bg == 1 else 0
        # Header: name bg_flag z rv q_m e ncb n_filler crc_req rm_bypass in_beats out_beats
        lines.append(
            f"{c.name} {bg_flag} {c.z} {c.rv} {c.q_m} {c.e} {c.ncb} {c.n_filler} "
            f"{c.crc_req} {c.rm_bypass} {len(in_words)} {len(out_words)}"
        )
        for w in in_words:
            lines.append(f"{w:0{hex_chars}x}")
        for w in out_words:
            lines.append(f"{w:0{hex_chars}x}")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(lines) + "\n", encoding="ascii")
    print(f"Generated {out_path} ({len(cases)} full encode-chain golden vectors from software/nr_ldpc.py)")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out",
        type=Path,
        default=ROOT / "build" / "nr_ldpc_encode_chain_sim" / "encode_chain_vectors.mem",
        help="Output golden vector file path",
    )
    args = parser.parse_args()
    generate(args.out)


if __name__ == "__main__":
    main()
