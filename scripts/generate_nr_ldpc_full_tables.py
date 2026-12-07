# SPDX-License-Identifier: GPL-3.0-only
"""Generate compact RTL edge ROM tables and full 102-vector verification set
for the full 3GPP TS 38.212 5.3.2 NR LDPC Encoder (BG1 & BG2, all 51 lifting sizes).

Reads exclusively from software/nr_ldpc_tables.py and software/nr_ldpc.py so the
generated RTL tables and golden test vectors match 3GPP TS 38.212 5.3.2 and
OCUDU 26.04.0 bit-for-bit.
"""
from __future__ import annotations

import argparse
import hashlib
from pathlib import Path
import random
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "software"))

import nr_ldpc as ldpc
import nr_ldpc_tables as tables

DATA_WIDTH = 256
STRIDE_PER_SET = 512  # Power-of-2 stride for zero-adder BRAM addressing {i_ls, edge_idx}


def _extract_core_params(bg: int) -> tuple[list[int], list[int]]:
    """Extract (s_inv[0..7], s_top[0..7]) from the golden base-graph tables and
    verify the double-diagonal algebraic identities across all 8 lifting sets
    and all 51 lifting sizes.
    """
    graph = tables.BASE_GRAPHS[bg]
    kb = ldpc.SYSTEMATIC_COLUMNS[bg]
    pos = graph["positions"]

    s_inv_list: list[int] = []
    s_top_list: list[int] = []

    for i_ls in range(8):
        shifts = graph["shifts"][i_ls]
        by_row: dict[int, dict[int, int]] = {}
        for (r, c), v in zip(pos, shifts):
            by_row.setdefault(r, {})[c] = v

        # Verify core 4x4 double-diagonal structure
        s0 = by_row[0][kb]
        s3 = by_row[3][kb]
        assert s0 == s3, f"BG{bg} i_LS={i_ls}: expected s0 == s3, got {s0} vs {s3}"
        assert by_row[0][kb + 1] == 0
        assert by_row[1][kb + 1] == 0 and by_row[1][kb + 2] == 0
        assert by_row[2][kb + 2] == 0 and by_row[2][kb + 3] == 0
        assert by_row[3][kb + 3] == 0

        if bg == 1:
            assert kb in by_row[1] and kb not in by_row[2]
            s_mid = by_row[1][kb]
        else:
            assert kb in by_row[2] and kb not in by_row[1]
            s_mid = by_row[2][kb]

        s_inv_list.append(s_mid)
        s_top_list.append(s0)

        # Verify extension rows 4..m-1 have diagonal shift 0 and only touch cols < kb+4
        for r in range(4, graph["m"]):
            assert by_row[r][kb + r] == 0, f"BG{bg} i_LS={i_ls} row {r}: non-zero diag"
            for c in by_row[r]:
                if c != kb + r:
                    assert c < kb + 4, f"BG{bg} i_LS={i_ls} row {r}: unexpected parity col {c}"

    return s_inv_list, s_top_list


def _build_edge_rom() -> tuple[list[tuple[int, int, int]], dict[int, list[int]], dict[str, int]]:
    """Build the unified active-source edge ROM for BG1 and BG2.

    Returns:
      meta: list of (row, col, last_in_row)
      shifts_by_set: dict i_ls -> list of raw shifts aligned with meta
      bounds: dict of start/end indices for BG1/BG2 core and extension phases
    """
    meta: list[tuple[int, int, int]] = []
    shifts_by_set: dict[int, list[int]] = {i: [] for i in range(8)}
    bounds: dict[str, int] = {}

    for bg in (1, 2):
        graph = tables.BASE_GRAPHS[bg]
        kb = ldpc.SYSTEMATIC_COLUMNS[bg]
        pos = graph["positions"]

        # Phase 1: Core systematic edges (r in 0..3, c < kb), ordered by (r, c)
        core_indices = [idx for idx, (r, c) in enumerate(pos) if r < 4 and c < kb]
        core_indices.sort(key=lambda idx: pos[idx])
        bounds[f"BG{bg}_CORE_START"] = len(meta)
        for pos_in_list, idx in enumerate(core_indices):
            r, c = pos[idx]
            is_last = 1 if (pos_in_list == len(core_indices) - 1 or pos[core_indices[pos_in_list + 1]][0] != r) else 0
            meta.append((r, c, is_last))
            for i_ls in range(8):
                shifts_by_set[i_ls].append(graph["shifts"][i_ls][idx])
        bounds[f"BG{bg}_CORE_END"] = len(meta) - 1

        # Phase 2: Extension source edges (r in 4..m-1, c < kb + 4), ordered by (r, c)
        ext_indices = [idx for idx, (r, c) in enumerate(pos) if r >= 4 and c < kb + 4]
        ext_indices.sort(key=lambda idx: pos[idx])
        bounds[f"BG{bg}_EXT_START"] = len(meta)
        for pos_in_list, idx in enumerate(ext_indices):
            r, c = pos[idx]
            is_last = 1 if (pos_in_list == len(ext_indices) - 1 or pos[ext_indices[pos_in_list + 1]][0] != r) else 0
            meta.append((r, c, is_last))
            for i_ls in range(8):
                shifts_by_set[i_ls].append(graph["shifts"][i_ls][idx])
        bounds[f"BG{bg}_EXT_END"] = len(meta) - 1

    assert len(meta) <= STRIDE_PER_SET, f"Total edges {len(meta)} exceeds stride {STRIDE_PER_SET}"
    return meta, shifts_by_set, bounds


def _format_array_1d(values: list[int], width: int, per_line: int = 16) -> str:
    rows = []
    for i in range(0, len(values), per_line):
        chunk = ", ".join(f"{width}'d{v}" for v in values[i:i + per_line])
        rows.append("    " + chunk)
    return ",\n".join(rows)


def generate_svh(out_path: Path) -> None:
    bg1_s_inv, bg1_s_top = _extract_core_params(1)
    bg2_s_inv, bg2_s_top = _extract_core_params(2)
    meta, shifts_by_set, bounds = _build_edge_rom()

    total_edges = len(meta)
    padded_rows = [r for r, _, _ in meta] + [0] * (STRIDE_PER_SET - total_edges)
    padded_cols = [c for _, c, _ in meta] + [0] * (STRIDE_PER_SET - total_edges)
    padded_last = [l for _, _, l in meta] + [0] * (STRIDE_PER_SET - total_edges)

    flat_shifts: list[int] = []
    for i_ls in range(8):
        s = shifts_by_set[i_ls]
        flat_shifts.extend(s + [0] * (STRIDE_PER_SET - total_edges))

    src_sha = hashlib.sha256((ROOT / "software" / "nr_ldpc_tables.py").read_bytes()).hexdigest()[:16]

    lines = [
        "// Generated by scripts/generate_nr_ldpc_full_tables.py -- DO NOT EDIT BY HAND.",
        f"// Source: software/nr_ldpc_tables.py (sha256_16={src_sha})",
        "// Compact active-source edge ROM for full 3GPP TS 38.212 5.3.2 NR LDPC Encoder",
        "// supporting BOTH BG1 and BG2 across ALL 8 lifting sets (51 lifting sizes Z=2..384).",
        "",
        "`ifndef NR_LDPC_FULL_TABLES_SVH",
        "`define NR_LDPC_FULL_TABLES_SVH",
        "",
        f"localparam int LDPC_Z_MAX        = {tables.MAX_LIFTING_SIZE};",
        f"localparam int LDPC_TOTAL_EDGES  = {total_edges};",
        f"localparam int LDPC_EDGE_STRIDE  = {STRIDE_PER_SET};",
        f"localparam int BG1_KB            = {ldpc.SYSTEMATIC_COLUMNS[1]};",
        f"localparam int BG1_M             = {tables.BG1_M};",
        f"localparam int BG1_N_SHORT       = {tables.BG1_N_SHORT};",
        f"localparam int BG2_KB            = {ldpc.SYSTEMATIC_COLUMNS[2]};",
        f"localparam int BG2_M             = {tables.BG2_M};",
        f"localparam int BG2_N_SHORT       = {tables.BG2_N_SHORT};",
        f"localparam int BG1_CORE_START    = {bounds['BG1_CORE_START']};",
        f"localparam int BG1_CORE_END      = {bounds['BG1_CORE_END']};",
        f"localparam int BG1_EXT_START     = {bounds['BG1_EXT_START']};",
        f"localparam int BG1_EXT_END       = {bounds['BG1_EXT_END']};",
        f"localparam int BG2_CORE_START    = {bounds['BG2_CORE_START']};",
        f"localparam int BG2_CORE_END      = {bounds['BG2_CORE_END']};",
        f"localparam int BG2_EXT_START     = {bounds['BG2_EXT_START']};",
        f"localparam int BG2_EXT_END       = {bounds['BG2_EXT_END']};",
        "",
        "// Core 4x4 surviving column-kb shift (s_inv) and paired top/bottom shift (s_top) per i_LS.",
        f"localparam logic [8:0] BG1_CORE_S_INV [0:7] = '{{",
        _format_array_1d(bg1_s_inv, 9, 8),
        "};",
        f"localparam logic [8:0] BG1_CORE_S_TOP [0:7] = '{{",
        _format_array_1d(bg1_s_top, 9, 8),
        "};",
        f"localparam logic [8:0] BG2_CORE_S_INV [0:7] = '{{",
        _format_array_1d(bg2_s_inv, 9, 8),
        "};",
        f"localparam logic [8:0] BG2_CORE_S_TOP [0:7] = '{{",
        _format_array_1d(bg2_s_top, 9, 8),
        "};",
        "",
        f"// Active edge metadata (padded to {STRIDE_PER_SET} entries for power-of-2 ROM indexing).",
        f"localparam logic [5:0] LDPC_EDGE_ROW [0:{STRIDE_PER_SET - 1}] = '{{",
        _format_array_1d(padded_rows, 6, 16),
        "};",
        f"localparam logic [4:0] LDPC_EDGE_COL [0:{STRIDE_PER_SET - 1}] = '{{",
        _format_array_1d(padded_cols, 5, 16),
        "};",
        f"localparam logic LDPC_EDGE_LAST [0:{STRIDE_PER_SET - 1}] = '{{",
        _format_array_1d(padded_last, 1, 32),
        "};",
        "",
        f"// Raw circulant shift V_ij indexed by {{i_ls[2:0], edge_idx[8:0]}} (4096 x 9-bit = 2 M20Ks).",
        f"localparam logic [8:0] LDPC_EDGE_SHIFT [0:{8 * STRIDE_PER_SET - 1}] = '{{",
        _format_array_1d(flat_shifts, 9, 16),
        "};",
        "",
        "`endif // NR_LDPC_FULL_TABLES_SVH",
        "",
    ]
    out_path.write_text("\n".join(lines), encoding="ascii")
    print(f"Generated {out_path} ({total_edges} active edges, {len(flat_shifts)} ROM entries)")


def _pack_bits_lsb_first(bits: list[int], word_width: int = DATA_WIDTH) -> list[int]:
    """Pack bit sequence into word_width-bit integers, LSB-first:
    bit k lives at word[k // word_width], bit position (k % word_width).
    Unused trailing MSBs in the last word are 0.
    """
    n_words = (len(bits) + word_width - 1) // word_width
    words = [0] * n_words
    for idx, bit in enumerate(bits):
        if bit:
            words[idx // word_width] |= 1 << (idx % word_width)
    return words


def _load_ocudu_enc_vectors() -> dict[tuple[int, int], tuple[list[int], list[int]]]:
    """Load real OCUDU 26.04.0 regression encoder vectors if present."""
    vec_file = ROOT / "software" / "vectors" / "ocudu_regression.txt"
    result: dict[tuple[int, int], tuple[list[int], list[int]]] = {}
    if not vec_file.exists():
        return result
    for line in vec_file.read_text(encoding="ascii").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if parts[0] != "enc":
            continue
        bg = int(parts[2])
        z = int(parts[4])
        k = int(parts[6])
        n = int(parts[8])
        in_hex = parts[10]
        out_hex = parts[12]
        # OCUDU regression file stores bits nibble-by-nibble MSB-first, left-aligned
        in_bits = [
            (int(ch, 16) >> sh) & 1
            for ch in in_hex
            for sh in (3, 2, 1, 0)
        ][:k]
        out_bits = [
            (int(ch, 16) >> sh) & 1
            for ch in out_hex
            for sh in (3, 2, 1, 0)
        ][:n]
        result[(bg, z)] = (in_bits, out_bits)
    return result


def generate_vectors(out_path: Path) -> None:
    """Generate all 102 golden test vectors (BG1 & BG2 x all 51 lifting sizes Z=2..384)."""
    ocudu = _load_ocudu_enc_vectors()
    rng = random.Random(20260831)
    hex_chars = DATA_WIDTH // 4

    lines: list[str] = []
    ocudu_checked = 0
    total_vectors = 0

    for bg in (1, 2):
        kb = ldpc.SYSTEMATIC_COLUMNS[bg]
        n_short = tables.BASE_GRAPHS[bg]["n_short"]
        for z in tables.LIFTING_SIZES:
            k_bits = kb * z
            n_bits = n_short * z
            if (bg, z) in ocudu:
                in_bits, expected_ocudu = ocudu[(bg, z)]
                full_cw = ldpc.encode_code_block(in_bits, bg, z)
                short_cw = ldpc.puncture_systematic(full_cw, z)
                assert short_cw == expected_ocudu, f"Golden mismatch vs OCUDU at BG{bg} Z={z}"
                ocudu_checked += 1
            else:
                in_bits = [rng.randint(0, 1) for _ in range(k_bits)]
                full_cw = ldpc.encode_code_block(in_bits, bg, z)
                short_cw = ldpc.puncture_systematic(full_cw, z)

            # Verify H * c == 0 over GF(2) on the full codeword
            syn = ldpc.syndrome(full_cw, bg, z)
            assert not any(syn), f"Non-zero syndrome for BG{bg} Z={z}"
            assert len(short_cw) == n_bits

            in_words = _pack_bits_lsb_first(in_bits, DATA_WIDTH)
            out_words = _pack_bits_lsb_first([int(b) for b in short_cw], DATA_WIDTH)

            # Header: bg_flag (1=BG1, 0=BG2), z, in_beats, out_beats
            bg_flag = 1 if bg == 1 else 0
            lines.append(f"{bg_flag} {z} {len(in_words)} {len(out_words)}")
            for w in in_words:
                lines.append(f"{w:0{hex_chars}x}")
            for w in out_words:
                lines.append(f"{w:0{hex_chars}x}")
            total_vectors += 1

    out_path.write_text("\n".join(lines) + "\n", encoding="ascii")
    print(f"Generated {out_path} ({total_vectors} vectors: all 51 Z x BG1/BG2, {ocudu_checked} OCUDU-matched, all H*c==0)")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--svh",
        type=Path,
        default=ROOT / "rtl" / "nr_ldpc_full_tables.svh",
        help="Output SystemVerilog header for edge ROM tables",
    )
    parser.add_argument(
        "--vectors",
        type=Path,
        default=ROOT / "rtl" / "nr_ldpc_full_vectors.mem",
        help="Output 102-vector golden verification file (256-bit word format)",
    )
    args = parser.parse_args()
    generate_svh(args.svh)
    generate_vectors(args.vectors)


if __name__ == "__main__":
    main()
