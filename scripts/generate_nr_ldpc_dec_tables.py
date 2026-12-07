# SPDX-License-Identifier: GPL-3.0-only
"""Generate compact row-layered edge ROM tables and deterministic golden vectors
for Track B2: Full-Z 3GPP TS 38.212 Layered NMS LDPC Decoder & Rate Dematcher.

Reads exclusively from:
  - software/nr_ldpc_tables.py  (base graph positions & 8 lifting sets)
  - software/nr_ldpc.py         (3GPP TS 38.212 encoder, CRC-24B, rate_match)
  - software/bler_sim.py        (frozen fixed-point 8/10/8 NMS alpha=0.75 model)
  - software/nr_ldpc_decoder.py (bit-exact rate_dematch and HarqCombiner reference)

Generates:
  1. rtl/nr_ldpc_dec_tables.svh
  2. (optional --dec-vectors / --dm-vectors) golden verification vector files
"""
from __future__ import annotations

import argparse
import hashlib
from pathlib import Path
import sys
from typing import List, Optional, Tuple

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "software"))

import bler_sim
import nr_ldpc as ldpc
import nr_ldpc_decoder as ref_dec
import nr_ldpc_tables as tables

IN_LLR_BEATS_BYTES = 32   # 256-bit bus = 32 signed int8 LLRs per beat
OUT_BIT_WIDTH = 256       # 256 hard bits per beat
EDGE_STRIDE = 512         # Power-of-2 stride for {i_ls[2:0], edge_idx[8:0]} ROM


def _build_dec_edge_rom() -> Tuple[List[Tuple[int, int, int]], dict[int, List[int]], dict[str, int], dict[int, List[int]], dict[int, List[int]]]:
    """Build compact core-edge ROM for both BG1 (cols 0..25) and BG2 (cols 0..13).

    In 3GPP TS 38.212, every row r >= 4 has exactly one degree-1 extension
    parity edge at col = kb + r with shift == 0 across all 8 lifting sets.
    That extension edge is appended implicitly in hardware as edge slot
    ``row_core_cnt[r]`` (col = kb + r, shift = 0), so only core edges
    (col < kb + 4) need ROM storage:
      - BG1: 274 core edges (out of 316 total)
      - BG2: 159 core edges (out of 197 total)
      - Total: 433 <= 512 entries -> fits in one 4096 x 9-bit ROM (2 M20Ks)!
    """
    meta: List[Tuple[int, int, int]] = []  # (row, col, sign_slot)
    shifts_by_set: dict[int, List[int]] = {i: [] for i in range(8)}
    bounds: dict[str, int] = {}
    row_starts: dict[int, List[int]] = {}
    row_counts: dict[int, List[int]] = {}

    for bg in (1, 2):
        graph = tables.BASE_GRAPHS[bg]
        kb = ldpc.SYSTEMATIC_COLUMNS[bg]
        pos = graph["positions"]
        m = graph["m"]

        # Verify extension parity edges always have shift 0 and core degree <= 18 for r >= 4
        for r in range(4, m):
            exts = [idx for idx, (rr, cc) in enumerate(pos) if rr == r and cc >= kb + 4]
            assert len(exts) == 1 and pos[exts[0]][1] == kb + r
            for i_ls in range(8):
                assert graph["shifts"][i_ls][exts[0]] == 0

        core_indices = [idx for idx, (r, c) in enumerate(pos) if c < kb + 4]
        core_indices.sort(key=lambda idx: pos[idx])

        bounds[f"DEC_BG{bg}_EDGE_START"] = len(meta)
        row_slot_cnt = [0] * m
        r_start = [0] * m
        for idx in core_indices:
            r, c = pos[idx]
            slot = row_slot_cnt[r]
            if slot == 0:
                r_start[r] = len(meta)
            row_slot_cnt[r] += 1
            if r >= 4:
                assert slot < 18, f"BG{bg} row {r} core degree exceeds 18"
            else:
                assert slot < 19, f"BG{bg} row {r} core degree exceeds 19"
            meta.append((r, c, slot))
            for i_ls in range(8):
                shifts_by_set[i_ls].append(graph["shifts"][i_ls][idx])
        bounds[f"DEC_BG{bg}_EDGE_END"] = len(meta) - 1
        row_starts[bg] = r_start
        row_counts[bg] = row_slot_cnt

    assert len(meta) <= EDGE_STRIDE, f"Total core edges {len(meta)} exceeds {EDGE_STRIDE}"
    return meta, shifts_by_set, bounds, row_starts, row_counts


def _format_array_1d(values: List[int], width: int, per_line: int = 16) -> str:
    rows = []
    for i in range(0, len(values), per_line):
        chunk = ", ".join(f"{width}'d{v}" for v in values[i:i + per_line])
        rows.append("    " + chunk)
    return ",\n".join(rows)


def generate_svh(out_path: Path) -> None:
    meta, shifts_by_set, bounds, row_starts, row_counts = _build_dec_edge_rom()
    total_edges = len(meta)

    padded_rows = [r for r, _, _ in meta] + [0] * (EDGE_STRIDE - total_edges)
    padded_cols = [c for _, c, _ in meta] + [0] * (EDGE_STRIDE - total_edges)
    padded_slots = [s for _, _, s in meta] + [0] * (EDGE_STRIDE - total_edges)

    bg1_r_start = row_starts[1] + [0] * (64 - len(row_starts[1]))
    bg1_r_cnt   = row_counts[1] + [0] * (64 - len(row_counts[1]))
    bg2_r_start = row_starts[2] + [0] * (64 - len(row_starts[2]))
    bg2_r_cnt   = row_counts[2] + [0] * (64 - len(row_counts[2]))

    flat_shifts: List[int] = []
    for i_ls in range(8):
        s = shifts_by_set[i_ls]
        flat_shifts.extend(s + [0] * (EDGE_STRIDE - total_edges))

    src_sha = hashlib.sha256((ROOT / "software" / "nr_ldpc_tables.py").read_bytes()).hexdigest()[:16]

    lines = [
        "// Generated by scripts/generate_nr_ldpc_dec_tables.py -- DO NOT EDIT BY HAND.",
        f"// Source: software/nr_ldpc_tables.py (sha256_16={src_sha})",
        "// Compact row-layered core-edge adjacency & shift ROM for Full-Z 3GPP TS 38.212",
        "// Layered NMS LDPC Decoder (BG1 46x68 + BG2 42x52, all 51 lifting sizes Z=2..384).",
        "",
        "`ifndef NR_LDPC_DEC_TABLES_SVH",
        "`define NR_LDPC_DEC_TABLES_SVH",
        "",
        f"localparam int DEC_Z_MAX          = {tables.MAX_LIFTING_SIZE};",
        f"localparam int DEC_CORE_COLS      = 26;",
        f"localparam int DEC_MAX_ROWS       = {tables.BG1_M};",
        f"localparam int DEC_MAX_DEG        = 19;",
        f"localparam int DEC_TOTAL_EDGES    = {total_edges};",
        f"localparam int DEC_EDGE_STRIDE    = {EDGE_STRIDE};",
        f"localparam int DEC_BG1_KB         = {ldpc.SYSTEMATIC_COLUMNS[1]};",
        f"localparam int DEC_BG1_M          = {tables.BG1_M};",
        f"localparam int DEC_BG1_N_SHORT    = {tables.BG1_N_SHORT};",
        f"localparam int DEC_BG1_N_FULL     = {tables.BG1_N_FULL};",
        f"localparam int DEC_BG2_KB         = {ldpc.SYSTEMATIC_COLUMNS[2]};",
        f"localparam int DEC_BG2_M          = {tables.BG2_M};",
        f"localparam int DEC_BG2_N_SHORT    = {tables.BG2_N_SHORT};",
        f"localparam int DEC_BG2_N_FULL     = {tables.BG2_N_FULL};",
        f"localparam int DEC_BG1_EDGE_START = {bounds['DEC_BG1_EDGE_START']};",
        f"localparam int DEC_BG1_EDGE_END   = {bounds['DEC_BG1_EDGE_END']};",
        f"localparam int DEC_BG2_EDGE_START = {bounds['DEC_BG2_EDGE_START']};",
        f"localparam int DEC_BG2_EDGE_END   = {bounds['DEC_BG2_EDGE_END']};",
        "",
        "// Per-row core edge start index & core edge count (padded to 64 for 6-bit indexing).",
        "// For row r >= 4, the degree-1 extension edge (col = kb + r, shift = 0) sits at slot = core_cnt.",
        "localparam logic [8:0] DEC_BG1_ROW_START [0:63] = '{",
        _format_array_1d(bg1_r_start, 9, 16),
        "};",
        "localparam logic [4:0] DEC_BG1_ROW_CORE_CNT [0:63] = '{",
        _format_array_1d(bg1_r_cnt, 5, 16),
        "};",
        "localparam logic [8:0] DEC_BG2_ROW_START [0:63] = '{",
        _format_array_1d(bg2_r_start, 9, 16),
        "};",
        "localparam logic [4:0] DEC_BG2_ROW_CORE_CNT [0:63] = '{",
        _format_array_1d(bg2_r_cnt, 5, 16),
        "};",
        "",
        f"// Core edge metadata (padded to {EDGE_STRIDE} entries for power-of-2 ROM indexing).",
        f"localparam logic [5:0] DEC_EDGE_ROW [0:{EDGE_STRIDE - 1}] = '{{",
        _format_array_1d(padded_rows, 6, 16),
        "};",
        f"localparam logic [4:0] DEC_EDGE_COL [0:{EDGE_STRIDE - 1}] = '{{",
        _format_array_1d(padded_cols, 5, 16),
        "};",
        f"localparam logic [4:0] DEC_EDGE_SLOT [0:{EDGE_STRIDE - 1}] = '{{",
        _format_array_1d(padded_slots, 5, 16),
        "};",
        "",
        f"// Raw circulant shift V_ij indexed by {{i_ls[2:0], edge_idx[8:0]}} (4096 x 9-bit = 2 M20Ks).",
        f"localparam logic [8:0] DEC_EDGE_SHIFT [0:{8 * EDGE_STRIDE - 1}] = '{{",
        _format_array_1d(flat_shifts, 9, 16),
        "};",
        "",
        "`endif // NR_LDPC_DEC_TABLES_SVH",
        "",
    ]
    out_path.write_text("\n".join(lines), encoding="ascii")
    print(f"Generated {out_path} ({total_edges} core edges, {len(flat_shifts)} shift ROM entries)")


def _pack_signed_bytes_le(vals: List[int], bytes_per_beat: int = IN_LLR_BEATS_BYTES) -> List[str]:
    """Pack signed int8 list into 256-bit little-endian hex words (byte 0 in LSB [7:0])."""
    n_beats = (len(vals) + bytes_per_beat - 1) // bytes_per_beat
    words: List[str] = []
    for b in range(n_beats):
        word = 0
        for k in range(bytes_per_beat):
            idx = b * bytes_per_beat + k
            v = vals[idx] if idx < len(vals) else 0
            word |= (v & 0xFF) << (k * 8)
        words.append(f"{word:0{bytes_per_beat * 2}x}")
    return words


def _pack_bits_lsb_first(bits: List[int], word_width: int = OUT_BIT_WIDTH) -> List[str]:
    """Pack bit list into 256-bit words (bit k at word[k // 256], bit position k % 256)."""
    n_words = (len(bits) + word_width - 1) // word_width
    words = [0] * n_words
    for idx, bit in enumerate(bits):
        if bit:
            words[idx // word_width] |= 1 << (idx % word_width)
    hex_chars = word_width // 4
    return [f"{w:0{hex_chars}x}" for w in words]


def _initial_syndrome_weight(cb_llrs: np.ndarray, bg: int, z: int, n_filler: int,
                             active_m: int) -> int:
    """Exact initial hard-decision syndrome weight (for iteration_limit == 0)."""
    graph = bler_sim.get_graph(bg, z)
    v = np.zeros(graph.n_vars, dtype=np.int16)
    n_cb = cb_llrs.shape[0]
    v[2 * z:2 * z + n_cb] = np.clip(cb_llrs, -511, 511).astype(np.int16)
    if n_filler:
        v[graph.k - n_filler:graph.k] = 511
    hard = v < 0
    syn_w = 0
    for r in range(active_m):
        syn_r = np.bitwise_xor.reduce(hard[graph.row_var_idx[r]], axis=0)
        syn_w += int(syn_r.sum())
    return syn_w


def _make_noisy_frame(rng: np.random.Generator, *, bg: int, z: int, e: int,
                      eb_n0_db: float, rv: int = 0, q_m: int = 2,
                      n_cb: Optional[int] = None, n_filler: int = 0,
                      attach_crc24b: bool = False, llr_scale: float = 4.0) -> Tuple[List[int], np.ndarray]:
    graph = bler_sim.get_graph(bg, z)
    n_cb_val = graph.n_short * z if n_cb is None else n_cb
    k_prime = graph.k - n_filler
    payload_len = k_prime - 24 if attach_crc24b else k_prime
    raw = rng.integers(0, 2, size=payload_len, dtype=np.uint8).tolist()
    sys_bits = ldpc.attach_crc(raw, "24B") if attach_crc24b else raw
    block = sys_bits + ([None] * n_filler)
    cw = ldpc.encode_code_block(block, bg, z)
    punctured = ldpc.puncture_systematic(cw, z)
    tx = ldpc.rate_match(punctured, e, rv, bg, z, q_m, limited_buffer_size=n_cb_val)
    tx_arr = np.asarray(tx, dtype=np.uint8)
    float_llrs = bler_sim.awgn_llr_channel(tx_arr, eb_n0_db, k_prime / float(e), rng)
    q_rx = np.clip(np.rint(float_llrs * llr_scale).astype(np.int32), -127, 127)
    cb = bler_sim.rate_dematch_batch(
        q_rx[None, :], bg=bg, z=z, rv=rv, modulation_order=q_m,
        n_cb=n_cb_val, n_filler=n_filler, sat_limit=127,
    )[0]
    return sys_bits, cb


def generate_decoder_vectors(out_path: Path) -> None:
    """Generate deterministic golden test vectors for nr_ldpc_decoder_full directly from bler_sim.py."""
    rng = np.random.default_rng(20261206)

    # Case tuple:
    # (name, bg, z, n_cb, n_filler, max_iter, early_stop, force_full_rows, crc_mode,
    #  cb_llrs_int8_raw, expected_bits, exp_conv, exp_crc_pass, exp_iters, exp_syn_w, exp_active_rows)
    cases = []

    def add_awgn_case(name: str, bg: int, z: int, e: int, eb_n0_db: float,
                      n_cb: Optional[int] = None, n_filler: int = 0,
                      max_iter: int = 10, early_stop: bool = True,
                      force_full_rows: bool = False, crc_mode: int = 0,
                      inject_neg128: bool = False,
                      require_multi_iter: bool = False,
                      require_converged: Optional[bool] = None) -> None:
        graph = bler_sim.get_graph(bg, z)
        n_cb_val = graph.n_short * z if n_cb is None else n_cb
        attach_crc = (crc_mode != 0)
        cfg = bler_sim.DecoderConfig(
            name="frozen_8_10_8_nms075",
            mode="fixed",
            w_ch=8,
            w_v=10,
            w_c=8,
            algorithm="nms",
            alpha=0.75,
            llr_scale=4.0,
            max_iter=max_iter,
            early_stop=early_stop,
            crc24b_check=attach_crc,
        )

        # Search deterministically for a seed realization meeting multi-iter / convergence criteria
        for attempt in range(40):
            info_bits, cb = _make_noisy_frame(
                rng, bg=bg, z=z, e=e, eb_n0_db=eb_n0_db,
                n_cb=n_cb_val, n_filler=n_filler, attach_crc24b=attach_crc,
                llr_scale=4.0,
            )
            cb_raw = cb.copy()
            if inject_neg128:
                # Inject raw -128 values on indices that were -127 (or a few negative indices)
                neg_idxs = np.nonzero(cb_raw < -20)[0]
                for idx in neg_idxs[:8]:
                    cb_raw[idx] = -128
                cb_clamped = np.clip(cb_raw, -127, 127)
            else:
                cb_clamped = cb_raw

            active_m = graph.m if force_full_rows else bler_sim._active_rows_for_cb(cb_clamped[None, :], graph)

            if max_iter == 0:
                syn_w = _initial_syndrome_weight(cb_clamped, bg, z, n_filler, active_m)
                k_prime = graph.k - n_filler
                v0 = np.zeros(graph.n_vars, dtype=np.int16)
                v0[2 * z:2 * z + n_cb_val] = cb_clamped
                if n_filler:
                    v0[graph.k - n_filler:graph.k] = 511
                hard_bits = (v0[:k_prime] < 0).astype(np.uint8)
                crc_ok = (bler_sim.crc24b_remainder(hard_bits) == 0) if attach_crc else False
                conv = (syn_w == 0) and ((not attach_crc) or crc_ok)
                iters = 0
                out_bits = hard_bits[:-24].tolist() if crc_mode == 2 else hard_bits.tolist()
            else:
                res = bler_sim.decode_batch(
                    cb_clamped[None, :], bg=bg, z=z, config=cfg, n_filler=n_filler,
                    truncate_unreceived_rows=(not force_full_rows),
                )
                conv = bool(res.converged[0])
                iters = int(res.iterations[0])
                syn_w = int(res.syndrome_weight[0])
                crc_ok = bool(res.crc_pass[0]) if res.crc_pass is not None else False
                bits_all = res.bits[0].tolist()
                out_bits = bits_all[:-24] if crc_mode == 2 else bits_all

            if require_converged is not None and conv != require_converged:
                continue
            if require_multi_iter and iters < 2:
                continue
            break

        if require_converged is not None:
            assert conv == require_converged, f"{name}: failed to meet require_converged={require_converged}"
        if require_multi_iter:
            assert iters >= 2, f"{name}: got only {iters} iters"

        cases.append((
            name, bg, z, n_cb_val, n_filler, max_iter, int(early_stop),
            int(force_full_rows), crc_mode, cb_raw.tolist(), out_bits,
            int(conv), int(crc_ok), iters, syn_w, active_m,
        ))
        print(
            f"  [DEC] {name:24s} BG{bg} Z={z:3d} Ncb={n_cb_val:5d} fill={n_filler:2d} "
            f"act_m={active_m:2d} conv={int(conv)} it={iters:2d}/{max_iter:2d} syn={syn_w:4d} crc={crc_mode}/{int(crc_ok)}"
        )

    # 1-2: Small Z=2 (BG1 & BG2)
    add_awgn_case("bg1_z2_multi",    1, 2,   88,  2.5, n_filler=0,  max_iter=10, crc_mode=1, require_multi_iter=True, require_converged=True)
    add_awgn_case("bg2_z2_multi",    2, 2,   60,  2.0, n_filler=0,  max_iter=10, crc_mode=0, require_multi_iter=True, require_converged=True)

    # 3-4: Medium non-pow2 Z=15 with nonzero filler + CRC CHECK/DROP + -128 clamp
    add_awgn_case("bg1_z15_fill_c1", 1, 15, 660,  2.2, n_filler=18, max_iter=10, crc_mode=1, inject_neg128=True, require_multi_iter=True, require_converged=True)
    add_awgn_case("bg2_z15_fill_c2", 2, 15, 450,  2.2, n_filler=10, max_iter=10, crc_mode=2, require_multi_iter=True, require_converged=True)

    # 5-6: Medium pow2 Z=64 (BG1 R=0.50 & BG2 R=0.33) + force_full_rows check
    add_awgn_case("bg1_z64_r50_c1",  1, 64, 2816, 2.2, n_filler=32, max_iter=10, crc_mode=1, require_multi_iter=True, require_converged=True)
    add_awgn_case("bg2_z64_r33_c2",  2, 64, 1920, 2.0, n_filler=16, max_iter=10, crc_mode=2, require_multi_iter=True, require_converged=True)
    add_awgn_case("bg1_z64_fullrow", 1, 64, 2112, 2.8, n_filler=0,  max_iter=10, force_full_rows=True, crc_mode=0, require_multi_iter=True, require_converged=True)

    # 7-8: Large non-multiple-of-64 Z=352 (exercises 3-beat wrap gather/scatter!)
    add_awgn_case("bg1_z352_wrap3",  1, 352, 11616, 2.8, n_filler=64, max_iter=10, crc_mode=1, require_multi_iter=True, require_converged=True)
    add_awgn_case("bg2_z352_wrap3",  2, 352, 10560, 1.8, n_filler=32, max_iter=10, crc_mode=2, require_multi_iter=True, require_converged=True)

    # 9-11: OCUDU Max Z=384 (BG1 R=0.667 m_active=13, BG1 R=0.333 m_active=46, BG2 R=0.200 m_active=42)
    add_awgn_case("bg1_z384_r67",    1, 384, 12672, 2.8, n_filler=0,  max_iter=10, crc_mode=1, require_multi_iter=True, require_converged=True)
    add_awgn_case("bg1_z384_r33",    1, 384, 25344, 1.5, n_filler=0,  max_iter=10, crc_mode=0, require_multi_iter=True, require_converged=True)
    add_awgn_case("bg2_z384_r20",    2, 384, 19200, 1.8, n_filler=0,  max_iter=10, crc_mode=0, require_multi_iter=True, require_converged=True)

    # 12: Non-converging low-SNR frame (deterministic converged=0, actual_iters==iteration_limit)
    add_awgn_case("bg1_z64_nonconv", 1, 64, 2816, -3.0, n_filler=16, max_iter=6, crc_mode=1, require_converged=False)

    # 13: iteration_limit == 0 on noisy frame (non-zero initial syndrome -> converged=0, iters=0)
    add_awgn_case("bg2_z15_iter0_f", 2, 15, 450,  1.0,  n_filler=0,  max_iter=0, crc_mode=0, require_converged=False)

    # 14: iteration_limit == 0 on clean all-zero codeword (zero initial syndrome -> converged=1, iters=0)
    z0 = 16
    n_cb0 = tables.BG2_N_SHORT * z0
    cb_allzero = np.full(n_cb0, 24, dtype=np.int32)
    k0 = ldpc.SYSTEMATIC_COLUMNS[2] * z0
    cases.append((
        "bg2_z16_iter0_p", 2, z0, n_cb0, 0, 0, 1, 0, 0,
        cb_allzero.tolist(), [0] * k0, 1, 0, 0, 0, tables.BG2_M,
    ))
    print(f"  [DEC] {'bg2_z16_iter0_p':24s} BG2 Z={z0:3d} Ncb={n_cb0:5d} fill= 0 act_m={tables.BG2_M:2d} conv=1 it= 0/ 0 syn=   0 crc=0/0")

    lines = [str(len(cases))]
    for (name, bg, z, n_cb_val, n_filler, max_iter, early_stop, force_full,
         crc_mode, cb_raw, out_bits, conv, crc_ok, iters, syn_w, active_m) in cases:
        in_words = _pack_signed_bytes_le(cb_raw, IN_LLR_BEATS_BYTES)
        out_words = _pack_bits_lsb_first(out_bits, OUT_BIT_WIDTH)
        bg_flag = 1 if bg == 1 else 0
        # Header: bg_flag z n_cb n_filler max_iter early_stop force_full crc_mode
        #         in_beats out_beats exp_conv exp_crc_pass exp_iters exp_syn_w exp_active_m
        lines.append(
            f"{bg_flag} {z} {n_cb_val} {n_filler} {max_iter} {early_stop} {force_full} {crc_mode} "
            f"{len(in_words)} {len(out_words)} {conv} {crc_ok} {iters} {syn_w} {active_m}"
        )
        lines.extend(in_words)
        lines.extend(out_words)

    out_path.write_text("\n".join(lines) + "\n", encoding="ascii")
    print(f"Generated {out_path} ({len(cases)} decoder golden vectors)")


def generate_dematcher_vectors(out_path: Path) -> None:
    """Generate golden rate-dematcher + HARQ IR combining vectors from nr_ldpc_decoder.py."""
    rng = np.random.default_rng(20261207)
    cases = []

    def add_dm_case(name: str, bg: int, z: int, rv: int, q_m: int, e: int,
                    n_cb: Optional[int], n_filler: int,
                    harq_in: Optional[List[int]] = None,
                    inject_neg128: bool = False) -> Tuple[List[int], List[int]]:
        full = tables.BASE_GRAPHS[bg]["n_short"] * z
        n_cb_val = full if n_cb is None else n_cb
        raw_llrs = rng.integers(-110, 111, size=e, dtype=np.int32).tolist()
        if inject_neg128:
            for i in range(0, min(e, 32), 4):
                raw_llrs[i] = -128
        clamped_in = [max(-127, min(127, v)) for v in raw_llrs]

        # Exact reference via nr_ldpc_decoder.rate_dematch
        dm_ref = ref_dec.rate_dematch(
            clamped_in, bg=bg, z=z, rv=rv, modulation_order=q_m,
            n_cb=n_cb_val, filler=n_filler,
        )
        # Cross-check against bler_sim.rate_dematch_batch
        dm_sim = bler_sim.rate_dematch_batch(
            np.asarray(clamped_in, dtype=np.int32)[None, :],
            bg=bg, z=z, rv=rv, modulation_order=q_m, n_cb=n_cb_val,
            n_filler=n_filler, sat_limit=127,
        )[0].tolist()
        assert dm_ref == dm_sim, f"{name}: nr_ldpc_decoder vs bler_sim rate_dematch mismatch!"

        comb_in_flag = 1 if harq_in is not None else 0
        if harq_in is not None:
            hc = ref_dec.HarqCombiner(n_cb_val)
            hc.values = [max(-127, min(127, v)) for v in harq_in]
            out_ref = hc.combine(dm_ref)
            if n_filler:
                fstart = (ldpc.SYSTEMATIC_COLUMNS[bg] - 2) * z - n_filler
                for idx in range(fstart, min(n_cb_val, fstart + n_filler)):
                    out_ref[idx] = 127
        else:
            out_ref = dm_ref
            harq_in = []

        cases.append((
            name, bg, z, rv, q_m, e, n_cb_val, n_filler, comb_in_flag,
            raw_llrs, harq_in, out_ref,
        ))
        print(
            f"  [DM ] {name:24s} BG{bg} Z={z:3d} RV={rv} qm={q_m} E={e:5d} "
            f"Ncb={n_cb_val:5d} fill={n_filler:2d} harq_in={comb_in_flag}"
        )
        return raw_llrs, out_ref

    # 1-2: HARQ IR RV0 followed by RV2 (BG1 Z=64, q_m=2, nonzero filler)
    _, rv0_cb = add_dm_case("bg1_z64_rv0_q2",   1, 64, 0, 2, 2112, None, 32, harq_in=None, inject_neg128=True)
    add_dm_case("bg1_z64_rv2_harq",             1, 64, 2, 2, 2112, None, 32, harq_in=rv0_cb)

    # 3: BG1 Z=16, RV=1, q_m=4, limited N_cb + circular wrap + filler
    add_dm_case("bg1_z16_rv1_q4_w",             1, 16, 1, 4, 1200, 800,  32, harq_in=None, inject_neg128=True)

    # 4: BG2 Z=16, RV=2, q_m=6, circular wrap + filler
    add_dm_case("bg2_z16_rv2_q6_w",             2, 16, 2, 6, 900,  600,  20, harq_in=None)

    # 5: BG2 Z=8, RV=3, q_m=8, 2x wrap + HARQ combine saturation
    _, dm_w1 = add_dm_case("bg2_z8_rv3_q8_w1",  2, 8,  3, 8, 720,  320,  12, harq_in=None)
    add_dm_case("bg2_z8_rv1_q8_hc",             2, 8,  1, 8, 720,  320,  12, harq_in=dm_w1)

    # 6: BG1 Z=15, RV=0, q_m=1 identity pass-through
    add_dm_case("bg1_z15_rv0_q1",               1, 15, 0, 1, 600,  None, 18, harq_in=None)

    # 7: End-to-end HARQ IR AWGN pair (BG1 Z=64, R=2/3, E=2112, Eb/N0=-0.5 dB: RV0 fails, RV0+RV2 succeeds!)
    bg, z, e, n_filler, q_m = 1, 64, 2112, 32, 2
    n_cb_val = tables.BG1_N_SHORT * z
    graph = bler_sim.get_graph(bg, z)
    k_prime = graph.k - n_filler
    info = rng.integers(0, 2, size=k_prime, dtype=np.uint8).tolist()
    cw = ldpc.encode_code_block(info + [None] * n_filler, bg, z)
    punc = ldpc.puncture_systematic(cw, z)
    cfg = bler_sim.DecoderConfig("frozen_8_10_8_nms075", mode="fixed", w_ch=8, w_v=10, w_c=8,
                                 algorithm="nms", alpha=0.75, llr_scale=4.0, max_iter=10)
    for _ in range(30):
        tx0 = np.asarray(ldpc.rate_match(punc, e, 0, bg, z, q_m, limited_buffer_size=n_cb_val), dtype=np.uint8)
        tx2 = np.asarray(ldpc.rate_match(punc, e, 2, bg, z, q_m, limited_buffer_size=n_cb_val), dtype=np.uint8)
        rx0 = np.clip(np.rint(bler_sim.awgn_llr_channel(tx0, -0.5, k_prime / float(e), rng) * 4.0).astype(np.int32), -127, 127).tolist()
        rx2 = np.clip(np.rint(bler_sim.awgn_llr_channel(tx2, -0.5, k_prime / float(e), rng) * 4.0).astype(np.int32), -127, 127).tolist()
        cb0 = ref_dec.rate_dematch(rx0, bg=bg, z=z, rv=0, modulation_order=q_m, n_cb=n_cb_val, filler=n_filler)
        cb2_only = ref_dec.rate_dematch(rx2, bg=bg, z=z, rv=2, modulation_order=q_m, n_cb=n_cb_val, filler=n_filler)
        hc = ref_dec.HarqCombiner(n_cb_val)
        hc.combine(cb0)
        cb02 = hc.combine(cb2_only)
        r0 = bler_sim.decode_batch(np.asarray(cb0, dtype=np.int32)[None, :], bg=bg, z=z, config=cfg, n_filler=n_filler, truncate_unreceived_rows=True)
        r02 = bler_sim.decode_batch(np.asarray(cb02, dtype=np.int32)[None, :], bg=bg, z=z, config=cfg, n_filler=n_filler, truncate_unreceived_rows=True)
        if (not bool(r0.converged[0])) and bool(r02.converged[0]) and (r02.bits[0].tolist() == info):
            break
    assert (not bool(r0.converged[0])) and bool(r02.converged[0]) and (r02.bits[0].tolist() == info)
    cases.append(("e2e_harq_rv0", bg, z, 0, q_m, e, n_cb_val, n_filler, 0, rx0, [], cb0))
    cases.append(("e2e_harq_rv02", bg, z, 2, q_m, e, n_cb_val, n_filler, 1, rx2, cb0, cb02))
    print(f"  [DM ] {'e2e_harq_rv0+rv2':24s} BG1 Z= 64 RV0 fail (syn={int(r0.syndrome_weight[0])}) -> RV0+RV2 PASS in {int(r02.iterations[0])} iters!")

    lines = [str(len(cases))]
    for (name, bg, z, rv, q_m, e, n_cb_val, n_filler, comb_in_flag,
         raw_llrs, harq_in, out_ref) in cases:
        in_words = _pack_signed_bytes_le(raw_llrs, IN_LLR_BEATS_BYTES)
        harq_words = _pack_signed_bytes_le(harq_in, IN_LLR_BEATS_BYTES) if comb_in_flag else []
        out_words = _pack_signed_bytes_le(out_ref, IN_LLR_BEATS_BYTES)
        bg_flag = 1 if bg == 1 else 0
        lines.append(
            f"{bg_flag} {z} {rv} {q_m} {e} {n_cb_val} {n_filler} {comb_in_flag} "
            f"{len(in_words)} {len(harq_words)} {len(out_words)}"
        )
        lines.extend(in_words)
        lines.extend(harq_words)
        lines.extend(out_words)

    # Also append the E2E HARQ expected decoded bits & metadata at the end for chained DM->DEC test!
    e2e_info_words = _pack_bits_lsb_first(info, OUT_BIT_WIDTH)
    lines.append(f"{len(e2e_info_words)} {int(r02.iterations[0])} {int(r02.syndrome_weight[0])}")
    lines.extend(e2e_info_words)

    out_path.write_text("\n".join(lines) + "\n", encoding="ascii")
    print(f"Generated {out_path} ({len(cases)} rate-dematcher/HARQ golden vectors + E2E chain)")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--svh",
        type=Path,
        default=ROOT / "rtl" / "nr_ldpc_dec_tables.svh",
        help="Output SystemVerilog header for decoder core-edge ROM tables",
    )
    parser.add_argument(
        "--dec-vectors",
        type=Path,
        default=None,
        help="Optional output file for nr_ldpc_decoder_full golden test vectors",
    )
    parser.add_argument(
        "--dm-vectors",
        type=Path,
        default=None,
        help="Optional output file for nr_rate_dematcher + HARQ golden test vectors",
    )
    args = parser.parse_args()
    generate_svh(args.svh)
    if args.dec_vectors is not None:
        args.dec_vectors.parent.mkdir(parents=True, exist_ok=True)
        generate_decoder_vectors(args.dec_vectors)
    if args.dm_vectors is not None:
        args.dm_vectors.parent.mkdir(parents=True, exist_ok=True)
        generate_dematcher_vectors(args.dm_vectors)


if __name__ == "__main__":
    main()
