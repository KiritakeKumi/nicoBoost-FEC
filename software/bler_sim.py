# SPDX-License-Identifier: GPL-3.0-only
"""Vectorized 5G NR LDPC AWGN BLER simulator and fixed-point trade-off suite.

Supports:
- Floating-point layered Sum-Product (exact BP) reference decoder
- Floating-point layered Normalized Min-Sum reference decoder
- Parameterized fixed-point layered Min-Sum decoder matching RTL arithmetic:
    * Channel LLR bit-width W_ch in {6, 7, 8} (signed symmetric)
    * Variable / APP accumulator bit-width W_v in {8, 9, 10} (signed symmetric)
    * Check-to-variable message bit-width W_c in {6, 7, 8} (signed symmetric)
    * Normalized Min-Sum (alpha = 0.75 = (x*3)>>2, 0.8125 = (x*13)>>4,
      0.875 = (x*7)>>3) and Offset Min-Sum (beta = 1, 2)
    * Configurable max iterations, syndrome early-stop, optional CRC24B check
    * Multi-RV HARQ Incremental Redundancy (IR) soft combining

The (W_ch=8, W_v=8, W_c=8, NMS alpha=0.75) configuration is bit-exact with
``software/nr_ldpc_decoder.py``.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
import os
import time
from dataclasses import asdict, dataclass
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

try:
    from . import nr_ldpc as nr
    from . import nr_ldpc_tables as tables
except ImportError:
    import nr_ldpc as nr
    import nr_ldpc_tables as tables


# Supported NMS rational scalings: alpha -> (numerator, shift)
NMS_SCALES: Dict[float, Tuple[int, int]] = {
    0.75: (3, 2),
    0.8125: (13, 4),
    0.875: (7, 3),
    1.0: (1, 0),
}

# Precomputed byte-wise CRC-24B lookup table (polynomial 0x1800063)
def _build_crc24b_table() -> np.ndarray:
    poly = 0x800063
    tbl = np.zeros(256, dtype=np.uint32)
    for b in range(256):
        reg = b << 16
        for _ in range(8):
            if reg & 0x800000:
                reg = ((reg << 1) ^ poly) & 0xFFFFFF
            else:
                reg = (reg << 1) & 0xFFFFFF
        tbl[b] = reg
    return tbl


_CRC24B_TABLE = _build_crc24b_table()


def crc24b_remainder(bits: np.ndarray) -> int:
    """Compute 24-bit CRC-24B remainder for a 1D bit array (MSB-first)."""
    n = int(bits.shape[0])
    n_full_bytes = n // 8
    rem_bits = n % 8
    reg = 0
    if n_full_bytes:
        packed = np.packbits(bits[:n_full_bytes * 8].astype(np.uint8))
        tbl = _CRC24B_TABLE
        for byte_val in packed:
            idx = ((reg >> 16) ^ int(byte_val)) & 0xFF
            reg = ((reg << 8) ^ int(tbl[idx])) & 0xFFFFFF
    for i in range(n_full_bytes * 8, n):
        bit = int(bits[i])
        top = (reg >> 23) & 1
        reg = ((reg << 1) & 0xFFFFFF) ^ (0x800063 if (top ^ bit) else 0)
    return reg


def crc24b_check_batch(hard_bits: np.ndarray, k_prime: int) -> np.ndarray:
    """Return boolean array (B,) indicating CRC-24B pass on hard_bits[:, :k_prime]."""
    batch = hard_bits.shape[0]
    ok = np.zeros(batch, dtype=bool)
    for b in range(batch):
        ok[b] = (crc24b_remainder(hard_bits[b, :k_prime]) == 0)
    return ok


@dataclass(frozen=True)
class DecoderConfig:
    """Algorithm and fixed-point arithmetic parameters for the LDPC decoder."""

    name: str
    mode: str = "fixed"  # "float_sp", "float_nms", "fixed"
    w_ch: int = 8        # Channel LLR signed bit-width (symmetric: +/- (2^(W-1)-1))
    w_v: int = 8         # Variable / APP accumulator signed bit-width
    w_c: int = 8         # Check-to-variable message signed bit-width
    w_harq: int = 8      # HARQ buffer storage signed bit-width (default 8-bit DDR4)
    algorithm: str = "nms"  # "nms", "oms", or "sp" (float only)
    alpha: float = 0.75  # NMS normalization factor
    beta: int = 0        # OMS offset (integer LSBs in fixed mode)
    llr_scale: float = 2.0  # Multiplier mapping float LLR (2y/sigma^2) -> integer LSBs
    max_iter: int = 10
    early_stop: bool = True
    crc24b_check: bool = False

    @property
    def ch_max(self) -> int:
        return (1 << (self.w_ch - 1)) - 1

    @property
    def v_max(self) -> int:
        return (1 << (self.w_v - 1)) - 1

    @property
    def c_max(self) -> int:
        return (1 << (self.w_c - 1)) - 1

    @property
    def harq_max(self) -> int:
        return (1 << (self.w_harq - 1)) - 1


@dataclass(frozen=True)
class BatchDecodeResult:
    """Vectorized decode output for a batch of B code blocks."""

    bits: np.ndarray            # uint8 (B, K - n_filler)
    converged: np.ndarray       # bool  (B,)
    iterations: np.ndarray      # int32 (B,)
    syndrome_weight: np.ndarray # int32 (B,)
    crc_pass: Optional[np.ndarray] = None  # bool (B,) when crc24b_check=True


@dataclass(frozen=True)
class SnrPointResult:
    """Measured Monte Carlo metrics at one Eb/N0 point."""

    eb_n0_db: float
    frames: int
    block_errors: int
    bit_errors: int
    bler: float
    ber: float
    avg_iterations: float
    early_stop_rate: float
    false_converge_count: int


class LiftedGraph:
    """Precomputed lifted parity-check index tables for a (BG, Z) pair."""

    def __init__(self, bg: int, z: int):
        if bg not in (1, 2) or z not in tables.LIFTING_INDEX:
            raise ValueError(f"unsupported BG={bg} or Z={z}")
        self.bg = bg
        self.z = z
        graph = tables.BASE_GRAPHS[bg]
        self.m: int = graph["m"]
        self.n_full: int = graph["n_full"]
        self.n_short: int = graph["n_short"]
        self.k_cols: int = nr.SYSTEMATIC_COLUMNS[bg]
        self.k: int = self.k_cols * z
        self.n_vars: int = self.n_full * z

        shifts = nr._shifts(bg, z)
        row_edges: List[List[Tuple[int, int]]] = [[] for _ in range(self.m)]
        for (row, col), shift in shifts.items():
            row_edges[row].append((col, shift))

        self.row_degrees: List[int] = []
        self.row_var_idx: List[np.ndarray] = []
        i_vec = np.arange(z, dtype=np.int32)
        for r in range(self.m):
            edges = row_edges[r]
            d_r = len(edges)
            self.row_degrees.append(d_r)
            idx = np.empty((d_r, z), dtype=np.int32)
            for j, (col, shift) in enumerate(edges):
                idx[j, :] = col * z + ((i_vec + shift) % z)
            self.row_var_idx.append(idx)


_GRAPH_CACHE: Dict[Tuple[int, int], LiftedGraph] = {}


def get_graph(bg: int, z: int) -> LiftedGraph:
    key = (bg, z)
    graph = _GRAPH_CACHE.get(key)
    if graph is None:
        graph = LiftedGraph(bg, z)
        _GRAPH_CACHE[key] = graph
    return graph


def _k0(bg: int, z: int, n_cb: int, rv: int) -> int:
    return (nr.RV_NUMERATORS[bg][rv] * n_cb //
            (tables.BASE_GRAPHS[bg]["n_short"] * z)) * z


def build_rate_match_map(bg: int, z: int, rv: int, e: int,
                         modulation_order: int = 2,
                         n_cb: Optional[int] = None,
                         n_filler: int = 0) -> Tuple[np.ndarray, List[Tuple[np.ndarray, np.ndarray]]]:
    """Build exact rate-match / dematch index maps matching TS 38.212 5.4.2.

    Returns:
        tx_map: int32 array of length E mapping interleaved TX position -> circular
                buffer index in [0, n_cb).
        dematch_folds: list of (cb_indices, rx_positions) tuples partitioned so that
                within each fold all cb_indices are unique and sequential fold
                accumulation reproduces bit-exact saturating wrap addition.
    """
    if e % modulation_order != 0:
        raise ValueError("E must be a multiple of modulation_order")
    full = tables.BASE_GRAPHS[bg]["n_short"] * z
    n_cb_val = full if n_cb is None else n_cb
    if not 0 < n_cb_val <= full:
        raise ValueError("n_cb out of range")

    filler_start = (nr.SYSTEMATIC_COLUMNS[bg] - 2) * z - n_filler
    k0 = _k0(bg, z, n_cb_val, rv)

    selected_cb_idx = np.empty(e, dtype=np.int32)
    used = 0
    offset = 0
    limit = n_cb_val * (e + n_cb_val)
    while used < e:
        if offset >= limit:
            raise ValueError("circular buffer holds no transmittable bits")
        pos = (k0 + offset) % n_cb_val
        offset += 1
        if n_filler and filler_start <= pos < filler_start + n_filler:
            continue
        selected_cb_idx[used] = pos
        used += 1

    # Bit interleaving: interleaved[col * q_m + row] = selected[row * rows + col]
    rows = e // modulation_order
    # Map deinterleaved order -> received interleaved position
    rx_for_selected = np.empty(e, dtype=np.int32)
    tx_map = np.empty(e, dtype=np.int32)
    for r in range(modulation_order):
        cols = np.arange(rows, dtype=np.int32)
        sel_pos = r * rows + cols
        int_pos = cols * modulation_order + r
        tx_map[int_pos] = selected_cb_idx[sel_pos]
        rx_for_selected[sel_pos] = int_pos

    # Partition (selected_cb_idx, rx_for_selected) into non-overlapping folds
    # preserving exact sequential accumulation order per circular buffer index.
    occ_counts: Dict[int, int] = {}
    fold_lists: List[Tuple[List[int], List[int]]] = []
    for sel_i in range(e):
        cb_i = int(selected_cb_idx[sel_i])
        fold_idx = occ_counts.get(cb_i, 0)
        occ_counts[cb_i] = fold_idx + 1
        while len(fold_lists) <= fold_idx:
            fold_lists.append(([], []))
        fold_lists[fold_idx][0].append(cb_i)
        fold_lists[fold_idx][1].append(int(rx_for_selected[sel_i]))

    dematch_folds = [
        (np.asarray(cb_list, dtype=np.int32), np.asarray(rx_list, dtype=np.int32))
        for cb_list, rx_list in fold_lists
    ]
    return tx_map, dematch_folds


def rate_dematch_batch(rx_llrs: np.ndarray, *, bg: int, z: int, rv: int,
                       modulation_order: int = 2, n_cb: Optional[int] = None,
                       n_filler: int = 0, sat_limit: Optional[int] = 127,
                       dematch_folds: Optional[List[Tuple[np.ndarray, np.ndarray]]] = None) -> np.ndarray:
    """Vectorized rate dematching for a batch (B, E) -> circular buffer (B, n_cb)."""
    full = tables.BASE_GRAPHS[bg]["n_short"] * z
    n_cb_val = full if n_cb is None else n_cb
    e = rx_llrs.shape[1]
    if dematch_folds is None:
        _, dematch_folds = build_rate_match_map(
            bg, z, rv, e, modulation_order=modulation_order,
            n_cb=n_cb_val, n_filler=n_filler
        )
    batch = rx_llrs.shape[0]
    is_float = np.issubdtype(rx_llrs.dtype, np.floating)
    buf = np.zeros((batch, n_cb_val), dtype=np.float64 if is_float else np.int32)

    for cb_idx, rx_idx in dematch_folds:
        vals = rx_llrs[:, rx_idx]
        if is_float:
            buf[:, cb_idx] += vals
        else:
            acc = buf[:, cb_idx] + vals.astype(np.int32)
            if sat_limit is not None:
                np.clip(acc, -sat_limit, sat_limit, out=acc)
            buf[:, cb_idx] = acc

    if n_filler:
        filler_start = (nr.SYSTEMATIC_COLUMNS[bg] - 2) * z - n_filler
        if is_float:
            buf[:, filler_start:filler_start + n_filler] = 50.0
        elif sat_limit is not None:
            buf[:, filler_start:filler_start + n_filler] = sat_limit
    return buf


def _phi32(x: np.ndarray) -> np.ndarray:
    """Gallager phi(x) = -ln(tanh(x/2)) = log1p(2 / expm1(x)) in float32."""
    xc = np.clip(x, np.float32(1e-6), np.float32(16.0))
    return np.log1p(np.float32(2.0) / np.expm1(xc))


def _active_rows_for_cb(cb_llrs: np.ndarray, graph: LiftedGraph) -> int:
    """Count active check rows whose degree-1 extension parity column has nonzero input."""
    z = graph.z
    n_cb = cb_llrs.shape[1]
    max_col = min(graph.n_full, 2 + (n_cb + z - 1) // z)
    # Check highest column with any nonzero channel LLR in the batch
    active_m = 4
    for r in range(graph.m - 1, 3, -1):
        col = graph.k_cols + r
        if col >= max_col:
            continue
        start = (col - 2) * z
        end = min(start + z, n_cb)
        if end > start and np.any(cb_llrs[:, start:end] != 0):
            active_m = r + 1
            break
    return active_m


def decode_batch(cb_llrs: np.ndarray, *, bg: int, z: int, config: DecoderConfig,
                 n_filler: int = 0, truncate_unreceived_rows: bool = False) -> BatchDecodeResult:
    """Decode a batch of circular-buffer LLRs (B, n_cb) under ``config``.

    ``cb_llrs`` contains the post-dematch (and optionally post-HARQ-combined)
    LLRs starting at codeword index ``2*Z``.

    When ``truncate_unreceived_rows=True`` (matching hardware/OCUDU behavior),
    degree-1 extension check rows whose parity column has zero channel LLR are
    skipped since they contribute zero extrinsic information to all other nodes.
    """
    if config.max_iter < 0 or n_filler < 0:
        raise ValueError("invalid max_iter or n_filler")
    graph = get_graph(bg, z)
    batch, n_cb = cb_llrs.shape
    if n_cb > graph.n_short * z:
        raise ValueError("n_cb exceeds Ncb_full")
    if n_filler > graph.k:
        raise ValueError("n_filler exceeds K")

    active_m = _active_rows_for_cb(cb_llrs, graph) if truncate_unreceived_rows else graph.m

    if config.mode == "fixed":
        return _decode_batch_fixed(cb_llrs, graph, config, n_filler, active_m)
    if config.mode in ("float_sp", "float_nms"):
        return _decode_batch_float(cb_llrs, graph, config, n_filler, active_m)
    raise ValueError(f"unsupported decoder mode: {config.mode}")


def _decode_batch_fixed(cb_llrs: np.ndarray, graph: LiftedGraph,
                        config: DecoderConfig, n_filler: int,
                        active_m: int) -> BatchDecodeResult:
    batch, n_cb = cb_llrs.shape
    z = graph.z
    v_max = config.v_max
    c_max = config.c_max

    # Initialize full variable node array (B, n_full * z) in int16
    V = np.zeros((batch, graph.n_vars), dtype=np.int16)
    V[:, 2 * z:2 * z + n_cb] = np.clip(cb_llrs, -v_max, v_max).astype(np.int16)
    if n_filler:
        V[:, graph.k - n_filler:graph.k] = v_max

    # Check-to-variable messages per active base-graph row: shape (B, d_r, z)
    C = [np.zeros((batch, graph.row_degrees[r], z), dtype=np.int16) for r in range(active_m)]

    if config.algorithm == "nms":
        if config.alpha not in NMS_SCALES:
            raise ValueError(f"unsupported fixed NMS alpha={config.alpha}; choose from {sorted(NMS_SCALES)}")
        nms_num, nms_shift = NMS_SCALES[config.alpha]
    elif config.algorithm == "oms":
        nms_num, nms_shift = 1, 0
    else:
        raise ValueError(f"unsupported fixed-point algorithm: {config.algorithm}")

    converged = np.zeros(batch, dtype=bool)
    iterations = np.zeros(batch, dtype=np.int32)
    syndrome_weight = np.full(batch, active_m * z, dtype=np.int32)
    crc_pass = np.zeros(batch, dtype=bool) if config.crc24b_check else None
    k_prime = graph.k - n_filler

    active = np.arange(batch, dtype=np.int32)
    for it in range(1, config.max_iter + 1):
        if active.size == 0:
            break
        Va = V[active]  # copy of active rows for fast contiguous indexing

        for r in range(active_m):
            idx_r = graph.row_var_idx[r]
            Ca_r = C[r][active]
            # Extrinsic variable-to-check message (unclipped, matches nr_ldpc_decoder.py)
            inc = Va[:, idx_r] - Ca_r  # int16 (Ba, d_r, z)
            mag = np.abs(inc)
            neg = inc < 0
            row_parity = np.bitwise_xor.reduce(neg, axis=1, keepdims=True)
            out_neg = row_parity ^ neg

            if graph.row_degrees[r] > 1:
                part = np.partition(mag, 1, axis=1)
                min1 = part[:, 0:1, :]
                min2 = part[:, 1:2, :]
                out_mag = np.where(mag == min1, min2, min1)
            else:
                out_mag = mag

            if config.algorithm == "nms":
                scaled = (out_mag * nms_num) >> nms_shift
            else:
                scaled = np.maximum(np.int16(0), out_mag - np.int16(config.beta))

            np.minimum(scaled, np.int16(c_max), out=scaled)
            c_new = np.where(out_neg, -scaled, scaled).astype(np.int16)

            v_new = inc + c_new
            np.clip(v_new, -v_max, v_max, out=v_new)
            Va[:, idx_r] = v_new
            C[r][active] = c_new

        V[active] = Va

        # Compute syndrome weight on active frames across active check rows
        hard_a = Va < 0
        syn_w = np.zeros(active.size, dtype=np.int32)
        for r in range(active_m):
            syn_r = np.bitwise_xor.reduce(hard_a[:, graph.row_var_idx[r]], axis=1)
            syn_w += syn_r.sum(axis=1)

        syndrome_weight[active] = syn_w
        iterations[active] = it

        done_mask = (syn_w == 0)
        if config.crc24b_check and np.any(done_mask):
            zero_syn_local = np.nonzero(done_mask)[0]
            crc_ok_sub = crc24b_check_batch(hard_a[zero_syn_local, :k_prime], k_prime)
            assert crc_pass is not None
            crc_pass[active[zero_syn_local]] = crc_ok_sub
            done_mask[zero_syn_local] = crc_ok_sub

        if config.early_stop:
            newly_done = active[done_mask]
            converged[newly_done] = True
            active = active[~done_mask]

    if not config.early_stop:
        if config.crc24b_check:
            hard_all = (V[:, :k_prime] < 0)
            crc_all = crc24b_check_batch(hard_all, k_prime)
            assert crc_pass is not None
            crc_pass[:] = crc_all
            converged[:] = (syndrome_weight == 0) & crc_all
        else:
            converged[:] = (syndrome_weight == 0)

    out_bits = (V[:, :k_prime] < 0).astype(np.uint8)
    return BatchDecodeResult(out_bits, converged, iterations, syndrome_weight, crc_pass)


def _decode_batch_float(cb_llrs: np.ndarray, graph: LiftedGraph,
                        config: DecoderConfig, n_filler: int,
                        active_m: int) -> BatchDecodeResult:
    batch, n_cb = cb_llrs.shape
    z = graph.z
    v_clip = np.float32(30.0)

    V = np.zeros((batch, graph.n_vars), dtype=np.float32)
    V[:, 2 * z:2 * z + n_cb] = np.clip(cb_llrs, -30.0, 30.0).astype(np.float32)
    if n_filler:
        V[:, graph.k - n_filler:graph.k] = v_clip

    C = [np.zeros((batch, graph.row_degrees[r], z), dtype=np.float32) for r in range(active_m)]

    converged = np.zeros(batch, dtype=bool)
    iterations = np.zeros(batch, dtype=np.int32)
    syndrome_weight = np.full(batch, active_m * z, dtype=np.int32)
    crc_pass = np.zeros(batch, dtype=bool) if config.crc24b_check else None
    k_prime = graph.k - n_filler
    alpha32 = np.float32(config.alpha)

    active = np.arange(batch, dtype=np.int32)
    for it in range(1, config.max_iter + 1):
        if active.size == 0:
            break
        Va = V[active]

        for r in range(active_m):
            idx_r = graph.row_var_idx[r]
            Ca_r = C[r][active]
            inc = Va[:, idx_r] - Ca_r  # float32 (Ba, d_r, z)
            mag = np.abs(inc)
            neg = inc < 0.0
            row_parity = np.bitwise_xor.reduce(neg, axis=1, keepdims=True)
            out_neg = row_parity ^ neg

            if config.mode == "float_nms":
                if graph.row_degrees[r] > 1:
                    part = np.partition(mag, 1, axis=1)
                    min1 = part[:, 0:1, :]
                    min2 = part[:, 1:2, :]
                    out_mag = np.where(mag == min1, min2, min1) * alpha32
                else:
                    out_mag = mag * alpha32
            else:
                # Exact layered Sum-Product via Gallager phi-function with exact zero handling
                is_zero = (mag < np.float32(1e-6))
                zero_cnt = is_zero.sum(axis=1, keepdims=True)
                safe_mag = np.where(is_zero, np.float32(16.0), mag)
                u = _phi32(safe_mag)
                u = np.where(is_zero, np.float32(0.0), u)
                u_sum = u.sum(axis=1, keepdims=True)
                u_ext = np.maximum(u_sum - u, np.float32(1e-6))
                mag_all_nz = _phi32(u_ext)
                out_mag = np.where(
                    zero_cnt == 0,
                    mag_all_nz,
                    np.where((zero_cnt == 1) & is_zero, mag_all_nz, np.float32(0.0)),
                )
                np.minimum(out_mag, v_clip, out=out_mag)

            c_new = np.where(out_neg, -out_mag, out_mag)
            v_new = np.clip(inc + c_new, -v_clip, v_clip)
            Va[:, idx_r] = v_new
            C[r][active] = c_new

        V[active] = Va

        hard_a = Va < 0.0
        syn_w = np.zeros(active.size, dtype=np.int32)
        for r in range(active_m):
            syn_r = np.bitwise_xor.reduce(hard_a[:, graph.row_var_idx[r]], axis=1)
            syn_w += syn_r.sum(axis=1)

        syndrome_weight[active] = syn_w
        iterations[active] = it

        done_mask = (syn_w == 0)
        if config.crc24b_check and np.any(done_mask):
            zero_syn_local = np.nonzero(done_mask)[0]
            crc_ok_sub = crc24b_check_batch(hard_a[zero_syn_local, :k_prime], k_prime)
            assert crc_pass is not None
            crc_pass[active[zero_syn_local]] = crc_ok_sub
            done_mask[zero_syn_local] = crc_ok_sub

        if config.early_stop:
            newly_done = active[done_mask]
            converged[newly_done] = True
            active = active[~done_mask]

    if not config.early_stop:
        if config.crc24b_check:
            hard_all = (V[:, :k_prime] < 0.0)
            crc_all = crc24b_check_batch(hard_all, k_prime)
            assert crc_pass is not None
            crc_pass[:] = crc_all
            converged[:] = (syndrome_weight == 0) & crc_all
        else:
            converged[:] = (syndrome_weight == 0)

    out_bits = (V[:, :k_prime] < 0.0).astype(np.uint8)
    return BatchDecodeResult(out_bits, converged, iterations, syndrome_weight, crc_pass)


def decode_single_compat(llrs: Sequence[int], *, bg: int, z: int, rv: int = 0,
                         modulation_order: int = 1, n_cb: Optional[int] = None,
                         n_filler: int = 0, iteration_limit: int = 10,
                         early_stop: bool = True,
                         config: Optional[DecoderConfig] = None) -> Tuple[List[int], bool, int, int]:
    """Single-CB convenience wrapper matching ``nr_ldpc_decoder.decode`` signature."""
    cfg = config or DecoderConfig(
        name="fixed_8_8_8_nms075",
        mode="fixed",
        w_ch=8,
        w_v=8,
        w_c=8,
        algorithm="nms",
        alpha=0.75,
        max_iter=iteration_limit,
        early_stop=early_stop,
    )
    rx = np.asarray(llrs, dtype=np.int32)[None, :]
    cb = rate_dematch_batch(
        rx, bg=bg, z=z, rv=rv, modulation_order=modulation_order,
        n_cb=n_cb, n_filler=n_filler, sat_limit=cfg.ch_max,
    )
    res = decode_batch(cb, bg=bg, z=z, config=cfg, n_filler=n_filler)
    return (
        res.bits[0].tolist(),
        bool(res.converged[0]),
        int(res.iterations[0]),
        int(res.syndrome_weight[0]),
    )


def generate_random_codewords(rng: np.random.Generator, count: int, *,
                              bg: int, z: int, n_filler: int = 0,
                              attach_crc24b: bool = False) -> Tuple[np.ndarray, np.ndarray]:
    """Encode ``count`` random code blocks via 3GPP TS 38.212 ``nr_ldpc.encode_code_block``.

    Returns:
        info_bits: uint8 (count, K - n_filler) (includes 24B CRC if attach_crc24b)
        cb_bits:   uint8 (count, n_short * z) punctured codeword (filler set to 0)
    """
    graph = get_graph(bg, z)
    k_prime = graph.k - n_filler
    info_bits = np.empty((count, k_prime), dtype=np.uint8)
    cb_bits = np.empty((count, graph.n_short * z), dtype=np.uint8)
    payload_len = k_prime - 24 if attach_crc24b else k_prime
    if payload_len <= 0:
        raise ValueError("K - n_filler too small for CRC24B")

    for i in range(count):
        raw = rng.integers(0, 2, size=payload_len, dtype=np.uint8).tolist()
        if attach_crc24b:
            sys_bits = nr.attach_crc(raw, "24B")
        else:
            sys_bits = raw
        info_bits[i, :] = sys_bits
        block = sys_bits + ([None] * n_filler)
        cw = nr.encode_code_block(block, bg, z)
        punctured = cw[2 * z:]
        cb_bits[i, :] = [0 if b is None else b for b in punctured]
    return info_bits, cb_bits


def awgn_llr_channel(tx_bits: np.ndarray, eb_n0_db: float, code_rate: float,
                     rng: np.random.Generator) -> np.ndarray:
    """BPSK/QPSK AWGN channel returning exact float64 LLRs = 2*y / sigma^2.

    Convention: bit 0 -> +1.0, bit 1 -> -1.0, positive LLR == bit 0.
    For Gray-mapped BPSK (q_m=1) and QPSK (q_m=2), per-bit Es/N0 = R * Eb/N0.
    """
    eb_n0_lin = 10.0 ** (eb_n0_db / 10.0)
    es_n0_lin = code_rate * eb_n0_lin
    sigma2 = 1.0 / (2.0 * es_n0_lin)
    sigma = math.sqrt(sigma2)
    symbols = np.where(tx_bits == 0, 1.0, -1.0)
    y = symbols + rng.normal(0.0, sigma, size=tx_bits.shape)
    return (2.0 / sigma2) * y


def quantize_llrs(float_llrs: np.ndarray, config: DecoderConfig) -> np.ndarray:
    """Quantize floating-point LLRs to symmetric signed W_ch-bit integers."""
    scaled = np.rint(float_llrs * config.llr_scale).astype(np.int32)
    return np.clip(scaled, -config.ch_max, config.ch_max)


def _eval_snr_point(task: Tuple[Any, ...]) -> Tuple[int, Dict[str, SnrPointResult]]:
    """Evaluate one Eb/N0 point across all configs (top-level for multiprocessing)."""
    (
        snr_idx, eb_n0_db, bg, z, e, configs, rv_sequence, modulation_order,
        n_cb_val, n_filler, max_frames, min_errors, batch_size, seed,
        pool_info, pool_cb,
    ) = task
    graph = get_graph(bg, z)
    k_prime = graph.k - n_filler
    code_rate = k_prime / float(e)
    pool_size = pool_info.shape[0]
    rv_maps = [
        build_rate_match_map(bg, z, rv, e, modulation_order=modulation_order,
                             n_cb=n_cb_val, n_filler=n_filler)
        for rv in rv_sequence
    ]

    ch_rng = np.random.default_rng(seed + 1009 * (snr_idx + 1))

    frames_done = {cfg.name: 0 for cfg in configs}
    blk_errs = {cfg.name: 0 for cfg in configs}
    bit_errs = {cfg.name: 0 for cfg in configs}
    iter_sum = {cfg.name: 0 for cfg in configs}
    early_sum = {cfg.name: 0 for cfg in configs}
    false_conv = {cfg.name: 0 for cfg in configs}
    cfg_done = {cfg.name: False for cfg in configs}

    total_sent = 0
    while total_sent < max_frames and not all(cfg_done.values()):
        cur_b = min(batch_size, max_frames - total_sent)
        idxs = (np.arange(total_sent, total_sent + cur_b) % pool_size)
        info_b = pool_info[idxs]
        cb_b = pool_cb[idxs]

        rx_float_per_rv = []
        for tx_map, _ in rv_maps:
            tx_bits = cb_b[:, tx_map]
            rx_float_per_rv.append(awgn_llr_channel(tx_bits, eb_n0_db, code_rate, ch_rng))

        for cfg in configs:
            if cfg_done[cfg.name]:
                continue

            if cfg.mode == "fixed":
                cb_comb = np.zeros((cur_b, n_cb_val), dtype=np.int32)
                for rv_i, rv in enumerate(rv_sequence):
                    _, folds = rv_maps[rv_i]
                    q_rx = quantize_llrs(rx_float_per_rv[rv_i], cfg)
                    dm = rate_dematch_batch(
                        q_rx, bg=bg, z=z, rv=rv,
                        modulation_order=modulation_order,
                        n_cb=n_cb_val, n_filler=n_filler,
                        sat_limit=cfg.ch_max, dematch_folds=folds,
                    )
                    if rv_i == 0:
                        cb_comb = dm
                    else:
                        cb_comb = np.clip(cb_comb + dm, -cfg.harq_max, cfg.harq_max)
                        if n_filler:
                            fstart = (nr.SYSTEMATIC_COLUMNS[bg] - 2) * z - n_filler
                            cb_comb[:, fstart:fstart + n_filler] = cfg.harq_max
            else:
                cb_comb = np.zeros((cur_b, n_cb_val), dtype=np.float64)
                for rv_i, rv in enumerate(rv_sequence):
                    _, folds = rv_maps[rv_i]
                    dm = rate_dematch_batch(
                        rx_float_per_rv[rv_i], bg=bg, z=z, rv=rv,
                        modulation_order=modulation_order,
                        n_cb=n_cb_val, n_filler=n_filler,
                        sat_limit=None, dematch_folds=folds,
                    )
                    if rv_i == 0:
                        cb_comb = dm
                    else:
                        cb_comb = cb_comb + dm
                        if n_filler:
                            fstart = (nr.SYSTEMATIC_COLUMNS[bg] - 2) * z - n_filler
                            cb_comb[:, fstart:fstart + n_filler] = 50.0

            dec = decode_batch(
                cb_comb, bg=bg, z=z, config=cfg, n_filler=n_filler,
                truncate_unreceived_rows=True,
            )
            bit_diff = (dec.bits != info_b)
            per_frame_bit_err = bit_diff.sum(axis=1)
            frame_err = (per_frame_bit_err > 0) | (~dec.converged)
            f_conv = dec.converged & (per_frame_bit_err > 0)

            frames_done[cfg.name] += cur_b
            blk_errs[cfg.name] += int(frame_err.sum())
            bit_errs[cfg.name] += int(per_frame_bit_err.sum())
            iter_sum[cfg.name] += int(dec.iterations.sum())
            early_sum[cfg.name] += int((dec.converged & (dec.iterations < cfg.max_iter)).sum())
            false_conv[cfg.name] += int(f_conv.sum())

            if blk_errs[cfg.name] >= min_errors and frames_done[cfg.name] >= batch_size:
                cfg_done[cfg.name] = True

        total_sent += cur_b

    out: Dict[str, SnrPointResult] = {}
    for cfg in configs:
        n_f = frames_done[cfg.name]
        be = blk_errs[cfg.name]
        bie = bit_errs[cfg.name]
        out[cfg.name] = SnrPointResult(
            eb_n0_db=float(eb_n0_db),
            frames=n_f,
            block_errors=be,
            bit_errors=bie,
            bler=be / float(n_f),
            ber=bie / float(n_f * k_prime),
            avg_iterations=iter_sum[cfg.name] / float(n_f),
            early_stop_rate=early_sum[cfg.name] / float(n_f),
            false_converge_count=false_conv[cfg.name],
        )
    return snr_idx, out


def run_awgn_sweep(*, bg: int, z: int, e: int, eb_n0_dbs: Sequence[float],
                   configs: Sequence[DecoderConfig],
                   rv_sequence: Sequence[int] = (0,),
                   modulation_order: int = 2,
                   n_cb: Optional[int] = None,
                   n_filler: int = 0,
                   max_frames: int = 500,
                   min_errors: int = 40,
                   batch_size: int = 100,
                   seed: int = 20261206,
                   attach_crc24b: bool = False,
                   executor: Optional[ProcessPoolExecutor] = None) -> Dict[str, List[SnrPointResult]]:
    """Run paired Monte Carlo AWGN BLER sweeps over multiple decoder configs.

    All configs at a given Eb/N0 point see the exact same random codewords and
    exact same AWGN noise realizations, eliminating Monte Carlo variance when
    comparing fixed-point losses against the floating-point reference.

    When ``len(rv_sequence) > 1`` (e.g. ``(0, 2)``), each transmission in
    ``rv_sequence`` experiences an independent AWGN channel realization and is
    soft-combined in the circular buffer before decoding. ``code_rate`` for
    Eb/N0 calibration uses the single-transmission rate ``(K - n_filler) / E``
    (standard 3GPP HARQ Es/N0 vs first-transmission Eb/N0 convention).
    """
    graph = get_graph(bg, z)
    n_cb_val = graph.n_short * z if n_cb is None else n_cb

    cw_rng = np.random.default_rng(seed)
    pool_size = min(max_frames, max(batch_size, 200))
    pool_info, pool_cb = generate_random_codewords(
        cw_rng, pool_size, bg=bg, z=z, n_filler=n_filler, attach_crc24b=attach_crc24b
    )

    tasks = [
        (
            snr_idx, float(eb_n0_db), bg, z, e, tuple(configs), tuple(rv_sequence),
            modulation_order, n_cb_val, n_filler, max_frames, min_errors,
            batch_size, seed, pool_info, pool_cb,
        )
        for snr_idx, eb_n0_db in enumerate(eb_n0_dbs)
    ]

    if executor is not None and len(tasks) > 1:
        evaluated = list(executor.map(_eval_snr_point, tasks))
    else:
        evaluated = [_eval_snr_point(t) for t in tasks]

    evaluated.sort(key=lambda item: item[0])
    results: Dict[str, List[SnrPointResult]] = {cfg.name: [] for cfg in configs}
    for _, pt_map in evaluated:
        for cfg in configs:
            results[cfg.name].append(pt_map[cfg.name])
    return results


def estimate_snr_at_bler(points: Sequence[SnrPointResult], target_bler: float = 0.01) -> Optional[float]:
    """Log-linear interpolation of Eb/N0 (dB) required to reach ``target_bler``."""
    pts = sorted(points, key=lambda p: p.eb_n0_db)
    for i in range(len(pts) - 1):
        b0, b1 = pts[i].bler, pts[i + 1].bler
        if b0 >= target_bler >= b1 and b0 > b1:
            s0, s1 = pts[i].eb_n0_db, pts[i + 1].eb_n0_db
            y0 = math.log10(max(b0, 1e-9))
            y1 = math.log10(max(b1, 1e-9))
            yt = math.log10(target_bler)
            if abs(y0 - y1) < 1e-12:
                return s0
            frac = (yt - y0) / (y1 - y0)
            return s0 + frac * (s1 - s0)
    return None


def _worker_init() -> None:
    os.environ["OMP_NUM_THREADS"] = "1"
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    os.environ["MKL_NUM_THREADS"] = "1"


def default_comparison_configs(max_iter: int = 10) -> List[DecoderConfig]:
    """Standard comparison matrix covering float reference and RTL fixed-point candidates."""
    return [
        DecoderConfig("float_sp", mode="float_sp", algorithm="sp", max_iter=max_iter),
        DecoderConfig("float_nms_075", mode="float_nms", algorithm="nms", alpha=0.75, max_iter=max_iter),
        DecoderConfig("fix_8_8_8_nms075", mode="fixed", w_ch=8, w_v=8, w_c=8, w_harq=8,
                      algorithm="nms", alpha=0.75, llr_scale=2.0, max_iter=max_iter),
        DecoderConfig("fix_6_8_6_nms075", mode="fixed", w_ch=6, w_v=8, w_c=6, w_harq=8,
                      algorithm="nms", alpha=0.75, llr_scale=2.0, max_iter=max_iter),
        DecoderConfig("fix_7_9_7_nms075", mode="fixed", w_ch=7, w_v=9, w_c=7, w_harq=8,
                      algorithm="nms", alpha=0.75, llr_scale=3.0, max_iter=max_iter),
        DecoderConfig("fix_8_10_8_nms075", mode="fixed", w_ch=8, w_v=10, w_c=8, w_harq=8,
                      algorithm="nms", alpha=0.75, llr_scale=4.0, max_iter=max_iter),
        DecoderConfig("fix_7_9_7_oms1", mode="fixed", w_ch=7, w_v=9, w_c=7, w_harq=8,
                      algorithm="oms", beta=1, llr_scale=3.0, max_iter=max_iter),
    ]


def run_full_campaign(max_frames: int = 1000, seed: int = 20261206,
                      workers: Optional[int] = None) -> Dict[str, object]:
    """Execute the reproducible Track B1 Monte Carlo campaign."""
    t0 = time.perf_counter()
    if workers is None:
        workers = min(12, os.cpu_count() or 1)
    report: Dict[str, object] = {
        "seed": seed,
        "max_frames": max_frames,
        "workers": workers,
        "campaigns": {},
    }

    def _run_all(ex: Optional[ProcessPoolExecutor]) -> None:
        cfgs_10 = default_comparison_configs(max_iter=10)

        # 1. BG1 R=1/2 (Z=64, K=1408, E=2816, q_m=2)
        bg1_r12_snrs = [0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5]
        res_bg1_r12 = run_awgn_sweep(
            bg=1, z=64, e=2816, eb_n0_dbs=bg1_r12_snrs, configs=cfgs_10,
            modulation_order=2, max_frames=max_frames, min_errors=50, batch_size=100,
            seed=seed + 1, attach_crc24b=True, executor=ex,
        )
        report["campaigns"]["bg1_z64_r050"] = {
            "params": {"bg": 1, "z": 64, "k": 1408, "e": 2816, "rate": 0.5, "qm": 2, "rv": [0], "max_iter": 10},
            "results": {k: [asdict(p) for p in v] for k, v in res_bg1_r12.items()},
            "eb_n0_at_bler_1e2": {k: estimate_snr_at_bler(v, 0.01) for k, v in res_bg1_r12.items()},
            "eb_n0_at_bler_1e1": {k: estimate_snr_at_bler(v, 0.1) for k, v in res_bg1_r12.items()},
        }

        # 2. BG1 R=2/3 (Z=64, K=1408, E=2112, q_m=2)
        bg1_r23_snrs = [1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0, 3.25]
        res_bg1_r23 = run_awgn_sweep(
            bg=1, z=64, e=2112, eb_n0_dbs=bg1_r23_snrs, configs=cfgs_10,
            modulation_order=2, max_frames=max_frames, min_errors=50, batch_size=100,
            seed=seed + 2, attach_crc24b=True, executor=ex,
        )
        report["campaigns"]["bg1_z64_r067"] = {
            "params": {"bg": 1, "z": 64, "k": 1408, "e": 2112, "rate": round(1408 / 2112, 4), "qm": 2, "rv": [0], "max_iter": 10},
            "results": {k: [asdict(p) for p in v] for k, v in res_bg1_r23.items()},
            "eb_n0_at_bler_1e2": {k: estimate_snr_at_bler(v, 0.01) for k, v in res_bg1_r23.items()},
            "eb_n0_at_bler_1e1": {k: estimate_snr_at_bler(v, 0.1) for k, v in res_bg1_r23.items()},
        }

        # 3. BG2 R=1/5 (Z=32, K=320, E=1600, q_m=2)
        bg2_r15_snrs = [-0.5, 0.0, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0]
        res_bg2_r15 = run_awgn_sweep(
            bg=2, z=32, e=1600, eb_n0_dbs=bg2_r15_snrs, configs=cfgs_10,
            modulation_order=2, max_frames=max_frames, min_errors=50, batch_size=100,
            seed=seed + 3, attach_crc24b=True, executor=ex,
        )
        report["campaigns"]["bg2_z32_r020"] = {
            "params": {"bg": 2, "z": 32, "k": 320, "e": 1600, "rate": 0.2, "qm": 2, "rv": [0], "max_iter": 10},
            "results": {k: [asdict(p) for p in v] for k, v in res_bg2_r15.items()},
            "eb_n0_at_bler_1e2": {k: estimate_snr_at_bler(v, 0.01) for k, v in res_bg2_r15.items()},
            "eb_n0_at_bler_1e1": {k: estimate_snr_at_bler(v, 0.1) for k, v in res_bg2_r15.items()},
        }

        # 4. BG2 R=1/3 (Z=64, K=640, E=1920, q_m=2)
        bg2_r13_snrs = [0.0, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25]
        res_bg2_r13 = run_awgn_sweep(
            bg=2, z=64, e=1920, eb_n0_dbs=bg2_r13_snrs, configs=cfgs_10,
            modulation_order=2, max_frames=max_frames, min_errors=50, batch_size=100,
            seed=seed + 4, attach_crc24b=True, executor=ex,
        )
        report["campaigns"]["bg2_z64_r033"] = {
            "params": {"bg": 2, "z": 64, "k": 640, "e": 1920, "rate": round(640 / 1920, 4), "qm": 2, "rv": [0], "max_iter": 10},
            "results": {k: [asdict(p) for p in v] for k, v in res_bg2_r13.items()},
            "eb_n0_at_bler_1e2": {k: estimate_snr_at_bler(v, 0.01) for k, v in res_bg2_r13.items()},
            "eb_n0_at_bler_1e1": {k: estimate_snr_at_bler(v, 0.1) for k, v in res_bg2_r13.items()},
        }

        # 5. Scaling rule comparison on BG1 Z=64 R=1/2 (NMS 0.75/0.8125/0.875 vs OMS beta=1/2)
        scale_cfgs = [
            DecoderConfig("float_sp", mode="float_sp", algorithm="sp", max_iter=10),
            DecoderConfig("fix_7_9_7_nms075", mode="fixed", w_ch=7, w_v=9, w_c=7,
                          algorithm="nms", alpha=0.75, llr_scale=3.0, max_iter=10),
            DecoderConfig("fix_7_9_7_nms08125", mode="fixed", w_ch=7, w_v=9, w_c=7,
                          algorithm="nms", alpha=0.8125, llr_scale=3.0, max_iter=10),
            DecoderConfig("fix_7_9_7_nms0875", mode="fixed", w_ch=7, w_v=9, w_c=7,
                          algorithm="nms", alpha=0.875, llr_scale=3.0, max_iter=10),
            DecoderConfig("fix_7_9_7_oms1", mode="fixed", w_ch=7, w_v=9, w_c=7,
                          algorithm="oms", beta=1, llr_scale=3.0, max_iter=10),
            DecoderConfig("fix_7_9_7_oms2", mode="fixed", w_ch=7, w_v=9, w_c=7,
                          algorithm="oms", beta=2, llr_scale=3.0, max_iter=10),
        ]
        res_scale = run_awgn_sweep(
            bg=1, z=64, e=2816, eb_n0_dbs=[1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5],
            configs=scale_cfgs, modulation_order=2, max_frames=max_frames,
            min_errors=50, batch_size=100, seed=seed + 8, attach_crc24b=True, executor=ex,
        )
        report["campaigns"]["scaling_rule_bg1_z64_r050"] = {
            "params": {"bg": 1, "z": 64, "k": 1408, "e": 2816, "rate": 0.5, "qm": 2, "rv": [0], "max_iter": 10},
            "results": {k: [asdict(p) for p in v] for k, v in res_scale.items()},
            "eb_n0_at_bler_1e2": {k: estimate_snr_at_bler(v, 0.01) for k, v in res_scale.items()},
            "eb_n0_at_bler_1e1": {k: estimate_snr_at_bler(v, 0.1) for k, v in res_scale.items()},
        }

        # 6. BG1 Z=384 full-size spot check (K=8448, E=16896, R=1/2, q_m=2)
        cfgs_z384 = [
            DecoderConfig("float_sp", mode="float_sp", algorithm="sp", max_iter=10),
            DecoderConfig("fix_8_8_8_nms075", mode="fixed", w_ch=8, w_v=8, w_c=8,
                          algorithm="nms", alpha=0.75, llr_scale=2.0, max_iter=10),
            DecoderConfig("fix_6_8_6_nms075", mode="fixed", w_ch=6, w_v=8, w_c=6,
                          algorithm="nms", alpha=0.75, llr_scale=2.0, max_iter=10),
            DecoderConfig("fix_7_9_7_nms075", mode="fixed", w_ch=7, w_v=9, w_c=7,
                          algorithm="nms", alpha=0.75, llr_scale=3.0, max_iter=10),
            DecoderConfig("fix_8_10_8_nms075", mode="fixed", w_ch=8, w_v=10, w_c=8,
                          algorithm="nms", alpha=0.75, llr_scale=4.0, max_iter=10),
        ]
        res_z384 = run_awgn_sweep(
            bg=1, z=384, e=16896, eb_n0_dbs=[0.75, 1.0, 1.25, 1.5, 1.75, 2.0],
            configs=cfgs_z384, modulation_order=2, max_frames=min(250, max_frames),
            min_errors=25, batch_size=50, seed=seed + 5, attach_crc24b=True, executor=ex,
        )
        report["campaigns"]["bg1_z384_r050"] = {
            "params": {"bg": 1, "z": 384, "k": 8448, "e": 16896, "rate": 0.5, "qm": 2, "rv": [0], "max_iter": 10},
            "results": {k: [asdict(p) for p in v] for k, v in res_z384.items()},
            "eb_n0_at_bler_1e2": {k: estimate_snr_at_bler(v, 0.01) for k, v in res_z384.items()},
            "eb_n0_at_bler_1e1": {k: estimate_snr_at_bler(v, 0.1) for k, v in res_z384.items()},
        }

        # 7. Iteration sweep (max_iter = 6, 8, 10, 15) on BG1 Z=64 R=1/2
        iter_cfgs = [
            DecoderConfig("fix_7_9_7_nms075_i6", mode="fixed", w_ch=7, w_v=9, w_c=7,
                          algorithm="nms", alpha=0.75, llr_scale=3.0, max_iter=6),
            DecoderConfig("fix_7_9_7_nms075_i8", mode="fixed", w_ch=7, w_v=9, w_c=7,
                          algorithm="nms", alpha=0.75, llr_scale=3.0, max_iter=8),
            DecoderConfig("fix_7_9_7_nms075_i10", mode="fixed", w_ch=7, w_v=9, w_c=7,
                          algorithm="nms", alpha=0.75, llr_scale=3.0, max_iter=10),
            DecoderConfig("fix_7_9_7_nms075_i15", mode="fixed", w_ch=7, w_v=9, w_c=7,
                          algorithm="nms", alpha=0.75, llr_scale=3.0, max_iter=15),
            DecoderConfig("fix_8_10_8_nms075_i8", mode="fixed", w_ch=8, w_v=10, w_c=8,
                          algorithm="nms", alpha=0.75, llr_scale=4.0, max_iter=8),
            DecoderConfig("fix_8_10_8_nms075_i10", mode="fixed", w_ch=8, w_v=10, w_c=8,
                          algorithm="nms", alpha=0.75, llr_scale=4.0, max_iter=10),
            DecoderConfig("fix_8_10_8_nms075_i15", mode="fixed", w_ch=8, w_v=10, w_c=8,
                          algorithm="nms", alpha=0.75, llr_scale=4.0, max_iter=15),
        ]
        res_iter = run_awgn_sweep(
            bg=1, z=64, e=2816, eb_n0_dbs=[1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5],
            configs=iter_cfgs, modulation_order=2, max_frames=max_frames,
            min_errors=50, batch_size=100, seed=seed + 6, attach_crc24b=True, executor=ex,
        )
        report["campaigns"]["iter_sweep_bg1_z64_r050"] = {
            "params": {"bg": 1, "z": 64, "k": 1408, "e": 2816, "rate": 0.5, "qm": 2, "rv": [0]},
            "results": {k: [asdict(p) for p in v] for k, v in res_iter.items()},
            "eb_n0_at_bler_1e2": {k: estimate_snr_at_bler(v, 0.01) for k, v in res_iter.items()},
            "eb_n0_at_bler_1e1": {k: estimate_snr_at_bler(v, 0.1) for k, v in res_iter.items()},
        }

        # 8. HARQ IR combining gain: RV0 alone vs RV0 + RV2 (BG1 Z=64 R_1tx=2/3, E=2112)
        harq_cfgs = [
            DecoderConfig("float_sp", mode="float_sp", algorithm="sp", max_iter=10),
            DecoderConfig("fix_8_8_8_nms075", mode="fixed", w_ch=8, w_v=8, w_c=8, w_harq=8,
                          algorithm="nms", alpha=0.75, llr_scale=2.0, max_iter=10),
            DecoderConfig("fix_7_9_7_nms075", mode="fixed", w_ch=7, w_v=9, w_c=7, w_harq=8,
                          algorithm="nms", alpha=0.75, llr_scale=3.0, max_iter=10),
            DecoderConfig("fix_8_10_8_nms075", mode="fixed", w_ch=8, w_v=10, w_c=8, w_harq=8,
                          algorithm="nms", alpha=0.75, llr_scale=4.0, max_iter=10),
        ]
        res_harq_rv0 = run_awgn_sweep(
            bg=1, z=64, e=2112, eb_n0_dbs=[-1.5, -1.0, -0.5, 0.0, 1.5, 2.0, 2.5, 3.0, 3.25],
            configs=harq_cfgs, rv_sequence=(0,), modulation_order=2,
            max_frames=max_frames, min_errors=50, batch_size=100,
            seed=seed + 7, attach_crc24b=True, executor=ex,
        )
        res_harq_rv02 = run_awgn_sweep(
            bg=1, z=64, e=2112, eb_n0_dbs=[-2.5, -2.0, -1.5, -1.25, -1.0, -0.75, -0.5, 0.0],
            configs=harq_cfgs, rv_sequence=(0, 2), modulation_order=2,
            max_frames=max_frames, min_errors=50, batch_size=100,
            seed=seed + 7, attach_crc24b=True, executor=ex,
        )
        report["campaigns"]["harq_bg1_z64_r067_rv0"] = {
            "params": {"bg": 1, "z": 64, "k": 1408, "e": 2112, "rate_1tx": round(1408 / 2112, 4), "rv": [0], "max_iter": 10},
            "results": {k: [asdict(p) for p in v] for k, v in res_harq_rv0.items()},
            "eb_n0_at_bler_1e2": {k: estimate_snr_at_bler(v, 0.01) for k, v in res_harq_rv0.items()},
            "eb_n0_at_bler_1e1": {k: estimate_snr_at_bler(v, 0.1) for k, v in res_harq_rv0.items()},
        }
        report["campaigns"]["harq_bg1_z64_r067_rv0_rv2"] = {
            "params": {"bg": 1, "z": 64, "k": 1408, "e": 2112, "rate_1tx": round(1408 / 2112, 4), "rv": [0, 2], "max_iter": 10},
            "results": {k: [asdict(p) for p in v] for k, v in res_harq_rv02.items()},
            "eb_n0_at_bler_1e2": {k: estimate_snr_at_bler(v, 0.01) for k, v in res_harq_rv02.items()},
            "eb_n0_at_bler_1e1": {k: estimate_snr_at_bler(v, 0.1) for k, v in res_harq_rv02.items()},
        }

    if workers > 1:
        with ProcessPoolExecutor(max_workers=workers, initializer=_worker_init) as ex:
            _run_all(ex)
    else:
        _run_all(None)

    report["elapsed_seconds"] = round(time.perf_counter() - t0, 2)
    return report


def _print_summary(report: Dict[str, object]) -> None:
    print(f"BLER campaign completed in {report['elapsed_seconds']}s "
          f"(seed={report['seed']}, max_frames={report['max_frames']}, workers={report['workers']})")
    campaigns = report["campaigns"]
    assert isinstance(campaigns, dict)
    for cname, cdata in campaigns.items():
        print(f"\n=== {cname} ({cdata['params']}) ===")
        snrs_1e2 = cdata["eb_n0_at_bler_1e2"]
        snrs_1e1 = cdata["eb_n0_at_bler_1e1"]
        ref_1e2 = snrs_1e2.get("float_sp")
        ref_1e1 = snrs_1e1.get("float_sp")
        print(f"{'Config':22s} | {'Eb/N0@1e-1':>10s} | {'dB loss':>8s} | {'Eb/N0@1e-2':>10s} | {'dB loss':>8s}")
        print("-" * 70)
        for cfg_name in cdata["results"]:
            s1 = snrs_1e1.get(cfg_name)
            s2 = snrs_1e2.get(cfg_name)
            d1 = (s1 - ref_1e1) if (s1 is not None and ref_1e1 is not None) else None
            d2 = (s2 - ref_1e2) if (s2 is not None and ref_1e2 is not None) else None
            s1_str = f"{s1:8.3f}dB" if s1 is not None else "       N/A"
            s2_str = f"{s2:8.3f}dB" if s2 is not None else "       N/A"
            d1_str = f"{d1:+7.3f}" if d1 is not None else "     N/A"
            d2_str = f"{d2:+7.3f}" if d2 is not None else "     N/A"
            print(f"{cfg_name:22s} | {s1_str:>10s} | {d1_str:>8s} | {s2_str:>10s} | {d2_str:>8s}")


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="5G NR LDPC AWGN BLER simulator")
    parser.add_argument("--max-frames", type=int, default=1000,
                        help="Maximum code blocks per SNR point (default: 1000)")
    parser.add_argument("--seed", type=int, default=20261206,
                        help="Deterministic PRNG seed")
    parser.add_argument("--workers", type=int, default=min(12, os.cpu_count() or 1),
                        help="Number of worker processes for parallel SNR sweeps")
    parser.add_argument("--json-out", type=str, default=None,
                        help="Optional path to save full JSON sweep results")
    args = parser.parse_args(argv)

    report = run_full_campaign(max_frames=args.max_frames, seed=args.seed, workers=args.workers)
    _print_summary(report)
    if args.json_out:
        with open(args.json_out, "w", encoding="utf-8") as fh:
            json.dump(report, fh, indent=2)
        print(f"\nSaved JSON report to {args.json_out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
