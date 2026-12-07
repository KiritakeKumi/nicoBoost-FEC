# SPDX-License-Identifier: GPL-3.0-only
"""Small, executable NR LDPC decoder model.

LLRs use the convention ``positive == bit zero``.  The model deliberately
uses integer, signed 8-bit soft values throughout: addition and every check
message update saturate to [-127, 127].  It is intended as the algorithm
specification slice for later RTL, not as a performance model.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Sequence

try:
    from . import nr_ldpc as nr
    from . import nr_ldpc_tables as tables
except ImportError:
    import nr_ldpc as nr
    import nr_ldpc_tables as tables

LLR_MIN = -127
LLR_MAX = 127


def _sat(value: int) -> int:
    return max(LLR_MIN, min(LLR_MAX, int(value)))


def _k0(bg: int, z: int, n_cb: int, rv: int) -> int:
    return (nr.RV_NUMERATORS[bg][rv] * n_cb //
            (tables.BASE_GRAPHS[bg]["n_short"] * z)) * z


def rate_dematch(llrs: Sequence[int], *, bg: int, z: int, rv: int,
                 modulation_order: int = 1, n_cb: int | None = None,
                 filler: int = 0, buffer_size: int | None = None) -> list[int]:
    """Undo bit interleaving and place E LLRs into the circular buffer.

    Repeated buffer positions are added (useful for circular-buffer wrap).
    The returned list has ``n_cb`` entries; filler and punctured positions are
    represented by neutral zero LLRs.  ``filler`` counts the final systematic
    positions and is forced to a strong zero-bit value by ``decode``.
    """
    if bg not in (1, 2) or z not in tables.LIFTING_INDEX:
        raise ValueError("unsupported base graph or lifting size")
    if rv not in range(4) or modulation_order <= 0:
        raise ValueError("invalid RV or modulation order")
    if len(llrs) % modulation_order:
        raise ValueError("E must be a multiple of the modulation order")
    full = tables.BASE_GRAPHS[bg]["n_short"] * z
    n_cb = full if n_cb is None else n_cb
    if not 0 < n_cb <= full:
        raise ValueError("n_cb must be in (0, Ncb_full]")
    buffer_size = n_cb if buffer_size is None else buffer_size
    rows = len(llrs) // modulation_order
    selected = [0] * len(llrs)
    for row in range(modulation_order):
        for column in range(rows):
            selected[row * rows + column] = int(llrs[column * modulation_order + row])
    result = [0] * n_cb
    position = _k0(bg, z, buffer_size, rv)
    # Filler locations are NULL in the encoder's circular buffer and are
    # skipped exactly like rate_match skips them.
    filler_start = (nr.SYSTEMATIC_COLUMNS[bg] - 2) * z - filler
    used = 0
    offset = 0
    while used < len(selected):
        if offset >= buffer_size * (len(selected) + buffer_size):
            raise ValueError("circular buffer contains no usable positions")
        index = (position + offset) % buffer_size
        offset += 1
        if filler and filler_start <= index < filler_start + filler:
            continue
        result[index] = _sat(result[index] + selected[used])
        used += 1
    for index in range(filler_start, filler_start + filler):
        result[index] = LLR_MAX
    return result


def _edges(bg: int, z: int) -> list[list[list[tuple[int, int]]]]:
    graph = tables.BASE_GRAPHS[bg]
    shifts = nr._shifts(bg, z)
    rows: list[list[list[tuple[int, int]]]] = [[[] for _ in range(z)] for _ in range(graph["m"])]
    for (row, column), shift in shifts.items():
        for i in range(z):
            rows[row][i].append((column, (i + shift) % z))
    return rows


@dataclass(frozen=True)
class DecodeResult:
    bits: list[int]
    converged: bool
    iterations: int
    syndrome_weight: int


class HarqCombiner:
    """Saturating combine-in storage for one code block."""

    def __init__(self, size: int, *, minimum: int = LLR_MIN, maximum: int = LLR_MAX):
        if size <= 0 or minimum >= maximum:
            raise ValueError("invalid HARQ storage range")
        self.minimum, self.maximum = minimum, maximum
        self.values = [0] * size

    def combine(self, llrs: Iterable[int]) -> list[int]:
        incoming = list(llrs)
        if len(incoming) != len(self.values):
            raise ValueError("HARQ vector length mismatch")
        self.values = [max(self.minimum, min(self.maximum, a + int(b)))
                       for a, b in zip(self.values, incoming)]
        return self.values.copy()

    def clear(self) -> None:
        self.values = [0] * len(self.values)


def decode(llrs: Sequence[int], *, bg: int, z: int, rv: int = 0,
           modulation_order: int = 1, n_cb: int | None = None,
           n_filler: int = 0, iteration_limit: int = 10,
           early_stop: bool = True, harq: HarqCombiner | None = None) -> DecodeResult:
    """Dematch, optionally combine, and decode one lifted code block.

    Layered normalized min-sum is used, with normalization 3/4 (integer
    floor), zero offset, and signed 8-bit saturation.  A zero iteration limit
    is legal and deterministically returns failure unless the input syndrome
    is already zero.
    """
    if iteration_limit < 0 or n_filler < 0:
        raise ValueError("invalid iteration limit or filler count")
    graph = tables.BASE_GRAPHS[bg]
    n_cb_value = graph["n_short"] * z if n_cb is None else n_cb
    received = rate_dematch(llrs, bg=bg, z=z, rv=rv,
                            modulation_order=modulation_order, n_cb=n_cb_value,
                            filler=n_filler)
    if harq is not None:
        received = harq.combine(received)
    full = [0] * (graph["n_full"] * z)
    full[2 * z:2 * z + n_cb_value] = received
    k = nr.SYSTEMATIC_COLUMNS[bg] * z
    if n_filler > k:
        raise ValueError("filler exceeds systematic region")
    for index in range(k - n_filler, k):
        full[index] = LLR_MAX

    rows = _edges(bg, z)
    variable = full[:]
    checks: dict[tuple[int, int, int], int] = {}
    converged = False
    syndrome_weight = graph["m"] * z
    actual = 0
    for iteration in range(1, iteration_limit + 1):
        for row, checks_in_row in enumerate(rows):
            for i, edge_list in enumerate(checks_in_row):
                incoming = []
                for column, variable_index in edge_list:
                    global_variable = column * z + variable_index
                    key = (row, i, global_variable)
                    incoming.append((variable[global_variable] - checks.get(key, 0), key, global_variable))
                magnitudes = [abs(value) for value, _, _ in incoming]
                signs = sum(value < 0 for value, _, _ in incoming) & 1
                ordered = sorted(magnitudes)
                smallest, second = ordered[0], ordered[1] if len(ordered) > 1 else ordered[0]
                for index, (value, key, variable_index) in enumerate(incoming):
                    magnitude = second if magnitudes[index] == smallest else smallest
                    message = (magnitude * 3) // 4
                    sign = signs ^ (value < 0)
                    new = _sat(-message if sign else message)
                    variable[variable_index] = _sat(variable[variable_index] + new - checks.get(key, 0))
                    checks[key] = new
        hard = [0 if value >= 0 else 1 for value in variable]
        syndrome = nr.syndrome(hard, bg, z)
        syndrome_weight = sum(syndrome)
        actual = iteration
        if early_stop and syndrome_weight == 0:
            converged = True
            break
    if not converged and syndrome_weight == 0:
        converged = True
    bits = [0 if value >= 0 else 1 for value in variable[:k]]
    if n_filler:
        bits = bits[:k - n_filler]
    return DecodeResult(bits, converged, actual, syndrome_weight)
