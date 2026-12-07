# SPDX-License-Identifier: GPL-3.0-only
"""Generate ``software/nr_ldpc_tables.py`` from the OCUDU source tree.

The 38.212 base graph tables are large enough that hand-copying them would be
its own defect source, so they are extracted mechanically from the OCUDU
lookup tables and the result is checked in with the provenance of the file it
came from.  Re-run this after updating the OCUDU checkout.

Usage (from ``software/tools``):

    python extract_ldpc_tables.py [--ocudu <path>] [--out <path>]
"""
from __future__ import annotations

import argparse
import datetime
import hashlib
import re
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[2]
DEFAULT_OCUDU = WORKSPACE.parent / "ocudu-dev"
DEFAULT_OUT = WORKSPACE / "software" / "nr_ldpc_tables.py"
LUTS = Path("lib/phy/upper/channel_coding/ldpc/ldpc_luts_impl.cpp")
GRAPH = Path("lib/phy/upper/channel_coding/ldpc/ldpc_graph_impl.h")

NO_EDGE = 0xFFFF
VOID_LIFTSIZE = 255


def strip_comments(text: str) -> str:
    return re.sub(r"//[^\n]*", "", text)


def array_body(text: str, name: str) -> str:
    """Return the brace-balanced initializer of the named array."""
    match = re.search(rf"\b{re.escape(name)}\b\s*=\s*", text)
    if match is None:
        raise ValueError(f"{name} not found")
    start = text.index("{", match.end())
    depth = 0
    for position in range(start, len(text)):
        if text[position] == "{":
            depth += 1
        elif text[position] == "}":
            depth -= 1
            if depth == 0:
                return text[start : position + 1]
    raise ValueError(f"{name} initializer is not brace-balanced")


def tokens(body: str, symbols: dict[str, int]) -> list[int]:
    values = []
    for token in re.findall(r"[A-Za-z_][A-Za-z_0-9]*|\d+", body):
        if token in symbols:
            values.append(symbols[token])
        elif token.isdigit():
            values.append(int(token))
        else:
            raise ValueError(f"unexpected token {token!r}")
    return values


def constant(text: str, name: str) -> int:
    match = re.search(rf"constexpr\s+unsigned\s+{re.escape(name)}\s*=\s*(\d+)\s*;", text)
    if match is None:
        raise ValueError(f"constant {name} not found")
    return int(match.group(1))


def max_constant(text: str, name: str, known: dict) -> int:
    """Resolve a ``constexpr unsigned X = std::max(A, B);`` definition."""
    match = re.search(rf"constexpr\s+unsigned\s+{re.escape(name)}\s*=\s*"
                      r"std::max\(\s*(\w+)\s*,\s*(\w+)\s*\)\s*;", text)
    if match is None:
        raise ValueError(f"constant {name} is not the expected std::max form")
    return max(known[match.group(1)], known[match.group(2)])


def extract(ocudu: Path) -> dict:
    luts = strip_comments((ocudu / LUTS).read_text(encoding="utf-8"))
    graph = strip_comments((ocudu / GRAPH).read_text(encoding="utf-8"))

    dims = {name: constant(graph, name) for name in
            ("BG1_M", "BG1_N_FULL", "BG1_N_SHORT", "BG2_M", "BG2_N_FULL", "BG2_N_SHORT",
             "MAX_LIFTING_SIZE", "MAX_BG_CHECK_EDGES")}
    dims["MAX_BG_M"] = max_constant(graph, "MAX_BG_M", dims)
    dims["MAX_BG_N_FULL"] = max_constant(graph, "MAX_BG_N_FULL", dims)
    rows, cols = dims["MAX_BG_M"], dims["MAX_BG_N_FULL"]

    ls_values = tokens(array_body(luts, "LSindex"), {"VOID_LIFTSIZE": VOID_LIFTSIZE})
    expected = 2 * (dims["MAX_LIFTING_SIZE"] + 1)
    if len(ls_values) != expected:
        raise ValueError(f"LSindex has {len(ls_values)} values, expected {expected}")
    lifting_index = {size: ls_values[2 * size] for size in range(dims["MAX_LIFTING_SIZE"] + 1)
                     if ls_values[2 * size] != VOID_LIFTSIZE}
    nof_indices = len(set(lifting_index.values()))

    result = {"dims": dims, "lifting_index": lifting_index, "graphs": {}}
    for bg in (1, 2):
        values = tokens(array_body(luts, f"BG{bg}_matrices"), {"NO_EDGE": NO_EDGE})
        bg_m, bg_n = dims[f"BG{bg}_M"], dims[f"BG{bg}_N_FULL"]
        # BG_matrix_t is always MAX_BG_M x MAX_BG_N_FULL, but a base graph
        # smaller than that is written with only its own rows and columns and
        # relies on C++ zero-initialisation for the rest.  Accept either
        # layout, and refuse anything else rather than silently reshaping.
        per_set = len(values) // nof_indices
        if len(values) % nof_indices != 0 or per_set not in (rows * cols, bg_m * bg_n):
            raise ValueError(f"BG{bg}_matrices has {len(values)} values")
        stored_rows, stored_cols = (rows, cols) if per_set == rows * cols else (bg_m, bg_n)

        positions, shifts = None, {}
        for ls_index in range(nof_indices):
            base = ls_index * per_set
            found, values_here = [], []
            for m in range(stored_rows):
                for n in range(stored_cols):
                    value = values[base + m * stored_cols + n]
                    if value == NO_EDGE:
                        continue
                    if m >= bg_m or n >= bg_n:
                        raise ValueError(f"BG{bg} edge ({m},{n}) outside {bg_m}x{bg_n}")
                    found.append((m, n))
                    values_here.append(value)
            # All eight lifting sets share one edge pattern; only the shift
            # values differ.  Storing the pattern once keeps the table small,
            # so a mismatch here must fail loudly rather than be worked around.
            if positions is None:
                positions = found
            elif found != positions:
                raise ValueError(f"BG{bg} edge pattern differs at lifting index {ls_index}")
            shifts[ls_index] = values_here
        result["graphs"][bg] = {"positions": positions, "shifts": shifts,
                                "m": bg_m, "n_full": bg_n, "n_short": dims[f"BG{bg}_N_SHORT"]}

        adjacency = tokens(array_body(luts, f"BG{bg}_adjacency_matrix"), {"NO_EDGE": NO_EDGE})
        # Rows are padded with NO_EDGE only up to the widest check node of that
        # base graph, so the row width is per-graph and has to be derived.
        if len(adjacency) % bg_m != 0:
            raise ValueError(f"BG{bg}_adjacency_matrix has {len(adjacency)} values")
        edges_per_check = len(adjacency) // bg_m
        if not 0 < edges_per_check <= dims["MAX_BG_CHECK_EDGES"]:
            raise ValueError(f"BG{bg}_adjacency_matrix row width {edges_per_check} is implausible")
        by_check = []
        for m in range(bg_m):
            row = adjacency[m * edges_per_check:(m + 1) * edges_per_check]
            by_check.append([value for value in row if value != NO_EDGE])
        # The adjacency matrix is redundant with the edge pattern; cross-check
        # the two rather than emitting both.
        from_positions = [sorted(n for m2, n in positions if m2 == m) for m in range(bg_m)]
        if [sorted(row) for row in by_check] != from_positions:
            raise ValueError(f"BG{bg} adjacency matrix disagrees with the shift table")
    return result


def render(data: dict, sources: list[tuple[str, str]]) -> str:
    lines = [
        '"""3GPP TS 38.212 LDPC base graph tables.',
        "",
        "Generated by software/tools/extract_ldpc_tables.py -- do not edit by hand.",
        "",
        "Source of the values:",
    ]
    lines += [f"  {path}  sha256={digest}" for path, digest in sources]
    lines += [
        f"Extracted on {datetime.date.today().isoformat()}.",
        "",
        "Entry (m, n) of a base graph holds the raw table value V; the shift used",
        "by the lifted graph is V % Z.  The eight lifting sets share one edge",
        "pattern, so the positions are stored once and the sets only carry shifts.",
        '"""',
        "",
    ]

    dims = data["dims"]
    lines.append(f"MAX_LIFTING_SIZE = {dims['MAX_LIFTING_SIZE']}")
    lines.append("")
    lines.append("# Lifting size -> lifting set index (i_LS), TS 38.212 Table 5.3.2-1.")
    lines.append("LIFTING_INDEX = {")
    items = sorted(data["lifting_index"].items())
    for start in range(0, len(items), 8):
        chunk = ", ".join(f"{size}: {index}" for size, index in items[start:start + 8])
        lines.append(f"    {chunk},")
    lines.append("}")
    lines.append("")
    lines.append("LIFTING_SIZES = tuple(sorted(LIFTING_INDEX))")
    lines.append("")

    for bg, graph in sorted(data["graphs"].items()):
        lines.append(f"# BG{bg}: {graph['m']} check nodes, {graph['n_full']} variable nodes "
                     f"({graph['n_short']} after shortening), {len(graph['positions'])} edges.")
        lines.append(f"BG{bg}_M = {graph['m']}")
        lines.append(f"BG{bg}_N_FULL = {graph['n_full']}")
        lines.append(f"BG{bg}_N_SHORT = {graph['n_short']}")
        lines.append(f"BG{bg}_POSITIONS = (")
        positions = graph["positions"]
        for start in range(0, len(positions), 8):
            chunk = ", ".join(f"({m}, {n})" for m, n in positions[start:start + 8])
            lines.append(f"    {chunk},")
        lines.append(")")
        lines.append(f"BG{bg}_SHIFTS = {{")
        for ls_index, values in sorted(graph["shifts"].items()):
            lines.append(f"    {ls_index}: (")
            for start in range(0, len(values), 16):
                lines.append("        " + ", ".join(str(value) for value in values[start:start + 16]) + ",")
            lines.append("    ),")
        lines.append("}")
        lines.append("")

    lines.append("BASE_GRAPHS = {")
    lines.append("    1: {'m': BG1_M, 'n_full': BG1_N_FULL, 'n_short': BG1_N_SHORT,")
    lines.append("        'positions': BG1_POSITIONS, 'shifts': BG1_SHIFTS},")
    lines.append("    2: {'m': BG2_M, 'n_full': BG2_N_FULL, 'n_short': BG2_N_SHORT,")
    lines.append("        'positions': BG2_POSITIONS, 'shifts': BG2_SHIFTS},")
    lines.append("}")
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ocudu", type=Path, default=DEFAULT_OCUDU)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    ocudu = args.ocudu.resolve()
    data = extract(ocudu)
    sources = [(str(path.as_posix()),
                hashlib.sha256((ocudu / path).read_bytes()).hexdigest())
               for path in (LUTS, GRAPH)]
    args.out.write_text(render(data, sources), encoding="utf-8")

    edges = {bg: len(graph["positions"]) for bg, graph in data["graphs"].items()}
    print(f"wrote {args.out} "
          f"lifting_sizes={len(data['lifting_index'])} "
          f"bg1_edges={edges[1]} bg2_edges={edges[2]}")


if __name__ == "__main__":
    main()
