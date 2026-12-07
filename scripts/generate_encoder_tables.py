# SPDX-License-Identifier: GPL-3.0-only
"""Generate the read-only SV table used by the real 38.212 encoder core."""
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "software"))
import nr_ldpc_tables as t

out = root / "rtl" / "nr_ldpc_tables.svh"
lines = ["// Generated from software/nr_ldpc_tables.py; do not edit by hand.",
         "// Source provenance is recorded in that checked-in golden table."]
for bg in (1, 2):
    graph = t.BASE_GRAPHS[bg]
    positions = graph["positions"]
    shifts = graph["shifts"]
    lines += [f"localparam int BG{bg}_M = {graph['m']};",
              f"localparam int BG{bg}_EDGES = {len(positions)};"]
    for name, values in (("ROW", [r for r, _ in positions]),
                         ("COL", [c for _, c in positions])):
        lines.append(f"localparam int BG{bg}_{name} [0:{len(values)-1}] = '{{" +
                     ", ".join(map(str, values)) + "};")
    lines.append(f"localparam int BG{bg}_SHIFT [0:7][0:{len(positions)-1}] = '{{")
    sets = []
    for index in range(8):
        values = shifts[index]
        sets.append("'{" + ", ".join(map(str, values)) + "}")
    lines.append(",\n".join(sets) + "};")
out.write_text("\n".join(lines) + "\n", encoding="ascii")
print(f"generated {out}")
