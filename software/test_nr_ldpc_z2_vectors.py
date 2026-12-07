# SPDX-License-Identifier: GPL-3.0-only
"""Regression for the checked-in Z=2 encoder vectors."""
from pathlib import Path

try:
    from . import nr_ldpc
except ImportError:
    import nr_ldpc


def test_z2_vectors_match_golden():
    path = Path(__file__).with_name("nr_ldpc_z2_vectors.txt")
    rows = [line.split() for line in path.read_text().splitlines() if line and not line.startswith("#")]
    assert sum(row[0] == "1" for row in rows) >= 20
    assert sum(row[0] == "2" for row in rows) >= 20
    for bg, input_hex, output_hex in rows:
        bg = int(bg)
        width = 44 if bg == 1 else 20
        value = int(input_hex, 16)
        bits = [(value >> (width - 1 - i)) & 1 for i in range(width)]
        expected = nr_ldpc.puncture_systematic(
            nr_ldpc.encode_code_block(bits, bg, 2), 2
        )
        got = int(output_hex, 16)
        assert got == int("".join(map(str, expected)), 2)
