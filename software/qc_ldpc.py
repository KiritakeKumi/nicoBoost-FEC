# SPDX-License-Identifier: GPL-3.0-only
"""Small QC-LDPC reference used until the real 38.212 tables are added.

Prototype code parameters: BG=1, Z=8, Kb=2, N=4.  The parity portion is an
identity matrix, so encoding is systematic and easy to compare against RTL.
The matrix is intentionally not a 3GPP NR base graph.
"""
from __future__ import annotations

SUPPORTED_BG = 1
SUPPORTED_Z = 8
K = 2 * SUPPORTED_Z
N = 4 * SUPPORTED_Z


def _bits(data: bytes, count: int) -> list[int]:
    return [(data[i // 8] >> (i % 8)) & 1 for i in range(count)]


def _pack(bits: list[int]) -> bytes:
    result = bytearray((len(bits) + 7) // 8)
    for i, bit in enumerate(bits):
        result[i // 8] |= (bit & 1) << (i % 8)
    return bytes(result)


def _rotate_left(values: list[int], shift: int) -> list[int]:
    shift %= len(values)
    return values[shift:] + values[:shift]


def encode_bits(message: bytes, *, bg: int = 1, z: int = 8) -> bytes:
    if bg != SUPPORTED_BG or z != SUPPORTED_Z:
        raise ValueError("prototype supports only BG=1, Z=8")
    if len(message) != (K + 7) // 8:
        raise ValueError("prototype message must contain exactly 16 bits")
    data = _bits(message, K)
    d0, d1 = data[:z], data[z:]
    # H = [ A | I ], with A = [[I, P1], [P1, P2]].
    p0 = [a ^ b for a, b in zip(d0, _rotate_left(d1, 1))]
    p1 = [a ^ b for a, b in zip(_rotate_left(d0, 1), _rotate_left(d1, 2))]
    return _pack(d0 + d1 + p0 + p1)


def encode(operation: Operation) -> bytes:
    return encode_bits(operation.payload, bg=operation.bg, z=operation.z)


def syndrome(codeword: bytes) -> list[int]:
    bits = _bits(codeword, N)
    d0, d1, p0, p1 = (bits[i * SUPPORTED_Z:(i + 1) * SUPPORTED_Z] for i in range(4))
    return [
        *(a ^ b ^ c for a, b, c in zip(d0, _rotate_left(d1, 1), p0)),
        *(a ^ b ^ c for a, b, c in zip(_rotate_left(d0, 1), _rotate_left(d1, 2), p1)),
    ]
