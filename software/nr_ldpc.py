# SPDX-License-Identifier: GPL-3.0-only
"""3GPP TS 38.212 LDPC coding chain: CRC, segmentation, encoding, rate matching.

This is the bit-exact golden model the RTL and the PMD are compared against.
It replaces the earlier BG=1/Z=8 prototype matrix in ``qc_ldpc.py``, which
stays only as the twin of the prototype RTL encoder.

Bit sequences are lists of ``0``/``1``.  Filler and punctured positions carry
``None`` (the specification's <NULL>), because rate matching has to skip them
rather than transmit a zero.

Section numbers in the comments refer to TS 38.212.
"""
from __future__ import annotations

from typing import Iterable, Sequence

try:
    from . import nr_ldpc_tables as tables
except ImportError:  # allow running the tests from inside software/
    import nr_ldpc_tables as tables

# Generator polynomials of 5.1, without the leading D^L term.
CRC_POLYNOMIALS = {
    "24A": (24, 0x864CFB),
    "24B": (24, 0x800063),
    "24C": (24, 0xB2B117),
    "16": (16, 0x1021),
    "11": (11, 0x621),
    "6": (6, 0x21),
}

# Maximum code block size of 5.2.2.
MAX_CB_SIZE = {1: 8448, 2: 3840}
# Number of systematic base graph columns; K = SYSTEMATIC_COLUMNS[bg] * Z.
SYSTEMATIC_COLUMNS = {1: 22, 2: 10}
# Numerators of the redundancy version starting positions, Table 5.4.2.1-2.
RV_NUMERATORS = {1: (0, 17, 33, 56), 2: (0, 13, 25, 43)}


def crc(bits: Sequence[int], name: str) -> list[int]:
    """Compute the parity bits of 5.1 for the given bit sequence."""
    length, polynomial = CRC_POLYNOMIALS[name]
    register = 0
    top = 1 << length
    mask = top - 1
    for bit in list(bits) + [0] * length:
        register <<= 1
        if bit:
            register |= 1
        if register & top:
            register = (register ^ (top | polynomial)) & mask
    return [(register >> (length - 1 - i)) & 1 for i in range(length)]


def attach_crc(bits: Sequence[int], name: str) -> list[int]:
    return list(bits) + crc(bits, name)


def select_base_graph(payload_bits: int, code_rate: float) -> int:
    """Base graph selection of 7.2.2 (identical to 6.2.2 for UL-SCH)."""
    if payload_bits <= 292:
        return 2
    if code_rate <= 0.25:
        return 2
    if payload_bits <= 3824 and code_rate <= 0.67:
        return 2
    return 1


def _min_lifting_size(minimum: int) -> int:
    for size in tables.LIFTING_SIZES:
        if size >= minimum:
            return size
    raise ValueError(f"no lifting size covers {minimum}")


def select_lifting_size(k_prime: int, bg: int, b_bits: int) -> int:
    """Lifting size selection of 5.2.2."""
    if bg == 1:
        kb = 22
    elif b_bits > 640:
        kb = 10
    elif b_bits > 560:
        kb = 9
    elif b_bits > 192:
        kb = 8
    else:
        kb = 6
    return _min_lifting_size(-(-k_prime // kb))


class Segmentation:
    """Result of the code block segmentation of 5.2.2."""

    def __init__(self, blocks: list[list[int | None]], bg: int, z: int, k: int,
                 k_prime: int, nof_filler: int, zero_pad: int):
        self.blocks = blocks
        self.bg = bg
        self.z = z
        self.k = k
        self.k_prime = k_prime
        self.nof_filler = nof_filler
        self.zero_pad = zero_pad

    @property
    def nof_blocks(self) -> int:
        return len(self.blocks)


def transport_block_crc(payload_bits: int) -> str:
    """Transport block CRC selection of 7.2.1: CRC16 up to 3824 bits."""
    return "16" if payload_bits <= 3824 else "24A"


def nof_code_blocks(b_bits: int, bg: int) -> int:
    """Number of code blocks of 5.2.2, from the CRC-carrying length B."""
    max_size = MAX_CB_SIZE[bg]
    if b_bits <= max_size:
        return 1
    return -(-b_bits // (max_size - 24))


def segment(bits: Sequence[int], bg: int) -> Segmentation:
    """Code block segmentation and code block CRC attachment (5.2.2).

    ``bits`` is the transport block with its CRC already attached, i.e. the
    sequence the specification calls b.
    """
    b = len(bits)
    nof_blocks = nof_code_blocks(b, bg)
    crc_length = 24 if nof_blocks > 1 else 0
    b_total = b + nof_blocks * crc_length

    # B' does not have to divide by C.  The shortfall is zero-padded at the
    # end of the last block's information bits, before its CRC.
    k_prime = -(-b_total // nof_blocks)
    info_bits = k_prime - crc_length
    zero_pad = k_prime * nof_blocks - b_total

    z = select_lifting_size(k_prime, bg, b)
    k = SYSTEMATIC_COLUMNS[bg] * z

    blocks: list[list[int | None]] = []
    consumed = 0
    for index in range(nof_blocks):
        take = info_bits - (zero_pad if index == nof_blocks - 1 else 0)
        payload = list(bits[consumed:consumed + take])
        consumed += take
        if index == nof_blocks - 1:
            payload += [0] * zero_pad
        if crc_length:
            payload = attach_crc(payload, "24B")
        # Positions K' .. K-1 are filler bits, which are <NULL> from here on.
        blocks.append(payload + [None] * (k - k_prime))
    if consumed != b:
        raise ValueError("segmentation did not consume the whole transport block")
    return Segmentation(blocks, bg, z, k, k_prime, k - k_prime, zero_pad)


def _shifts(bg: int, z: int) -> dict[tuple[int, int], int]:
    graph = tables.BASE_GRAPHS[bg]
    lifting_index = tables.LIFTING_INDEX[z]
    values = graph["shifts"][lifting_index]
    return {position: value % z for position, value in zip(graph["positions"], values)}


def _rotate(vector: int, shift: int, z: int) -> int:
    """Apply the circulant P^shift, i.e. result[i] = vector[(i + shift) % Z]."""
    shift %= z
    if shift == 0:
        return vector
    return ((vector >> shift) | (vector << (z - shift))) & ((1 << z) - 1)


def _bits_to_int(bits: Sequence[int | None]) -> int:
    value = 0
    for index, bit in enumerate(bits):
        if bit:
            value |= 1 << index
    return value


def _int_to_bits(value: int, z: int) -> list[int]:
    return [(value >> index) & 1 for index in range(z)]


def encode_code_block(block: Sequence[int | None], bg: int, z: int) -> list[int | None]:
    """Encode one code block (5.3.2) and return the full lifted codeword.

    Filler bits are encoded as zeros, as the specification requires, but are
    returned as <NULL> so that rate matching can skip them.
    """
    graph = tables.BASE_GRAPHS[bg]
    systematic = SYSTEMATIC_COLUMNS[bg]
    if len(block) != systematic * z:
        raise ValueError(f"code block must hold {systematic * z} bits")

    shifts = _shifts(bg, z)
    by_row: dict[int, dict[int, int]] = {}
    for (row, column), shift in shifts.items():
        by_row.setdefault(row, {})[column] = shift

    nodes = [_bits_to_int(block[index * z:(index + 1) * z]) for index in range(systematic)]

    # The four core parity columns are solved first.  Summing the first four
    # rows cancels every core column but one, which leaves a single circulant
    # acting on the first parity block.  Equal shifts in that column cancel in
    # GF(2), so the survivor is found by pairing them off.
    core = systematic
    column_shifts: list[int] = []
    for row in range(4):
        shift = by_row[row].get(core)
        if shift is not None:
            column_shifts.append(shift)
    remaining = []
    for shift in column_shifts:
        if shift in remaining:
            remaining.remove(shift)
        else:
            remaining.append(shift)
    if len(remaining) != 1:
        raise ValueError("the first core parity column is not solvable by row summation")

    accumulator = 0
    for row in range(4):
        for column, shift in by_row[row].items():
            if column < systematic:
                accumulator ^= _rotate(nodes[column], shift, z)
    solved = {0: _rotate(accumulator, -remaining[0], z)}

    def solve(row: int, target: int) -> int:
        value = 0
        for column, shift in by_row[row].items():
            if column == target:
                continue
            if column < systematic:
                value ^= _rotate(nodes[column], shift, z)
            else:
                value ^= _rotate(solved[column - core], shift, z)
        return _rotate(value, -by_row[row][target], z)

    # The other three core blocks follow from the first four rows, each of
    # which introduces one new unknown once the previous ones are known.
    for _ in range(4):
        if len(solved) == 4:
            break
        for row in range(4):
            unknown = [column for column in by_row[row]
                       if column >= core and column - core not in solved]
            if len(unknown) != 1:
                continue
            solved[unknown[0] - core] = solve(row, unknown[0])
    if len(solved) != 4:
        raise ValueError("the core parity blocks are not solvable row by row")

    # Every remaining row carries exactly one extension parity block.
    parity = [solved[index] for index in range(4)]
    for row in range(4, graph["m"]):
        target = core + row
        if target not in by_row[row]:
            raise ValueError(f"row {row} does not touch parity column {target}")
        solved[row] = solve(row, target)
        parity.append(solved[row])

    codeword: list[int | None] = []
    for index in range(systematic):
        codeword += _int_to_bits(nodes[index], z)
    for block_value in parity:
        codeword += _int_to_bits(block_value, z)
    if len(codeword) != graph["n_full"] * z:
        raise ValueError("unexpected codeword length")

    for index, bit in enumerate(block):
        if bit is None:
            codeword[index] = None
    return codeword


def puncture_systematic(codeword: Sequence[int | None], z: int) -> list[int | None]:
    """Drop the first 2Z systematic bits, which are never transmitted (5.3.2)."""
    return list(codeword[2 * z:])


def rate_match(bits: Sequence[int | None], rate_matched_length: int, rv: int, bg: int,
               z: int, modulation_order: int, limited_buffer_size: int | None = None) -> list[int]:
    """Bit selection and bit interleaving of 5.4.2."""
    if rate_matched_length % modulation_order:
        raise ValueError("E must be a multiple of the modulation order")
    full_length = len(bits)
    circular_buffer = full_length if limited_buffer_size is None else min(full_length, limited_buffer_size)
    if circular_buffer <= 0:
        raise ValueError("empty circular buffer")

    numerator = RV_NUMERATORS[bg][rv]
    columns = tables.BASE_GRAPHS[bg]["n_short"]
    k0 = (numerator * circular_buffer) // (columns * z) * z

    selected: list[int] = []
    offset = 0
    while len(selected) < rate_matched_length:
        if offset >= circular_buffer * (rate_matched_length + circular_buffer):
            raise ValueError("circular buffer holds no transmittable bits")
        bit = bits[(k0 + offset) % circular_buffer]
        offset += 1
        if bit is not None:
            selected.append(bit)

    rows = rate_matched_length // modulation_order
    interleaved = [0] * rate_matched_length
    for row in range(modulation_order):
        for column in range(rows):
            interleaved[column * modulation_order + row] = selected[row * rows + column]
    return interleaved


def code_block_lengths(total_bits: int, nof_blocks: int, modulation_order: int,
                       nof_layers: int) -> list[int]:
    """Per code block rate-matched lengths E_r of 5.4.2.1."""
    divisor = nof_layers * modulation_order
    if total_bits % divisor:
        raise ValueError("G must be a multiple of the layer count times the modulation order")
    symbols_per_layer = total_bits // divisor
    nof_short = nof_blocks - (symbols_per_layer % nof_blocks)
    return [divisor * (symbols_per_layer // nof_blocks) if index < nof_short
            else divisor * -(-symbols_per_layer // nof_blocks)
            for index in range(nof_blocks)]


def encode_transport_block(transport_block: Sequence[int], total_bits: int, *,
                           bg: int | None = None, rv: int = 0, modulation_order: int = 2,
                           nof_layers: int = 1, code_rate: float = 0.5,
                           limited_buffer_size: int | None = None) -> list[int]:
    """Run the full downlink chain: TB CRC, segmentation, encoding, rate matching.

    ``total_bits`` is G of 5.4.2.1, the number of coded bits available for the
    whole transport block; it is split over the code blocks by that section.
    """
    if bg is None:
        bg = select_base_graph(len(transport_block), code_rate)
    with_crc = attach_crc(transport_block, transport_block_crc(len(transport_block)))
    segmentation = segment(with_crc, bg)
    lengths = code_block_lengths(total_bits, segmentation.nof_blocks, modulation_order, nof_layers)

    output: list[int] = []
    for block, length in zip(segmentation.blocks, lengths):
        codeword = encode_code_block(block, bg, segmentation.z)
        transmitted = puncture_systematic(codeword, segmentation.z)
        output += rate_match(transmitted, length, rv, bg, segmentation.z,
                             modulation_order, limited_buffer_size)
    return output


def syndrome(codeword: Sequence[int | None], bg: int, z: int) -> list[int]:
    """Compute H * c over GF(2); filler and punctured bits count as zero."""
    graph = tables.BASE_GRAPHS[bg]
    if len(codeword) != graph["n_full"] * z:
        raise ValueError("syndrome needs the full lifted codeword")
    nodes = [_bits_to_int(codeword[index * z:(index + 1) * z]) for index in range(graph["n_full"])]
    result: list[int] = []
    shifts = _shifts(bg, z)
    for row in range(graph["m"]):
        value = 0
        for (check, column), shift in shifts.items():
            if check == row:
                value ^= _rotate(nodes[column], shift, z)
        result += _int_to_bits(value, z)
    return result


def bytes_to_bits(data: bytes, count: int | None = None) -> list[int]:
    """Expand bytes into bits, most significant bit first."""
    bits = [(byte >> (7 - index)) & 1 for byte in data for index in range(8)]
    return bits if count is None else bits[:count]


def bits_to_bytes(bits: Iterable[int]) -> bytes:
    values = list(bits)
    result = bytearray((len(values) + 7) // 8)
    for index, bit in enumerate(values):
        if bit:
            result[index // 8] |= 1 << (7 - index % 8)
    return bytes(result)
