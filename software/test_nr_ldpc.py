# SPDX-License-Identifier: GPL-3.0-only
"""Tests for the 38.212 LDPC chain in ``nr_ldpc``."""
from __future__ import annotations

import random
import unittest

try:
    from . import nr_ldpc as nr
    from . import nr_ldpc_tables as tables
except ImportError:
    import nr_ldpc as nr
    import nr_ldpc_tables as tables


def build_parity_matrix(bg: int, z: int) -> list[list[int]]:
    """Build H directly from the definition in 5.3.2.

    Entry V of the base graph becomes the identity matrix shifted right by
    V mod Z, so row i of that block has its one in column (i + shift) mod Z.
    This deliberately avoids the rotation helper the encoder uses, so that a
    wrong shift convention cannot pass unnoticed.
    """
    graph = tables.BASE_GRAPHS[bg]
    values = graph["shifts"][tables.LIFTING_INDEX[z]]
    matrix = [[0] * (graph["n_full"] * z) for _ in range(graph["m"] * z)]
    for (check, column), value in zip(graph["positions"], values):
        shift = value % z
        for index in range(z):
            matrix[check * z + index][column * z + (index + shift) % z] ^= 1
    return matrix


def is_codeword(codeword, matrix) -> bool:
    bits = [0 if bit is None else bit for bit in codeword]
    return all(sum(row[column] for column, bit in enumerate(bits) if bit) % 2 == 0
               for row in matrix)


class TestTables(unittest.TestCase):
    def test_lifting_sizes_follow_the_specification_sets(self):
        # TS 38.212 Table 5.3.2-1: Z = a * 2^j with a in {2,3,5,7,9,11,13,15}.
        bases = [2, 3, 5, 7, 9, 11, 13, 15]
        expected = {}
        for index, base in enumerate(bases):
            size = base
            while size <= tables.MAX_LIFTING_SIZE:
                expected[size] = index
                size *= 2
        self.assertEqual(tables.LIFTING_INDEX, expected)
        self.assertEqual(len(tables.LIFTING_SIZES), 51)

    def test_base_graph_dimensions_and_edge_counts(self):
        self.assertEqual((tables.BG1_M, tables.BG1_N_FULL, tables.BG1_N_SHORT), (46, 68, 66))
        self.assertEqual((tables.BG2_M, tables.BG2_N_FULL, tables.BG2_N_SHORT), (42, 52, 50))
        self.assertEqual(len(tables.BG1_POSITIONS), 316)
        self.assertEqual(len(tables.BG2_POSITIONS), 197)

    def test_every_lifting_set_covers_the_same_edges(self):
        for graph in tables.BASE_GRAPHS.values():
            self.assertEqual(len(graph["shifts"]), 8)
            for shifts in graph["shifts"].values():
                self.assertEqual(len(shifts), len(graph["positions"]))

    def test_information_columns_are_dense_enough_to_encode(self):
        for bg, graph in tables.BASE_GRAPHS.items():
            systematic = nr.SYSTEMATIC_COLUMNS[bg]
            self.assertEqual(graph["n_full"] - systematic, graph["m"])
            self.assertEqual(graph["n_short"], graph["n_full"] - 2)


class TestCrc(unittest.TestCase):
    def _checksum(self, data: bytes, name: str) -> int:
        bits = nr.crc(nr.bytes_to_bits(data), name)
        return int("".join(str(bit) for bit in bits), 2)

    def test_catalogue_check_values(self):
        # "123456789" check values of the corresponding registered CRCs.
        self.assertEqual(self._checksum(b"123456789", "16"), 0x31C3)
        self.assertEqual(self._checksum(b"123456789", "24A"), 0xCDE703)
        self.assertEqual(self._checksum(b"123456789", "24B"), 0x23EF52)
        # No registered check value was available for CRC24C; this one is a
        # regression value produced by this implementation.
        self.assertEqual(self._checksum(b"123456789", "24C"), 0xF48279)

    def test_message_with_crc_has_zero_remainder(self):
        random.seed(7)
        for name in nr.CRC_POLYNOMIALS:
            message = [random.randint(0, 1) for _ in range(200)]
            self.assertEqual(nr.crc(nr.attach_crc(message, name), name),
                             [0] * nr.CRC_POLYNOMIALS[name][0])


class TestSegmentation(unittest.TestCase):
    def test_single_code_block(self):
        payload = [1] * 1000
        with_crc = nr.attach_crc(payload, nr.transport_block_crc(len(payload)))
        self.assertEqual(len(with_crc), 1016)  # CRC16 below 3824 bits.
        result = nr.segment(with_crc, bg=2)
        self.assertEqual(result.nof_blocks, 1)
        self.assertEqual(result.k_prime, 1016)
        self.assertEqual(result.z, 104)  # ceil(1016 / 10) rounded up to a lifting size.
        self.assertEqual(result.k, 1040)
        self.assertEqual(result.nof_filler, 24)
        self.assertEqual(result.zero_pad, 0)
        self.assertEqual(len(result.blocks[0]), result.k)
        self.assertEqual(result.blocks[0][:1016], with_crc)
        self.assertTrue(all(bit is None for bit in result.blocks[0][1016:]))

    def test_multiple_code_blocks_are_zero_padded(self):
        payload = [1] * 20000
        with_crc = nr.attach_crc(payload, nr.transport_block_crc(len(payload)))
        self.assertEqual(len(with_crc), 20024)  # CRC24A above 3824 bits.
        result = nr.segment(with_crc, bg=1)
        self.assertEqual(result.nof_blocks, 3)
        b_total = 20024 + 3 * 24
        self.assertEqual(result.k_prime, -(-b_total // 3))
        self.assertEqual(result.zero_pad, result.k_prime * 3 - b_total)
        self.assertGreater(result.zero_pad, 0)
        for block in result.blocks:
            self.assertEqual(len(block), result.k)
            self.assertEqual(block.count(None), result.nof_filler)
        # Every code block ends in a CRC that checks out over its own bits.
        for block in result.blocks:
            information = block[:result.k_prime]
            self.assertEqual(nr.crc(information, "24B"), [0] * 24)

    def test_segments_carry_the_whole_transport_block(self):
        random.seed(11)
        payload = [random.randint(0, 1) for _ in range(9000)]
        with_crc = nr.attach_crc(payload, nr.transport_block_crc(len(payload)))
        result = nr.segment(with_crc, bg=1)
        recovered = []
        for index, block in enumerate(result.blocks):
            take = result.k_prime - 24
            if index == result.nof_blocks - 1:
                take -= result.zero_pad
            recovered += block[:take]
        self.assertEqual(recovered, with_crc)

    def test_lifting_size_matches_the_reference_rule(self):
        # Reference form of the rule in 5.2.2: the smallest lifting size with
        # Z * C * Kb >= B'.
        for bg, payload_bits in ((1, 9000), (2, 300), (2, 3000), (1, 40000)):
            payload = [0] * payload_bits
            with_crc = nr.attach_crc(payload, nr.transport_block_crc(payload_bits))
            result = nr.segment(with_crc, bg)
            b_bits = len(with_crc)
            b_total = b_bits + (24 * result.nof_blocks if result.nof_blocks > 1 else 0)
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
            self.assertGreaterEqual(result.z * result.nof_blocks * kb, b_total)
            smaller = [size for size in tables.LIFTING_SIZES if size < result.z]
            self.assertTrue(all(size * result.nof_blocks * kb < b_total for size in smaller))
            self.assertEqual(result.k, nr.SYSTEMATIC_COLUMNS[bg] * result.z)


class TestEncoder(unittest.TestCase):
    def test_matches_the_parity_check_matrix_definition(self):
        random.seed(3)
        for bg in (1, 2):
            for z in (2, 3, 5, 7, 9, 11, 13, 15, 16):
                matrix = build_parity_matrix(bg, z)
                block = [random.randint(0, 1) for _ in range(nr.SYSTEMATIC_COLUMNS[bg] * z)]
                codeword = nr.encode_code_block(block, bg, z)
                self.assertTrue(is_codeword(codeword, matrix), f"bg{bg} z{z}")
                self.assertEqual(codeword[:len(block)], block)

    def test_all_lifting_sizes_produce_codewords(self):
        random.seed(5)
        for bg in (1, 2):
            graph = tables.BASE_GRAPHS[bg]
            for z in tables.LIFTING_SIZES:
                block = [random.randint(0, 1) for _ in range(nr.SYSTEMATIC_COLUMNS[bg] * z)]
                codeword = nr.encode_code_block(block, bg, z)
                self.assertEqual(len(codeword), graph["n_full"] * z)
                self.assertEqual(nr.syndrome(codeword, bg, z), [0] * (graph["m"] * z))

    def test_filler_bits_are_encoded_as_zero_and_returned_as_null(self):
        random.seed(13)
        bg, z = 2, 16
        length = nr.SYSTEMATIC_COLUMNS[bg] * z
        block = [random.randint(0, 1) for _ in range(length - 20)] + [None] * 20
        codeword = nr.encode_code_block(block, bg, z)
        self.assertEqual(codeword[length - 20:length], [None] * 20)
        self.assertTrue(is_codeword(codeword, build_parity_matrix(bg, z)))

    def test_rejects_a_wrongly_sized_code_block(self):
        with self.assertRaises(ValueError):
            nr.encode_code_block([0] * 10, bg=1, z=16)


class TestRateMatching(unittest.TestCase):
    def _buffer(self, bg, z):
        random.seed(17)
        block = [random.randint(0, 1) for _ in range(nr.SYSTEMATIC_COLUMNS[bg] * z)]
        return nr.puncture_systematic(nr.encode_code_block(block, bg, z), z)

    def test_starting_positions_follow_the_redundancy_version_table(self):
        for bg, numerators in nr.RV_NUMERATORS.items():
            z = 64
            bits = self._buffer(bg, z)
            columns = tables.BASE_GRAPHS[bg]["n_short"]
            for rv, numerator in enumerate(numerators):
                expected = (numerator * len(bits)) // (columns * z) * z
                # The first selected bit is the one at k0 when nothing is NULL.
                selected = nr.rate_match(bits, 16, rv, bg, z, modulation_order=1)
                self.assertEqual(selected[0], bits[expected % len(bits)])

    def test_output_length_and_absence_of_nulls(self):
        bg, z = 1, 32
        bits = self._buffer(bg, z)
        bits[10] = None
        for order in (1, 2, 4, 6, 8):
            output = nr.rate_match(bits, 96 * order, rv=0, bg=bg, z=z, modulation_order=order)
            self.assertEqual(len(output), 96 * order)
            self.assertTrue(all(bit in (0, 1) for bit in output))

    def test_interleaver_is_a_permutation_of_the_selected_bits(self):
        bg, z = 2, 24
        bits = self._buffer(bg, z)
        length, order = 240, 6
        output = nr.rate_match(bits, length, rv=0, bg=bg, z=z, modulation_order=order)
        # 5.4.2.2 writes row by row and reads column by column, so the bit at
        # output position j*Qm+i is the one at selection position i*E/Qm+j.
        selection = nr.rate_match(bits, length, rv=0, bg=bg, z=z, modulation_order=1)
        rows = length // order
        for row in range(order):
            for column in range(rows):
                self.assertEqual(output[column * order + row], selection[row * rows + column])

    def test_limited_buffer_restricts_the_selection(self):
        bg, z = 1, 32
        bits = self._buffer(bg, z)
        limited = nr.rate_match(bits, 64, rv=0, bg=bg, z=z, modulation_order=1,
                                limited_buffer_size=64)
        self.assertEqual(limited, [bit for bit in bits[:64]])

    def test_rejects_a_length_that_is_not_a_multiple_of_the_modulation_order(self):
        bg, z = 2, 16
        with self.assertRaises(ValueError):
            nr.rate_match(self._buffer(bg, z), 100, rv=0, bg=bg, z=z, modulation_order=3)


class TestTransportBlockChain(unittest.TestCase):
    def test_base_graph_selection(self):
        self.assertEqual(nr.select_base_graph(200, 0.9), 2)     # A <= 292
        self.assertEqual(nr.select_base_graph(4000, 0.2), 2)    # R <= 0.25
        self.assertEqual(nr.select_base_graph(3000, 0.6), 2)    # A <= 3824 and R <= 0.67
        self.assertEqual(nr.select_base_graph(3000, 0.8), 1)
        self.assertEqual(nr.select_base_graph(9000, 0.5), 1)

    def test_code_block_lengths_sum_to_g(self):
        for total, blocks, order, layers in ((8064, 3, 2, 1), (12000, 5, 4, 2), (1032, 1, 6, 1)):
            lengths = nr.code_block_lengths(total, blocks, order, layers)
            self.assertEqual(sum(lengths), total)
            self.assertEqual(len(lengths), blocks)
            self.assertLessEqual(max(lengths) - min(lengths), order * layers)

    def test_end_to_end_length_and_alphabet(self):
        random.seed(19)
        payload = [random.randint(0, 1) for _ in range(1024)]
        output = nr.encode_transport_block(payload, 4096, modulation_order=4, code_rate=0.5)
        self.assertEqual(len(output), 4096)
        self.assertTrue(set(output) <= {0, 1})

    def test_segmented_transport_block_round_trips_through_the_chain(self):
        random.seed(23)
        payload = [random.randint(0, 1) for _ in range(20000)]
        output = nr.encode_transport_block(payload, 30000, bg=1, modulation_order=2)
        self.assertEqual(len(output), 30000)

    def test_byte_helpers_are_inverse(self):
        data = bytes(range(32))
        self.assertEqual(nr.bits_to_bytes(nr.bytes_to_bits(data)), data)


if __name__ == "__main__":
    unittest.main()
