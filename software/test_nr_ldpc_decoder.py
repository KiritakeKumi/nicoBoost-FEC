# SPDX-License-Identifier: GPL-3.0-only
import random
import unittest

try:
    from . import nr_ldpc as nr
    from .nr_ldpc_decoder import HarqCombiner, decode, rate_dematch
except ImportError:
    import nr_ldpc as nr
    from nr_ldpc_decoder import HarqCombiner, decode, rate_dematch


class TestDecoder(unittest.TestCase):
    def test_bg1_bg2_noiseless_round_trip(self):
        for bg, z in ((1, 8), (2, 8)):
            random.seed(bg)
            block = [(index * 3 + bg) & 1
                     for index in range(nr.SYSTEMATIC_COLUMNS[bg] * z)]
            codeword = nr.encode_code_block(block, bg, z)
            punctured = nr.puncture_systematic(codeword, z)
            transmitted = nr.rate_match(punctured, sum(bit is not None for bit in punctured), 0, bg, z, 1)
            result = decode([127 if bit == 0 else -127 for bit in transmitted],
                            bg=bg, z=z, iteration_limit=8)
            self.assertTrue(result.converged, (bg, result))
            self.assertEqual(result.bits, block)

    def test_dematch_inverts_interleaving_and_wraps(self):
        source = list(range(24))
        # qm=2: interleave a known selection, then verify the inverse order.
        interleaved = [source[row * 12 + col] for col in range(12) for row in range(2)]
        self.assertEqual(rate_dematch(interleaved, bg=2, z=8, rv=0,
                                      modulation_order=2, n_cb=24), source)

    def test_harq_combine_saturates(self):
        harq = HarqCombiner(3)
        self.assertEqual(harq.combine([100, -100, 1]), [100, -100, 1])
        self.assertEqual(harq.combine([100, -100, 1]), [127, -127, 2])

    def test_iteration_limit_reports_failure(self):
        result = decode([-127] * (52 * 8 - 16), bg=2, z=8, iteration_limit=1)
        self.assertFalse(result.converged)
        self.assertEqual(result.iterations, 1)


if __name__ == "__main__":
    unittest.main()
