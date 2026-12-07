# SPDX-License-Identifier: GPL-3.0-only
"""Unit tests for software/bler_sim.py and bit-exact cross-checks against nr_ldpc_decoder.py."""
from __future__ import annotations

import unittest
import numpy as np

try:
    from . import bler_sim
    from . import nr_ldpc as nr
    from . import nr_ldpc_decoder as ref_dec
    from . import nr_ldpc_tables as tables
except ImportError:
    import bler_sim
    import nr_ldpc as nr
    import nr_ldpc_decoder as ref_dec
    import nr_ldpc_tables as tables


class TestBlerSim(unittest.TestCase):
    def test_crc24b_remainder_matches_nr_ldpc(self):
        rng = np.random.default_rng(12345)
        for length in (24, 31, 64, 137, 1384):
            raw = rng.integers(0, 2, size=length, dtype=np.uint8).tolist()
            with_crc = np.asarray(nr.attach_crc(raw, "24B"), dtype=np.uint8)
            self.assertEqual(bler_sim.crc24b_remainder(with_crc), 0)
            corrupted = with_crc.copy()
            corrupted[length // 2] ^= 1
            self.assertNotEqual(bler_sim.crc24b_remainder(corrupted), 0)

    def test_bit_exact_match_with_nr_ldpc_decoder_noisy_and_edges(self):
        """(W_ch=8, W_v=8, W_c=8, NMS alpha=0.75) must match nr_ldpc_decoder.py bit-for-bit."""
        rng = np.random.default_rng(2026)
        cases = [
            # (bg, z, rv, q_m, e, n_cb, n_filler, eb_n0_db, iter_limit, early_stop)
            (1, 8, 0, 1, 352, None, 0, 2.0, 10, True),
            (1, 8, 2, 2, 352, None, 16, 1.0, 6, True),
            (1, 16, 1, 4, 704, 800, 32, 0.5, 8, False),
            (2, 8, 0, 2, 320, None, 0, 1.5, 10, True),
            (2, 8, 3, 2, 460, 400, 12, -1.0, 5, True),   # wrap-around + non-converging
            (2, 16, 2, 6, 480, None, 20, 2.5, 10, True),
            (2, 8, 0, 1, 320, None, 0, 1.0, 0, True),    # zero iteration limit
        ]
        for idx, (bg, z, rv, q_m, e, n_cb, n_filler, eb_n0_db, max_iter, early_stop) in enumerate(cases):
            with self.subTest(case=idx, bg=bg, z=z, rv=rv, q_m=q_m, e=e, n_cb=n_cb, n_filler=n_filler):
                k = nr.SYSTEMATIC_COLUMNS[bg] * z
                k_prime = k - n_filler
                info = rng.integers(0, 2, size=k_prime, dtype=np.uint8).tolist()
                block = info + [None] * n_filler
                cw = nr.encode_code_block(block, bg, z)
                punctured = nr.puncture_systematic(cw, z)
                tx = nr.rate_match(punctured, e, rv, bg, z, q_m, limited_buffer_size=n_cb)
                tx_arr = np.asarray(tx, dtype=np.uint8)
                float_llrs = bler_sim.awgn_llr_channel(tx_arr, eb_n0_db, k_prime / float(e), rng)
                q_llrs = np.clip(np.rint(float_llrs * 2.0).astype(np.int32), -127, 127).tolist()

                # Check rate_dematch first
                ref_dm = ref_dec.rate_dematch(
                    q_llrs, bg=bg, z=z, rv=rv, modulation_order=q_m, n_cb=n_cb, filler=n_filler
                )
                sim_dm = bler_sim.rate_dematch_batch(
                    np.asarray(q_llrs, dtype=np.int32)[None, :],
                    bg=bg, z=z, rv=rv, modulation_order=q_m, n_cb=n_cb, n_filler=n_filler,
                    sat_limit=127,
                )[0].tolist()
                self.assertEqual(sim_dm, ref_dm)

                # Check full decode output
                ref_res = ref_dec.decode(
                    q_llrs, bg=bg, z=z, rv=rv, modulation_order=q_m, n_cb=n_cb,
                    n_filler=n_filler, iteration_limit=max_iter, early_stop=early_stop,
                )
                sim_bits, sim_conv, sim_iter, sim_syn = bler_sim.decode_single_compat(
                    q_llrs, bg=bg, z=z, rv=rv, modulation_order=q_m, n_cb=n_cb,
                    n_filler=n_filler, iteration_limit=max_iter, early_stop=early_stop,
                )
                self.assertEqual(sim_bits, ref_res.bits)
                self.assertEqual(sim_conv, ref_res.converged)
                self.assertEqual(sim_iter, ref_res.iterations)
                self.assertEqual(sim_syn, ref_res.syndrome_weight)

    def test_high_snr_zero_error_and_low_snr_non_convergence(self):
        cfgs = [
            bler_sim.DecoderConfig("float_sp", mode="float_sp", algorithm="sp", max_iter=10),
            bler_sim.DecoderConfig("fix_8_8_8_nms075", mode="fixed", w_ch=8, w_v=8, w_c=8,
                                   algorithm="nms", alpha=0.75, llr_scale=2.0, max_iter=10),
            bler_sim.DecoderConfig("fix_7_9_7_nms075", mode="fixed", w_ch=7, w_v=9, w_c=7,
                                   algorithm="nms", alpha=0.75, llr_scale=3.0, max_iter=10),
            bler_sim.DecoderConfig("fix_7_9_7_oms1", mode="fixed", w_ch=7, w_v=9, w_c=7,
                                   algorithm="oms", beta=1, llr_scale=3.0, max_iter=10),
        ]
        res = bler_sim.run_awgn_sweep(
            bg=2, z=16, e=480, eb_n0_dbs=[-4.0, 8.0], configs=cfgs,
            modulation_order=2, max_frames=40, min_errors=40, batch_size=20, seed=99,
        )
        for cfg in cfgs:
            low_pt, high_pt = res[cfg.name]
            self.assertGreater(low_pt.bler, 0.8, f"{cfg.name} should fail at -4 dB")
            self.assertEqual(high_pt.block_errors, 0, f"{cfg.name} should have 0 errors at 8 dB")
            self.assertLess(high_pt.avg_iterations, 3.0, f"{cfg.name} should early-stop rapidly at 8 dB")

    def test_harq_rv0_plus_rv2_improves_bler(self):
        cfg = bler_sim.DecoderConfig(
            "fix_7_9_7_nms075", mode="fixed", w_ch=7, w_v=9, w_c=7, w_harq=8,
            algorithm="nms", alpha=0.75, llr_scale=3.0, max_iter=10,
        )
        res_rv0 = bler_sim.run_awgn_sweep(
            bg=1, z=32, e=1056, eb_n0_dbs=[0.5], configs=[cfg], rv_sequence=(0,),
            modulation_order=2, max_frames=80, min_errors=80, batch_size=40, seed=777,
        )[cfg.name][0]
        res_rv02 = bler_sim.run_awgn_sweep(
            bg=1, z=32, e=1056, eb_n0_dbs=[0.5], configs=[cfg], rv_sequence=(0, 2),
            modulation_order=2, max_frames=80, min_errors=80, batch_size=40, seed=777,
        )[cfg.name][0]
        self.assertGreater(res_rv0.bler, 0.5)
        self.assertLess(res_rv02.bler, 0.05)
        self.assertLess(res_rv02.bler, res_rv0.bler)

    def test_seeded_reproducibility(self):
        cfg = bler_sim.DecoderConfig(
            "fix_6_8_6_nms075", mode="fixed", w_ch=6, w_v=8, w_c=6,
            algorithm="nms", alpha=0.75, llr_scale=2.0, max_iter=8, crc24b_check=True,
        )
        r1 = bler_sim.run_awgn_sweep(
            bg=2, z=16, e=480, eb_n0_dbs=[1.5, 2.5], configs=[cfg],
            modulation_order=2, max_frames=50, min_errors=50, batch_size=25,
            seed=4242, attach_crc24b=True,
        )
        r2 = bler_sim.run_awgn_sweep(
            bg=2, z=16, e=480, eb_n0_dbs=[1.5, 2.5], configs=[cfg],
            modulation_order=2, max_frames=50, min_errors=50, batch_size=25,
            seed=4242, attach_crc24b=True,
        )
        self.assertEqual(r1, r2)


if __name__ == "__main__":
    unittest.main()
