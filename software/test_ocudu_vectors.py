# SPDX-License-Identifier: GPL-3.0-only
"""Regression test of ``nr_ldpc`` against vectors from the OCUDU encoder.

The vectors in ``vectors/ocudu_regression.txt`` were produced by
``tools/ocudu_ldpc_vectors.cpp`` linked against OCUDU 26.04.0. They are the
small-lifting-size subset of a larger dump; the full sweep covers every
lifting size and is regenerated on the Linux build machine.
"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "tools"))

import check_against_ocudu as checker  # noqa: E402

VECTORS = Path(__file__).resolve().parent / "vectors" / "ocudu_regression.txt"
DECODER_VECTORS = Path(__file__).resolve().parent / "vectors" / "ocudu_decoder_reference.txt"


class TestOcuduVectors(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not VECTORS.exists() or not DECODER_VECTORS.exists():
            raise AssertionError(f"missing mandatory vector file: {VECTORS} or {DECODER_VECTORS}")
        cls.records = []
        for vector_file in (VECTORS, DECODER_VECTORS):
            for line in vector_file.read_text(encoding="utf-8").splitlines():
                if line.strip() and not line.startswith("#"):
                    cls.records.append(checker.parse(line))

    def test_vector_file_covers_both_base_graphs_and_both_record_types(self):
        kinds = {kind for kind, _ in self.records}
        graphs = {record["bg"] for _, record in self.records}
        self.assertEqual(kinds, {"enc", "rm", "dm", "dec", "harq"})
        self.assertEqual(graphs, {1, 2})
        self.assertGreater(len(self.records), 100)

    def test_encoder_matches_ocudu(self):
        checked = 0
        for kind, record in self.records:
            if kind != "enc":
                continue
            with self.subTest(bg=record["bg"], z=record["z"]):
                self.assertIsNone(checker.check_encoder(record))
            checked += 1
        self.assertGreater(checked, 0)

    def test_rate_matching_matches_ocudu(self):
        checked = 0
        for kind, record in self.records:
            if kind != "rm":
                continue
            with self.subTest(bg=record["bg"], z=record["z"], rv=record["rv"],
                              qm=record["qm"], f=record["f"], nref=record["nref"]):
                self.assertIsNone(checker.check_rate_matching(record))
            checked += 1
        self.assertGreater(checked, 0)

    def test_rate_dematching_matches_ocudu(self):
        checked = 0
        for kind, record in self.records:
            if kind == "dm":
                self.assertIsNone(checker.check_dematching(record))
                checked += 1
        self.assertGreater(checked, 0)

    def test_decoder_matches_ocudu(self):
        checked = 0
        for kind, record in self.records:
            if kind == "dec":
                self.assertIsNone(checker.check_decoder(record))
                checked += 1
        self.assertGreater(checked, 0)

    def test_harq_matches_ocudu(self):
        checked = 0
        for kind, record in self.records:
            if kind == "harq":
                self.assertIsNone(checker.check_harq(record))
                checked += 1
        self.assertGreater(checked, 0)


if __name__ == "__main__":
    unittest.main()
