# SPDX-License-Identifier: GPL-3.0-only
import unittest

from tools.pcie.dma_loopback import MemoryTransport, TransportError, run_case, run_suite


class DmaLoopbackTests(unittest.TestCase):
    def test_known_random_and_boundary_bidirectional_suite(self):
        report = run_suite(MemoryTransport(size=4096), seed=42)
        self.assertEqual(report["summary"]["total"], 18)
        self.assertEqual(report["summary"]["passed"], 18)
        self.assertIsNotNone(report["summary"]["latency_us"]["p99"])

    def test_out_of_bounds(self):
        result = run_case(MemoryTransport(size=16), "bounds", "host_to_card", "known",
                          0x10000000 + 16, 4, 4, 100, 1)
        self.assertEqual(result.error_code, "OUT_OF_BOUNDS")

    def test_unaligned_address_and_length(self):
        transport = MemoryTransport(size=64, alignment=4)
        with self.assertRaisesRegex(TransportError, "transport-aligned"):
            transport.loopback(0x10000001, b"\0\0\0\0", 100)
        with self.assertRaisesRegex(TransportError, "transport-aligned"):
            transport.loopback(0x10000000, b"\0", 100)

    def test_timeout_reporting(self):
        result = run_case(MemoryTransport(delay_ms=20), "timeout", "card_to_host", "known",
                          0x10000000, 4, 4, 1, 1)
        self.assertEqual(result.status, "ERROR")
        self.assertEqual(result.error_code, "TIMEOUT")

    def test_data_corruption_reporting(self):
        result = run_case(MemoryTransport(corrupt=True), "corrupt", "host_to_card", "random",
                          0x10000000, 8, 4, 100, 9)
        self.assertEqual(result.status, "DATA_MISMATCH")
        self.assertEqual(result.error_code, "DATA_CORRUPTION")
        self.assertFalse(result.data_match)


if __name__ == "__main__":
    unittest.main()
