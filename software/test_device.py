# SPDX-License-Identifier: GPL-3.0-only
import unittest

try:
    from . import nr_ldpc as nr
    from .device import MemoryTransport, SoftwareDevice
    from .nr_ldpc_decoder import HarqCombiner
    from .protocol import (Completion, HARQ_COMBINE_IN, HARQ_CONTEXT_CLEAR,
                           OpType, Operation, Status, pack_operation,
                           unpack_completion, unpack_descriptor)
except ImportError:
    import nr_ldpc as nr
    from device import MemoryTransport, SoftwareDevice
    from nr_ldpc_decoder import HarqCombiner
    from protocol import (Completion, HARQ_COMBINE_IN, HARQ_CONTEXT_CLEAR,
                          OpType, Operation, Status, pack_operation,
                          unpack_completion, unpack_descriptor)


class TestSoftwareDevice(unittest.TestCase):
    def setUp(self):
        self.memory = MemoryTransport()
        self.device = SoftwareDevice(self.memory)

    def test_encode_descriptor_matches_golden_model(self):
        bg, z, e = 1, 2, 132
        source = bytes.fromhex("98d6d68e3fa0")
        src_addr, dst_addr = 64, 128
        self.memory.authorize(src_addr, source)
        self.memory.authorize(dst_addr, (e + 7) // 8)
        operation = Operation(7, source, bg=bg, z=z, e=e, ncb=e, q_m=1,
                              dst_addr=dst_addr)
        completion = unpack_completion(self.device.submit(
            pack_operation(operation, src_addr=src_addr)))
        self.assertEqual(completion["status"], Status.OK)
        self.assertEqual(self.memory.read(dst_addr, (e + 7) // 8),
                         bytes.fromhex("8d6d68e3fafa35542fb04e28f546207c60"))

    def test_noiseless_decode_recovers_systematic_bits(self):
        bg, z = 2, 8
        block = [(index * 5 + 1) & 1 for index in range(nr.SYSTEMATIC_COLUMNS[bg] * z)]
        transmitted = nr.rate_match(nr.puncture_systematic(
            nr.encode_code_block(block, bg, z), z), 400, 0, bg, z, 1)
        llrs = bytes(127 if bit == 0 else (-127 & 0xff) for bit in transmitted)
        src_addr, dst_addr = 64, 512
        self.memory.authorize(src_addr, llrs)
        self.memory.authorize(dst_addr, len(block) // 8)
        operation = Operation(8, llrs, bg=bg, z=z, e=400, ncb=400,
                              iteration_limit=8, early_stop=True,
                              op_type=OpType.LDPC_DECODE, dst_addr=dst_addr)
        completion = unpack_completion(self.device.submit(
            pack_operation(operation, src_addr=src_addr)))
        self.assertEqual(completion["status"], Status.OK)
        self.assertEqual(self.memory.read(dst_addr, len(block) // 8), nr.bits_to_bytes(block))
        self.assertGreater(completion["actual_iterations"], 0)

    def test_harq_identity_and_clear(self):
        bg, z, e = 2, 8, 400
        block = [index & 1 for index in range(nr.SYSTEMATIC_COLUMNS[bg] * z)]
        transmitted = nr.rate_match(nr.puncture_systematic(
            nr.encode_code_block(block, bg, z), z), e, 0, bg, z, 1)
        source = bytes(127 if bit == 0 else (-127 & 0xff) for bit in transmitted)
        self.memory.authorize(64, source)
        self.memory.authorize(512, 64)
        for cookie, harq_id in ((1, 10), (2, 11)):
            op = Operation(cookie, source, bg=bg, z=z, e=e, ncb=e,
                           op_type=OpType.LDPC_DECODE, iteration_limit=8,
                           early_stop=True, absolute_cb_id=3, harq_id=harq_id,
                           flags=HARQ_COMBINE_IN, dst_addr=512)
            self.device.submit(pack_operation(op, src_addr=64, dst_addr=512))
        self.assertEqual(set(self.device._harq), {(10, 3), (11, 3)})
        op = Operation(3, source, bg=bg, z=z, e=e, ncb=e,
                       op_type=OpType.LDPC_DECODE, iteration_limit=8,
                       absolute_cb_id=3, harq_id=10,
                       flags=HARQ_CONTEXT_CLEAR, dst_addr=512)
        self.device.submit(pack_operation(op, src_addr=64, dst_addr=512))
        self.assertEqual(set(self.device._harq), {(11, 3)})

    def test_invalid_descriptor_returns_completion_without_dma(self):
        result = unpack_completion(self.device.submit(bytes(128)))
        self.assertEqual(result["status"], Status.INVALID)
        self.assertEqual(result["cookie"], 0)

    def test_unknown_flags_and_length_are_rejected_before_dma(self):
        operation = Operation(9, bytes(6), bg=1, z=2, e=132, ncb=132)
        descriptor = bytearray(pack_operation(operation, src_addr=64, dst_addr=128))
        descriptor[7] = 0x80
        with self.assertRaises(ValueError):
            unpack_descriptor(bytes(descriptor))
        descriptor = bytearray(pack_operation(operation, src_addr=64, dst_addr=128))
        descriptor[32:36] = (10).to_bytes(4, "little")
        class SpyMemory(MemoryTransport):
            reads = 0
            def read(self, address, length):
                self.reads += 1
                return super().read(address, length)
        memory = SpyMemory()
        memory.authorize(64, bytes(6))
        memory.authorize(128, 17)
        result = unpack_completion(SoftwareDevice(memory).submit(bytes(descriptor)))
        self.assertEqual(result["status"], Status.INVALID)
        self.assertEqual(memory.reads, 0)

    def test_clear_is_not_restored_after_decode_or_destination_failure(self):
        key = (4, 5)
        self.device._harq[key] = HarqCombiner(10)
        op = Operation(10, bytes(400), bg=2, z=8, e=400, ncb=400,
                       op_type=OpType.LDPC_DECODE, absolute_cb_id=5, harq_id=4,
                       flags=HARQ_CONTEXT_CLEAR, iteration_limit=0,
                       dst_addr=512)
        self.memory.authorize(64, bytes(400))
        self.memory.authorize(512, 10)
        self.device.submit(pack_operation(op, src_addr=64, dst_addr=512))
        self.assertNotIn(key, self.device._harq)
        self.device._harq[key] = HarqCombiner(10)
        self.device.submit(pack_operation(op, src_addr=999936, dst_addr=512))
        self.assertNotIn(key, self.device._harq)


if __name__ == "__main__":
    unittest.main()
