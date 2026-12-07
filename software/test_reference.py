# SPDX-License-Identifier: GPL-3.0-only
import unittest

try:
    from .mock_pmd import MockPmd
    from .protocol import (Completion, Operation, OpType, Status, DESCRIPTOR_BYTES,
                           pack_completion, pack_operation, unpack_descriptor,
                           unpack_completion, DESCRIPTOR_OFFSETS, COMPLETION_OFFSETS)
    from .qc_ldpc import encode_bits, syndrome
except ImportError:
    from mock_pmd import MockPmd
    from protocol import (Completion, Operation, OpType, Status, DESCRIPTOR_BYTES,
                          pack_completion, pack_operation, unpack_descriptor,
                          unpack_completion, DESCRIPTOR_OFFSETS, COMPLETION_OFFSETS)
    from qc_ldpc import encode_bits, syndrome


class ReferenceTests(unittest.TestCase):
    def test_known_vector_and_syndrome(self):
        message = bytes((0x35, 0x01))
        codeword = encode_bits(message)
        self.assertEqual(codeword.hex(), "3501b5da")
        self.assertEqual(syndrome(codeword), [0] * 16)

    def test_mock_pmd_queue_contract(self):
        pmd = MockPmd()
        operations = [Operation(cookie=i, payload=bytes(22), bg=1, z=8, e=208, ncb=528)
                       for i in range(4)]
        self.assertEqual(pmd.enqueue(0, operations), 4)
        self.assertEqual(pmd.dequeue(0), [])
        pmd.process()
        completions = pmd.dequeue(0, 8)
        self.assertEqual([c.cookie for c in completions], [0, 1, 2, 3])
        self.assertTrue(all(c.status == Status.OK for c in completions))

    def test_descriptor_and_completion_round_trip(self):
        operation = Operation(cookie=0x1234, payload=b"\x35\x01", bg=2, z=384,
                              rv=2, op_type=OpType.LDPC_DECODE, flags=1, e=1024, ncb=2048,
                              n_filler=16, q_m=2, cb_index=3, crc_request=2,
                              iteration_limit=8, early_stop=True,
                              absolute_cb_id=17, harq_id=9)
        operation = Operation(cookie=0x1234, payload=bytes(2048), bg=2, z=384,
                              rv=2, op_type=OpType.LDPC_DECODE, flags=1, e=2048, ncb=2048,
                              n_filler=16, q_m=2, cb_index=3, crc_request=2,
                              iteration_limit=8, early_stop=True,
                              absolute_cb_id=17, harq_id=9)
        descriptor = pack_operation(operation, src_addr=0x1000, dst_addr=0x2000)
        self.assertEqual(len(descriptor), DESCRIPTOR_BYTES)
        fields = unpack_descriptor(descriptor)
        self.assertEqual(fields["cookie"], 0x1234)
        self.assertEqual(fields["src_addr"], 0x1000)
        self.assertEqual(fields["bg"], 2)
        self.assertEqual(fields["z"], 384)
        self.assertEqual(fields["absolute_cb_id"], 17)
        completion = pack_completion(Completion(0x1234, Status.OK, b"x", 7,
                                                crc_result=1, actual_iterations=3,
                                                error_code=4, error_message="bad"))
        self.assertEqual(unpack_completion(completion)["output_length"], 7)

    def test_pack_unpack_payload_boundaries(self):
        encode = Operation(1, bytes(6), bg=1, z=2, e=132, ncb=132, rv=3)
        self.assertEqual(unpack_descriptor(pack_operation(encode, src_addr=64, dst_addr=128))["src_length"], 6)
        decode = Operation(2, bytes(400), bg=2, z=8, e=400, ncb=400,
                           op_type=OpType.LDPC_DECODE)
        self.assertEqual(unpack_descriptor(pack_operation(decode, src_addr=64, dst_addr=128))["src_length"], 400)
        with self.assertRaises(ValueError):
            pack_operation(Operation(3, bytes(5), bg=1, z=2, e=132, ncb=132))
        with self.assertRaises(ValueError):
            pack_operation(Operation(4, bytes(6), bg=1, z=2, e=132, ncb=132, rv=4))

    def test_python_rtl_layout(self):
        import re
        from pathlib import Path
        header_path = Path(__file__).resolve().parent.parent / "rtl" / "fec_protocol.svh"
        with header_path.open(encoding="ascii") as header:
            text = header.read()
        names = {"n_filler": "N_FILLER", "q_m": "QM", "iteration_limit": "ITER_LIMIT",
                 "early_stop": "EARLY_STOP", "absolute_cb_id": "ABSOLUTE_CB_ID",
                 "output_length": "OUTPUT_LENGTH", "actual_iterations": "ITERATIONS",
                 "crc_request": "CRC", "crc_result": "CRC_RESULT",
                 "error_message": "ERROR_MESSAGE"}
        macros = {**{f"DESC_{names.get(name, name).upper()}": value for name, value in DESCRIPTOR_OFFSETS.items()},
                  **{f"COMP_{names.get(name, name).upper()}": value for name, value in COMPLETION_OFFSETS.items()}}
        for name, offset in macros.items():
            match = re.search(r"`define FEC_" + name.upper() + r"_OFFSET\s+(\d+)", text)
            self.assertEqual(int(match.group(1)), offset)

    def test_malformed_descriptor_is_rejected(self):
        operation = Operation(cookie=1, payload=bytes(22), e=16, ncb=16)
        descriptor = bytearray(pack_operation(operation, src_addr=64, dst_addr=128))
        descriptor[0] ^= 1
        with self.assertRaises(ValueError):
            unpack_descriptor(bytes(descriptor))
        with self.assertRaises(ValueError):
            unpack_descriptor(bytes(63))

    def test_e_is_bits_with_byte_sized_limit(self):
        operation = Operation(cookie=2, payload=b"\0" * 6, bg=1, z=2, e=16 * 1024 * 1024 * 8,
                              ncb=44)
        descriptor = pack_operation(operation, src_addr=64, dst_addr=128)
        self.assertEqual(unpack_descriptor(descriptor)["e"], 16 * 1024 * 1024 * 8)

    def test_capabilities_and_invalid_queue(self):
        pmd = MockPmd(queue_count=2, queue_depth=4)
        caps = pmd.capabilities()
        self.assertEqual(caps["queue_count"], 2)
        self.assertTrue(caps["decode"])
        self.assertEqual(pmd.enqueue(3, [Operation(1, b"\0\0")]), 0)
        self.assertEqual(pmd.dequeue(3), [])

    def test_invalid_and_unsupported_operations(self):
        pmd = MockPmd(queue_depth=1)
        valid = Operation(1, bytes(22), bg=1, z=8, e=208, ncb=528)
        self.assertEqual(pmd.enqueue(0, [valid, Operation(2, b"\0\0")]), 1)
        pmd.process()
        self.assertEqual(pmd.enqueue(0, [Operation(3, b"\0\0", bg=2)]), 1)
        pmd.process()
        completions = pmd.dequeue(0, 8)
        self.assertEqual([c.status for c in completions], [Status.OK, Status.INVALID])
        self.assertEqual(pmd.enqueue(0, [Operation(2, b"\0\0", bg=2)]), 1)

    def test_cookie_cannot_be_reused_while_outstanding(self):
        pmd = MockPmd(queue_depth=2)
        operation = Operation(21, bytes(22), bg=1, z=8, e=208, ncb=528)
        self.assertEqual(pmd.enqueue(0, [operation]), 1)
        self.assertEqual(pmd.enqueue(0, [operation]), 0)
        pmd.process()
        self.assertEqual(len(pmd.dequeue(0, 1)), 1)
        self.assertEqual(pmd.enqueue(0, [operation]), 1)

    def test_random_vectors(self):
        import random
        rng = random.Random(0xFEC)
        for _ in range(100):
            message = bytes(rng.getrandbits(8) for _ in range(2))
            self.assertEqual(syndrome(encode_bits(message)), [0] * 16)


if __name__ == "__main__":
    unittest.main()
