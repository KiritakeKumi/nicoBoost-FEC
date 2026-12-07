# SPDX-License-Identifier: GPL-3.0-only
"""Minimal offline encode/decode path through :class:`SoftwareDevice`."""
from __future__ import annotations

import json

from . import nr_ldpc as nr
from .device import MemoryTransport, SoftwareDevice
from .protocol import OpType, Operation, Status, pack_operation, unpack_completion


def main() -> int:
    bg, z, e, ncb = 2, 8, 400, 400
    payload = bytes((index * 17 + 3) & 0xff for index in range(10))
    memory = MemoryTransport()
    device = SoftwareDevice(memory)
    encode_src, encode_dst = 0x1000, 0x2000
    decode_src, decode_dst = 0x3000, 0x4000
    memory.authorize(encode_src, payload)
    memory.authorize(encode_dst, e // 8)
    memory.authorize(decode_src, e)
    memory.authorize(decode_dst, len(payload))

    encode_operation = Operation(101, payload, bg=bg, z=z, e=e, ncb=ncb,
                                 dst_addr=encode_dst)
    encode_completion = unpack_completion(device.submit(pack_operation(
        encode_operation, src_addr=encode_src, dst_addr=encode_dst)))
    encoded = memory.read(encode_dst, e // 8)

    # Convert encoded bits to the v1 signed-int8 LLR ABI on the host.
    encoded_bits = nr.bytes_to_bits(encoded, e)
    llr_bytes = bytes(127 if bit == 0 else (-127 & 0xff) for bit in encoded_bits)
    memory.write(decode_src, llr_bytes)
    decode_operation = Operation(202, llr_bytes, bg=bg, z=z, e=e, ncb=ncb,
                                 op_type=OpType.LDPC_DECODE, dst_addr=decode_dst,
                                 iteration_limit=8, early_stop=True)
    decode_completion = unpack_completion(device.submit(pack_operation(
        decode_operation, src_addr=decode_src, dst_addr=decode_dst)))
    decoded = memory.read(decode_dst, len(payload))
    round_trip = (encode_completion["status"] == Status.OK and
                  decode_completion["status"] == Status.OK and decoded == payload)
    result = {
        "backend": "offline-software",
        "hardware": False,
        "dpdk": False,
        "encode": {"cookie": encode_completion["cookie"],
                    "status": encode_completion["status"].name,
                    "output_length": encode_completion["output_length"],
                    "iterations": encode_completion["actual_iterations"]},
        "decode": {"cookie": decode_completion["cookie"],
                    "input_length": e,
                    "status": decode_completion["status"].name,
                    "output_length": decode_completion["output_length"],
                    "iterations": decode_completion["actual_iterations"]},
        "round_trip": round_trip,
    }
    print(json.dumps(result, separators=(",", ":")))
    return 0 if round_trip else 1


if __name__ == "__main__":
    raise SystemExit(main())
