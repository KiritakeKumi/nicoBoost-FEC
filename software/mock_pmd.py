# SPDX-License-Identifier: GPL-3.0-only
"""Dependency-free bbdev-shaped mock for host integration tests."""
from __future__ import annotations
from collections import deque
from dataclasses import replace

try:
    from .protocol import Completion, OpType, Operation, Status, unpack_completion
    from .device import MemoryTransport, SoftwareDevice
    from .protocol import pack_operation
except ImportError:
    from protocol import Completion, OpType, Operation, Status, unpack_completion
    from device import MemoryTransport, SoftwareDevice
    from protocol import pack_operation


class MockPmd:
    name = "nicoboost_fec_mock"

    def __init__(self, queue_count: int = 1, queue_depth: int = 64):
        if queue_count < 1 or queue_depth < 1:
            raise ValueError("queue_count and queue_depth must be positive")
        self._queues = [deque() for _ in range(queue_count)]
        self._completions = [deque() for _ in range(queue_count)]
        self._queue_depth = queue_depth
        self.memory = MemoryTransport()
        self.device = SoftwareDevice(self.memory)
        self._next_address = 64
        self._pending_cookies = set()

    def enqueue(self, queue_id: int, operations: list[Operation]) -> int:
        if not 0 <= queue_id < len(self._queues):
            return 0
        accepted = 0
        for operation in operations:
            if operation.cookie in self._pending_cookies:
                break
            if len(self._queues[queue_id]) >= self._queue_depth:
                break
            self._queues[queue_id].append(operation)
            self._pending_cookies.add(operation.cookie)
            accepted += 1
        return accepted

    def process(self, queue_id: int = 0) -> None:
        queue = self._queues[queue_id]
        completions = self._completions[queue_id]
        while queue:
            operation = queue.popleft()
            # Processing is synchronous in the mock, but completion remains
            # queued to preserve the enqueue/dequeue contract.
            try:
                src_addr = self._next_address
                self._next_address += ((len(operation.payload) + 63) // 64) * 64 + 64
                self.memory.authorize(src_addr, operation.payload)
                dst_addr = operation.dst_addr or self._next_address
                self._next_address += ((max(operation.e, len(operation.payload)) + 63) // 64) * 64 + 64
                self.memory.authorize(dst_addr, max(operation.e, len(operation.payload), 1) + 63)
                descriptor = pack_operation(operation, src_addr=src_addr, dst_addr=dst_addr)
                fields = self.device.submit(descriptor)
                result = unpack_completion(fields)
                completion = Completion(result["cookie"], result["status"],
                                              self.memory.read(dst_addr, result["output_length"]),
                                              result["output_length"], result["crc_result"],
                                              result["actual_iterations"], result["error_code"],
                                              result["error_message"])
                completions.append(replace(completion, cookie=operation.cookie))
            except (ValueError, KeyError):
                completions.append(Completion(operation.cookie, Status.INVALID))

    def dequeue(self, queue_id: int, limit: int = 1) -> list[Completion]:
        if not 0 <= queue_id < len(self._queues) or limit < 0:
            return []
        result = []
        completions = self._completions[queue_id]
        while completions and len(result) < limit:
            completion = completions.popleft()
            self._pending_cookies.discard(completion.cookie)
            result.append(completion)
        return result

    def capabilities(self) -> dict:
        return {"name": self.name, "queue_count": len(self._queues),
                 "queue_depth": self._queue_depth, "encode": True,
                 "decode": True, "bg": [1, 2], "z": "NR tables"}
