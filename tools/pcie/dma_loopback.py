# SPDX-License-Identifier: GPL-3.0-only
"""Safe, hardware-independent DMA loopback validation.

The Transport protocol is deliberately small so a future PCIe implementation
can replace MemoryTransport without changing the test runner or evidence.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import random
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Optional, Protocol


class TransportError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


class Transport(Protocol):
    def loopback(self, address: int, payload: bytes, timeout_ms: int) -> bytes:
        ...


class MemoryTransport:
    """An explicitly bounded transport; it never opens a device or touches DMA."""

    def __init__(self, size: int = 1 << 20, base_address: int = 0x10000000,
                 alignment: int = 4, delay_ms: int = 0,
                 corrupt: bool = False):
        self.base_address = base_address
        self.size = size
        self.alignment = alignment
        self.delay_ms = delay_ms
        self.corrupt = corrupt
        self._memory = bytearray(size)

    def loopback(self, address: int, payload: bytes, timeout_ms: int) -> bytes:
        if address % self.alignment:
            raise TransportError("UNALIGNED_ADDRESS", "address is not transport-aligned")
        if len(payload) % self.alignment:
            raise TransportError("UNALIGNED_LENGTH", "length is not transport-aligned")
        if address < self.base_address or address - self.base_address + len(payload) > self.size:
            raise TransportError("OUT_OF_BOUNDS", "request exceeds the authorized memory window")
        if self.delay_ms > timeout_ms:
            time.sleep(timeout_ms / 1000)
            raise TransportError("TIMEOUT", "transport completion exceeded timeout")
        if self.delay_ms:
            time.sleep(self.delay_ms / 1000)
        offset = address - self.base_address
        self._memory[offset:offset + len(payload)] = payload
        result = bytes(self._memory[offset:offset + len(payload)])
        if self.corrupt and result:
            result = result[:-1] + bytes([result[-1] ^ 1])
        return result


@dataclass
class CaseResult:
    case_id: str
    direction: str
    pattern: str
    address: int
    length: int
    alignment: int
    status: str
    error_code: Optional[str]
    expected_sha256: str
    observed_sha256: Optional[str]
    data_match: bool
    elapsed_us: int


def payload_for(pattern: str, length: int, seed: int) -> bytes:
    if pattern == "known":
        return bytes((index * 29 + 7) & 0xff for index in range(length))
    if pattern == "random":
        generator = random.Random(seed)
        return bytes(generator.randrange(256) for _ in range(length))
    if pattern == "boundary":
        return bytes([0, 0xff]) * (length // 2) + bytes([0] * (length % 2))
    raise ValueError("unknown pattern")


def run_case(transport: Transport, case_id: str, direction: str, pattern: str,
             address: int, length: int, alignment: int, timeout_ms: int,
             seed: int) -> CaseResult:
    payload = payload_for(pattern, length, seed)
    expected = hashlib.sha256(payload).hexdigest()
    start = time.perf_counter_ns()
    try:
        observed = transport.loopback(address, payload, timeout_ms)
        match = observed == payload
        status = "PASS" if match else "DATA_MISMATCH"
        error = None if match else "DATA_CORRUPTION"
        observed_hash = hashlib.sha256(observed).hexdigest()
    except TransportError as exc:
        observed_hash = None
        match = False
        status = "ERROR"
        error = exc.code
    elapsed = (time.perf_counter_ns() - start) // 1000
    return CaseResult(case_id, direction, pattern, address, length, alignment,
                      status, error, expected, observed_hash, match, elapsed)


def percentile(values: list[int], fraction: float) -> Optional[float]:
    if not values:
        return None
    ordered = sorted(values)
    rank = (len(ordered) - 1) * fraction
    low, high = int(rank), min(int(rank) + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (rank - low)


def run_suite(transport: Transport, seed: int = 1, timeout_ms: int = 100) -> dict:
    base = getattr(transport, "base_address", 0x10000000)
    alignment = getattr(transport, "alignment", 4)
    cases = []
    lengths = [alignment, alignment * 2, alignment * 16]
    for direction in ("host_to_card", "card_to_host"):
        for pattern in ("known", "random", "boundary"):
            for index, length in enumerate(lengths):
                cases.append(run_case(transport, "%s-%s-%d" % (direction, pattern, index),
                                      direction, pattern, base + alignment * (index + 1),
                                      length, alignment, timeout_ms, seed + index))
    timings = [case.elapsed_us for case in cases if case.status == "PASS"]
    return {"schema": "pcie-dma-loopback/v1", "transport": type(transport).__name__,
            "offline": isinstance(transport, MemoryTransport), "seed": seed,
            "results": [asdict(case) for case in cases],
            "summary": {"total": len(cases), "passed": sum(c.status == "PASS" for c in cases),
                         "failed": sum(c.status != "PASS" for c in cases),
                         "latency_us": {"p50": percentile(timings, .50),
                                        "p95": percentile(timings, .95),
                                        "p99": percentile(timings, .99),
                                        "max": max(timings) if timings else None}}}


def main() -> int:
    parser = argparse.ArgumentParser(description="Run offline PCIe/DMA loopback validation")
    parser.add_argument("--output", type=Path, default=Path("pcie-dma-results.json"))
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--timeout-ms", type=int, default=100)
    args = parser.parse_args()
    report = run_suite(MemoryTransport(), args.seed, args.timeout_ms)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report["summary"], sort_keys=True))
    return 0 if report["summary"]["failed"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
