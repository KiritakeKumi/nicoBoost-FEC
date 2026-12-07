# SPDX-License-Identifier: GPL-3.0-only
"""Memory-backed software implementation of the versioned FEC device ABI."""
from __future__ import annotations

from dataclasses import dataclass

try:
    from . import nr_ldpc as nr
    from . import nr_ldpc_tables as tables
    from .nr_ldpc_decoder import HarqCombiner, decode
    from .protocol import (CodeBlockMode, Completion, HARQ_COMBINE_IN,
                           HARQ_CONTEXT_CLEAR, OpType, Status,
                           pack_completion, unpack_descriptor)
except ImportError:
    import nr_ldpc as nr
    import nr_ldpc_tables as tables
    from nr_ldpc_decoder import HarqCombiner, decode
    from protocol import (CodeBlockMode, Completion, HARQ_COMBINE_IN,
                          HARQ_CONTEXT_CLEAR, OpType, Status,
                          pack_completion, unpack_descriptor)


class MemoryTransport:
    """A small authorized DMA memory model, indexed by physical address."""

    def __init__(self):
        self._regions: list[tuple[int, bytearray]] = []

    def authorize(self, address: int, size_or_data: int | bytes | bytearray) -> bytearray:
        size = size_or_data if isinstance(size_or_data, int) else len(size_or_data)
        if address % 64 or size < 0:
            raise ValueError("authorized memory must be 64-byte aligned")
        data = bytearray(size_or_data) if not isinstance(size_or_data, int) else bytearray(size)
        self._regions.append((address, data))
        return data

    def _locate(self, address: int, length: int) -> tuple[bytearray, int]:
        for start, data in self._regions:
            if start <= address and address + length <= start + len(data):
                return data, address - start
        raise ValueError("DMA range is not authorized")

    def read(self, address: int, length: int) -> bytes:
        data, offset = self._locate(address, length)
        return bytes(data[offset:offset + length])

    def write(self, address: int, value: bytes) -> None:
        data, offset = self._locate(address, len(value))
        data[offset:offset + len(value)] = value


@dataclass
class SoftwareDevice:
    memory: MemoryTransport

    def __post_init__(self) -> None:
        self._harq: dict[tuple[int, int], HarqCombiner] = {}

    def submit(self, descriptor: bytes) -> bytes:
        """Consume one descriptor and return its 64-byte completion."""
        try:
            fields = unpack_descriptor(descriptor)
        except ValueError as exc:
            return pack_completion(Completion(0, Status.INVALID, error_message=str(exc)[:32]))
        cookie = fields["cookie"]
        snapshot = None
        key = (fields["harq_id"], fields["absolute_cb_id"])
        rollback = False
        try:
            if fields["cb_mode"] != CodeBlockMode.CB:
                raise NotImplementedError("TB mode is unsupported")
            if fields["crc_request"]:
                raise NotImplementedError("CRC is unsupported")
            if fields["op_type"] == OpType.LDPC_DECODE and fields["flags"] & (HARQ_COMBINE_IN | HARQ_CONTEXT_CLEAR):
                previous = self._harq.get(key)
                snapshot = None if previous is None else previous.values.copy()
                if fields["flags"] & HARQ_CONTEXT_CLEAR:
                    self._harq.pop(key, None)
                rollback = bool(fields["flags"] & HARQ_COMBINE_IN and
                                not fields["flags"] & HARQ_CONTEXT_CLEAR)
            try:
                source = self.memory.read(fields["src_addr"], fields["src_length"])
            except ValueError:
                raise
            if fields["op_type"] == OpType.LDPC_ENCODE:
                output = self._encode(source, fields)
                iterations = 0
            elif fields["op_type"] == OpType.LDPC_DECODE:
                output, converged, iterations = self._decode(source, fields)
                if not converged:
                    if rollback:
                        self._restore_harq(key, snapshot)
                    return pack_completion(Completion(cookie, Status.DECODE_FAILED,
                                                      actual_iterations=iterations,
                                                      error_message="decoder did not converge"))
            else:
                raise NotImplementedError("operation is unsupported")
            if len(output) > fields["dst_length"]:
                raise ValueError("output exceeds destination buffer")
            self.memory.write(fields["dst_addr"], output)
            return pack_completion(Completion(cookie, Status.OK, output, len(output),
                                               actual_iterations=iterations))
        except NotImplementedError as exc:
            if rollback:
                self._restore_harq(key, snapshot)
            return pack_completion(Completion(cookie, Status.UNSUPPORTED,
                                              error_message=str(exc)[:32]))
        except (ValueError, IndexError) as exc:
            if rollback:
                self._restore_harq(key, snapshot)
            return pack_completion(Completion(cookie, Status.INVALID,
                                              error_message=str(exc)[:32]))

    def _restore_harq(self, key, snapshot) -> None:
        if snapshot is None:
            self._harq.pop(key, None)
        elif key not in self._harq or self._harq[key].values != snapshot:
            self._harq[key] = HarqCombiner(len(snapshot))
            self._harq[key].values = snapshot

    @staticmethod
    def _encode(source: bytes, f: dict) -> bytes:
        k = nr.SYSTEMATIC_COLUMNS[f["bg"]] * f["z"]
        if len(source) != (k - f["n_filler"] + 7) // 8:
            raise ValueError("source length does not match CB information bits")
        information = nr.bytes_to_bits(source, k - f["n_filler"])
        if len(information) != k - f["n_filler"]:
            raise ValueError("source does not contain the CB information bits")
        block = information + [None] * f["n_filler"]
        codeword = nr.encode_code_block(block, f["bg"], f["z"])
        punctured = nr.puncture_systematic(codeword, f["z"])
        ncb = f["ncb"] or len(punctured)
        e = f["e"] or ncb
        bits = nr.rate_match(punctured, e, f["rv"], f["bg"], f["z"], f["q_m"], ncb)
        return nr.bits_to_bytes(bits)

    def _decode(self, source: bytes, f: dict) -> tuple[bytes, bool, int]:
        if f["src_length"] != f["e"]:
            raise ValueError("decoder source length must equal E")
        llrs = [value if value < 128 else value - 256 for value in source]
        harq = None
        key = (f["harq_id"], f["absolute_cb_id"])
        existed = key in self._harq
        if f["flags"] & HARQ_COMBINE_IN:
            ncb = f["ncb"] or tables.BASE_GRAPHS[f["bg"]]["n_short"] * f["z"]
            harq = self._harq.setdefault(key, HarqCombiner(ncb))
        failed = True
        try:
            result = decode(llrs, bg=f["bg"], z=f["z"], rv=f["rv"],
                            modulation_order=f["q_m"], n_cb=f["ncb"] or None,
                            n_filler=f["n_filler"],
                            iteration_limit=f["iteration_limit"],
                            early_stop=f["early_stop"], harq=harq)
            failed = False
        finally:
            if f["flags"] & HARQ_CONTEXT_CLEAR or (harq is not None and failed and not existed):
                self._harq.pop(key, None)
        return nr.bits_to_bytes(result.bits), result.converged, result.iterations
