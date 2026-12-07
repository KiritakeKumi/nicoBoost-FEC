# SPDX-License-Identifier: GPL-3.0-only
"""Version 1 host/RTL FEC queue ABI.

Wire integers are little-endian.  This module is deliberately the executable
form of docs/fec-device-abi.md; the RTL header duplicates its offsets.
"""
from __future__ import annotations
from dataclasses import dataclass
from enum import IntEnum
import struct

DESCRIPTOR_BYTES = 128
COMPLETION_BYTES = 64
DESCRIPTOR_MAGIC = 0x56463950
PROTOCOL_VERSION = 1
CSR_ABI_VERSION = PROTOCOL_VERSION
ADDRESS_ALIGNMENT = 64
MAX_BUFFER_BYTES = 16 * 1024 * 1024
HARQ_COMBINE_IN = 1 << 0
HARQ_CONTEXT_CLEAR = 1 << 1
_DESC = struct.Struct("<I H B B Q Q Q I I B H B I I H B B B H B H B B Q Q 48x")
_COMP = struct.Struct("<I H B B Q I B H H 32s 7x")
DESCRIPTOR_OFFSETS = {"magic": 0, "version": 4, "op_type": 6, "flags": 7, "cookie": 8,
    "src_addr": 16, "dst_addr": 24, "src_length": 32, "dst_length": 36, "bg": 40,
    "z": 41, "rv": 43, "e": 44, "ncb": 48, "n_filler": 52, "q_m": 54,
    "cb_mode": 56, "cb_index": 57, "crc_request": 59, "iteration_limit": 60,
    "early_stop": 62, "absolute_cb_id": 64, "harq_id": 72}
COMPLETION_OFFSETS = {"magic": 0, "version": 4, "status": 6, "cookie": 8,
    "output_length": 16, "crc_result": 20, "actual_iterations": 21,
    "error_code": 23, "error_message": 25}


class OpType(IntEnum):
    LDPC_ENCODE = 1
    LDPC_DECODE = 2


class Status(IntEnum):
    OK = 0
    INVALID = 1
    UNSUPPORTED = 2
    TIMEOUT = 3
    CANCELLED = 4
    RESET = 5
    DECODE_FAILED = 6


class CrcRequest(IntEnum):
    NONE = 0
    ATTACH_24B = 1
    CHECK_24B = 2
    DROP_24B = 4


class CodeBlockMode(IntEnum):
    TB = 0
    CB = 1


@dataclass(frozen=True)
class Operation:
    cookie: int
    payload: bytes
    bg: int = 1
    z: int = 8
    rv: int = 0
    harq_context: int = 0
    op_type: OpType = OpType.LDPC_ENCODE
    flags: int = 0
    dst_addr: int = 0
    e: int = 0
    ncb: int = 0
    n_filler: int = 0
    q_m: int = 1
    cb_mode: CodeBlockMode = CodeBlockMode.CB
    cb_index: int = 0
    crc_request: int = CrcRequest.NONE
    iteration_limit: int = 0
    early_stop: bool = False
    absolute_cb_id: int = 0
    harq_id: int = 0


@dataclass(frozen=True)
class Completion:
    cookie: int
    status: Status
    payload: bytes = b""
    output_length: int = 0
    crc_result: int = 0
    actual_iterations: int = 0
    error_code: int = 0
    error_message: str = ""


def _check_uint(name: str, value: int, bits: int) -> None:
    if not isinstance(value, int) or not 0 <= value < (1 << bits):
        raise ValueError(f"{name} out of range")


def _check_address(name: str, value: int, length: int) -> None:
    _check_uint(name, value, 64)
    if value % ADDRESS_ALIGNMENT or (length and value == 0):
        raise ValueError(f"{name} must be {ADDRESS_ALIGNMENT}-byte aligned and nonzero for a buffer")


def pack_operation(operation: Operation, *, src_addr: int = 0, dst_addr: int | None = None) -> bytes:
    if not isinstance(operation.op_type, OpType):
        raise ValueError("invalid operation type")
    if not 1 <= operation.q_m <= 8:
        raise ValueError("invalid modulation order")
    if not 0 <= operation.rv <= 3:
        raise ValueError("invalid redundancy version")
    src_len = len(operation.payload)
    dst = operation.dst_addr if dst_addr is None else dst_addr
    if operation.e <= 0:
        raise ValueError("E must be positive")
    dst_len = ((operation.z * {1: 22, 2: 10}[operation.bg] - operation.n_filler + 7) // 8
               if operation.op_type == OpType.LDPC_DECODE else (operation.e + 7) // 8)
    if src_len > MAX_BUFFER_BYTES or dst_len > MAX_BUFFER_BYTES:
        raise ValueError("buffer length exceeds ABI maximum")
    _check_uint("cookie", operation.cookie, 64)
    _check_address("src_addr", src_addr, src_len)
    _check_address("dst_addr", dst, dst_len)
    _check_uint("flags", operation.flags, 8)
    if operation.flags & ~(HARQ_COMBINE_IN | HARQ_CONTEXT_CLEAR):
        raise ValueError("invalid flags")
    _check_uint("bg", operation.bg, 8)
    _check_uint("z", operation.z, 16)
    _check_uint("rv", operation.rv, 8)
    _check_uint("e", operation.e, 32)
    _check_uint("ncb", operation.ncb, 32)
    _check_uint("n_filler", operation.n_filler, 16)
    _check_uint("q_m", operation.q_m, 8)
    _check_uint("cb_index", operation.cb_index, 16)
    _check_uint("crc_request", int(operation.crc_request), 8)
    _check_uint("iteration_limit", operation.iteration_limit, 16)
    _check_uint("absolute_cb_id", operation.absolute_cb_id, 64)
    _check_uint("harq_id", operation.harq_id or operation.harq_context, 64)
    if operation.q_m == 0 or not isinstance(operation.cb_mode, CodeBlockMode):
        raise ValueError("invalid modulation order or CB/TB mode")
    if operation.op_type == OpType.LDPC_DECODE and operation.cb_mode != CodeBlockMode.CB:
        raise ValueError("decoder supports CB mode only")
    if operation.ncb <= 0 or operation.ncb > ({1: 66, 2: 52}[operation.bg] * operation.z):
        raise ValueError("invalid Ncb")
    if operation.n_filler > operation.ncb or operation.n_filler > ({1: 22, 2: 10}[operation.bg] * operation.z):
        raise ValueError("invalid filler")
    if operation.e % operation.q_m or operation.e > MAX_BUFFER_BYTES * 8:
        raise ValueError("invalid filler or E")
    if operation.crc_request not in (0, 1, 2, 4) or operation.early_stop not in (False, True):
        raise ValueError("invalid CRC or early-stop")
    expected_source = (operation.e if operation.op_type == OpType.LDPC_DECODE
                       else (operation.z * {1: 22, 2: 10}[operation.bg] - operation.n_filler + 7) // 8)
    if src_len != expected_source:
        raise ValueError("invalid payload length")
    return _DESC.pack(DESCRIPTOR_MAGIC, PROTOCOL_VERSION, int(operation.op_type), operation.flags,
                      operation.cookie, src_addr, dst, src_len, dst_len, operation.bg,
                      operation.z, operation.rv, operation.e, operation.ncb, operation.n_filler,
                      operation.q_m, 0, int(operation.cb_mode), operation.cb_index,
                      int(operation.crc_request), operation.iteration_limit,
                      int(operation.early_stop), 0, operation.absolute_cb_id,
                      operation.harq_id or operation.harq_context)


def unpack_descriptor(data: bytes) -> dict:
    if len(data) != DESCRIPTOR_BYTES:
        raise ValueError("descriptor must be exactly 128 bytes")
    values = _DESC.unpack(data)
    (magic, version, op_type, flags, cookie, src, dst, src_len, dst_len, bg, z, rv,
     e, ncb, filler, q_m, reserved_mode, mode, cb_index, crc, iterations, early,
     reserved_early,
     absolute_cb_id, harq_id) = values
    if (magic != DESCRIPTOR_MAGIC or version != PROTOCOL_VERSION or reserved_mode or
            reserved_early or any(data[80:])):
        raise ValueError("unsupported descriptor or nonzero reserved field")
    if bg not in (1, 2) or rv > 3 or z == 0 or q_m not in range(1, 9):
        raise ValueError("invalid LDPC field")
    if (mode not in (0, 1) or flags & ~(HARQ_COMBINE_IN | HARQ_CONTEXT_CLEAR) or
            crc not in (0, 1, 2, 4) or early not in (0, 1) or
            (op_type == OpType.LDPC_DECODE and mode != CodeBlockMode.CB)):
        raise ValueError("invalid descriptor field")
    if e == 0:
        raise ValueError("E must be positive")
    k = {1: 22, 2: 10}[bg] * z
    input_length = (k - filler + 7) // 8
    output_length = (k - filler + 7) // 8 if op_type == OpType.LDPC_DECODE else (e + 7) // 8
    if src_len != (e if op_type == OpType.LDPC_DECODE else input_length):
        raise ValueError("invalid source length")
    if dst_len != output_length:
        raise ValueError("invalid destination length")
    _check_address("src_addr", src, src_len)
    _check_address("dst_addr", dst, dst_len)
    if (ncb <= 0 or ncb > ({1: 66, 2: 52}[bg] * z) or filler > k or filler > ncb or
            e % q_m or max(src_len, dst_len) > MAX_BUFFER_BYTES):
        raise ValueError("invalid descriptor length")
    try:
        op = OpType(op_type)
    except ValueError as exc:
        raise ValueError("unsupported operation type") from exc
    return {"op_type": op, "flags": flags, "cookie": cookie, "src_addr": src,
            "dst_addr": dst, "src_length": src_len, "dst_length": dst_len,
            "bg": bg, "z": z, "rv": rv, "e": e, "ncb": ncb, "n_filler": filler,
            "q_m": q_m, "cb_mode": CodeBlockMode(mode), "cb_index": cb_index,
            "crc_request": crc, "iteration_limit": iterations, "early_stop": bool(early),
            "absolute_cb_id": absolute_cb_id, "harq_id": harq_id}


def pack_completion(completion: Completion) -> bytes:
    if not isinstance(completion.status, Status):
        raise ValueError("invalid completion status")
    if completion.output_length > MAX_BUFFER_BYTES:
        raise ValueError("invalid output length")
    message = completion.error_message.encode("ascii")
    if len(message) > 32:
        raise ValueError("error message exceeds 32 bytes")
    _check_uint("cookie", completion.cookie, 64)
    _check_uint("crc_result", completion.crc_result, 8)
    _check_uint("actual_iterations", completion.actual_iterations, 16)
    _check_uint("error_code", completion.error_code, 16)
    return _COMP.pack(DESCRIPTOR_MAGIC, PROTOCOL_VERSION, int(completion.status), 0,
                      completion.cookie, completion.output_length, completion.crc_result,
                      completion.actual_iterations, completion.error_code,
                      message.ljust(32, b"\0"))


def unpack_completion(data: bytes) -> dict:
    if len(data) != COMPLETION_BYTES:
        raise ValueError("completion must be exactly 64 bytes")
    magic, version, status, reserved, cookie, output_len, crc, actual, error, message = _COMP.unpack(data)
    if magic != DESCRIPTOR_MAGIC or version != PROTOCOL_VERSION or reserved:
        raise ValueError("unsupported completion or nonzero reserved field")
    try:
        result = Status(status)
    except ValueError as exc:
        raise ValueError("invalid completion status") from exc
    if output_len > MAX_BUFFER_BYTES:
        raise ValueError("invalid output length")
    return {"status": result, "cookie": cookie, "output_length": output_len,
            "crc_result": crc, "actual_iterations": actual, "error_code": error,
            "error_message": message.rstrip(b"\0").decode("ascii")}
