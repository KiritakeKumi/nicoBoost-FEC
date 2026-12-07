# nicoBoost-FEC Device ABI v1 / v1.1

This is the normative queue wire format for the reviewable CB-mode FEC
revision. `software/protocol.py` is its executable serializer and
`rtl/fec_protocol.svh` repeats the byte offsets for RTL. There is no v0
compatibility format.

The CSR ABI version is a 16-bit little-endian value of 1 at device BAR CSR
offset `0x00000000`; its remaining bits are reserved and read as zero.

## Encoding

Records are fixed-size: an operation descriptor is 128 bytes and a completion
is 64 bytes. All integer fields are unsigned unless stated otherwise and are
encoded little-endian. Addresses are 64-bit physical DMA addresses and every
non-empty buffer address must be 64-byte aligned. Buffer lengths are bytes and
are at most 16 MiB. A zero length may use address zero.

The descriptor fields, in order, are: magic (`0x56463950`), ABI version (1),
operation type (encode=1, decode=2), flags, cookie, source/destination
addresses and lengths, BG, Z, RV, E, Ncb, n_filler, q_m, CB/TB mode, CB index,
CRC request, iteration limit, early-stop, absolute CB id and HARQ identity.
The exact offsets are the constants in the RTL header. `harq_context` from the
prototype is represented by `harq_id`.

`q_m` is 1..8 (BPSK is 1), RV is 0..3, and CRC requests are NONE, ATTACH_24B,
CHECK_24B or DROP_24B. The encoder may use TB or CB mode; the decoder accepts
CB mode only. `n_filler <= Ncb`; E is the encoded output length in **bits** (as
in bbdev), while source/destination lengths and completion output length are
in **bytes**. CB index and
absolute CB id identify the block, while harq_id identifies the HARQ context.
E is always positive. Decode destination length is `(K-n_filler+7)//8` and
encode destination length is `(E+7)//8`. For decode operations, source length is
exactly `E` bytes: each byte is one signed int8 LLR in two's-complement form
(`-128..127`), not a packed bit. Flags bit 0 requests HARQ combine-in
and bit 1 clears/releases that `(harq_id, absolute_cb_id)` context. With
neither bit set no context is created or changed. A clear is performed before
processing when requested and is repeated in finally, so failed operations
cannot retain a cleared or newly created context.

All reserved bytes and reserved bits must be zero. Unknown operation types,
invalid enum values, misaligned addresses, oversized lengths, invalid field
relationships, nonzero reserved data, or unsupported decoder TB mode are
rejected with `INVALID` (or `UNSUPPORTED` for a valid but unsupported op).
A decoder which does not converge returns `DECODE_FAILED`, output length zero,
and does not write its destination buffer.
The device must consume/reject the record without DMA access, deadlock, or
out-of-bounds access.

## Completion and queues

A completion returns ABI/version, cookie, status, output length, CRC result,
actual iteration count, a 16-bit error code, and up to 32 ASCII error bytes.
Completions may be out of enqueue order and are matched exclusively by cookie.
Cookie reuse is invalid while an earlier operation is outstanding. The mock
and device queue depth is reported by capability/CSR; enqueue accepts only
the available slots and returns a short count (zero is backpressure), never
partially accepts one descriptor. Dequeue returns zero until ready.

Timeout, cancellation, and reset complete each affected operation exactly once
with TIMEOUT, CANCELLED, or RESET. Partial processing is not successful and
has no committed output; a reset drains the queue before accepting requests.
