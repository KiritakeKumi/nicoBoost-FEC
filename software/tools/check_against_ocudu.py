# SPDX-License-Identifier: GPL-3.0-only
"""Compare ``nr_ldpc`` against vectors dumped from the OCUDU software model.

Produce the vectors with ``ocudu_ldpc_vectors`` on a machine with a built
OCUDU tree, then run this against the resulting file:

    python check_against_ocudu.py vectors.txt
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import nr_ldpc as nr  # noqa: E402
import nr_ldpc_decoder as nr_decoder  # noqa: E402


def unhex(text: str, count: int) -> list[int]:
    bits = []
    for character in text:
        nibble = int(character, 16)
        bits += [(nibble >> shift) & 1 for shift in (3, 2, 1, 0)]
    if len(bits) < count:
        raise ValueError("hex string is shorter than the declared bit count")
    return bits[:count]


def parse(line: str) -> tuple[str, dict]:
    fields = line.split()
    kind, rest = fields[0], fields[1:]
    if len(rest) % 2:
        raise ValueError(f"unexpected record: {line!r}")
    record = dict(zip(rest[0::2], rest[1::2]))
    for key, value in record.items():
        if key not in ("in", "out") and not key.startswith(("in", "out", "tx")):
            record[key] = int(value)
    return kind, record


def check_encoder(record: dict) -> str | None:
    message = unhex(record["in"], record["k"])
    expected = unhex(record["out"], record["n"])
    produced = nr.puncture_systematic(nr.encode_code_block(message, record["bg"], record["z"]), record["z"])
    return compare(produced, expected)


def check_rate_matching(record: dict) -> str | None:
    bg, z, filler = record["bg"], record["z"], record["f"]
    systematic = nr.SYSTEMATIC_COLUMNS[bg] * z
    message = unhex(record["in"], systematic)
    if filler and any(message[systematic - filler:]):
        return "filler bits in the dumped message are not zero"
    # The tail of the message is filler, which rate matching has to skip.
    block = message[:systematic - filler] + [None] * filler
    codeword = nr.puncture_systematic(nr.encode_code_block(block, bg, z), z)

    produced = nr.rate_match(codeword, record["e"], record["rv"], bg, z, record["qm"],
                             limited_buffer_size=record["nref"] or None)
    return compare(produced, unhex(record["out"], record["e"]))


def check_dematching(record: dict) -> str | None:
    values = [int(value) for value in record["in"].split(",")]
    expected = [int(value) for value in record["out"].split(",")]
    n_cb = (66 if record["bg"] == 1 else 50) * record["z"]
    produced = nr_decoder.rate_dematch(values, bg=record["bg"], z=record["z"], rv=record["rv"],
                                       modulation_order=record["qm"], n_cb=n_cb,
                                       buffer_size=record["nref"] or n_cb,
                                       filler=record["f"])
    return compare(produced, expected)


def check_harq(record: dict) -> str | None:
    size = (66 if record["bg"] == 1 else 50) * record["z"]
    combined = [0] * size
    for step in range(1, record["seq"] + 1):
        values = [int(value) for value in record[f"in{step}"].split(",")]
        dematched = nr_decoder.rate_dematch(values, bg=record["bg"], z=record["z"],
                                            rv=record[f"rv{step}"], modulation_order=record["qm"],
                                            n_cb=size, buffer_size=min(record["nref"], size),
                                            filler=record["f"])
        combined = [nr_decoder._sat(a + b) for a, b in zip(combined, dematched)]
        expected = [int(value) for value in record[f"out{step}"].split(",")]
        reason = compare(combined, expected)
        if reason:
            return f"sequence {step}: {reason}"
        if step == 2:
            first = [int(value) for value in record["out1"].split(",")]
            if not any(a == 80 and b == 127 and a != b for a, b in zip(first, combined)):
                return "sequence 2 lacks identifiable positive combine saturation"
            if not any(a == -80 and b == -127 and a != b for a, b in zip(first, combined)):
                return "sequence 2 lacks identifiable negative combine saturation"
    return None


def check_decoder(record: dict) -> str | None:
    codeword = unhex(record["in"], record["n"])
    llrs = [127 if bit == 0 else -127 for bit in codeword]
    result = nr_decoder.decode(llrs, bg=record["bg"], z=record["z"], iteration_limit=10)
    if not result.converged or result.bits != unhex(record["out"], record["k"]):
        return f"converged={result.converged}, iterations={result.iterations}, decoded bits differ"
    return None


def compare(produced: list, expected: list) -> str | None:
    if len(produced) != len(expected):
        return f"length {len(produced)} != {len(expected)}"
    if produced == expected:
        return None
    first = next(index for index, (a, b) in enumerate(zip(produced, expected)) if a != b)
    differing = sum(1 for a, b in zip(produced, expected) if a != b)
    return f"first difference at bit {first}, {differing} of {len(expected)} bits differ"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("vectors", type=Path)
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()

    handlers = {"enc": check_encoder, "rm": check_rate_matching, "dm": check_dematching,
                "dec": check_decoder, "harq": check_harq}
    counts = {kind: 0 for kind in handlers}
    failures = []

    for line in args.vectors.read_text(encoding="utf-8").splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        kind, record = parse(line)
        if kind not in handlers:
            raise ValueError(f"unknown record type {kind!r}")
        counts[kind] += 1
        reason = handlers[kind](record)
        if reason:
            failures.append((kind, record, reason))
        elif args.verbose:
            print(f"ok {kind} bg{record['bg']} z{record['z']}")

    for kind, record, reason in failures[:20]:
        details = " ".join(f"{key}={record[key]}" for key in record if key not in ("in", "out"))
        print(f"MISMATCH {kind} {details}: {reason}")
    if len(failures) > 20:
        print(f"... and {len(failures) - 20} more")

    total = sum(counts.values())
    print(f"checked {counts['enc']} encoder, {counts['rm']} rate matching, "
          f"{counts['dm']} dematching, {counts['dec']} decoder and {counts['harq']} HARQ vectors, "
          f"{len(failures)} mismatches")
    return 1 if failures or total == 0 else 0


if __name__ == "__main__":
    raise SystemExit(main())
