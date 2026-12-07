#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Generate bit-exact 3GPP TS 38.212 NR LDPC encode-chain & AWGN decode-chain golden vectors.

Uses:
  - software/nr_ldpc.py    (3GPP TS 38.212 encoder, CRC-24B, rate matcher, bit interleaver)
  - software/bler_sim.py   (frozen 8/10/8 NMS alpha=0.75 layered decoder + rate dematcher)

Generates:
  - hardware/ms1768-a10/pcie_fec/tb/ldpc_golden_vectors.svh + tb/vectors/*.hex (for RTL simulation)
  - hardware/ms1768-a10/host/a10_fec_golden.h                                  (for Linux host DMA test)

Covers:
  - 11 encode cases: 7 raw shortened-encoder cases + 4 full-chain cases (CRC-24B + filler + RM + interleave)
  - 5 AWGN decode cases: 4 multi-iteration converging noisy cases (BG1/BG2, CHECK/DROP/NONE) + 1 low-SNR DECODE_FAILED case
"""
from __future__ import annotations
import sys
import zlib
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO_ROOT / "software"))

import nr_ldpc  # type: ignore
import bler_sim  # type: ignore

# Encode tuple: (name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb_override, seed)
ENC_CASES = [
    # 7 raw shortened-encoder cases (RM bypass)
    ("bg1_z2",                    1,   2, 0, 1,   0, 0,   132, 0, 0x1002A10F),
    ("bg2_z2",                    2,   2, 0, 1,   0, 0,   100, 0, 0x2002A10F),
    ("bg1_z15",                   1,  15, 0, 1,   0, 0,   990, 0, 0x1015A10F),
    ("bg2_z15",                   2,  15, 0, 1,   0, 0,   750, 0, 0x2015A10F),
    ("bg1_z352",                  1, 352, 0, 1,   0, 0, 23232, 0, 0x1352A10F),
    ("bg1_z384",                  1, 384, 0, 1,   0, 0, 25344, 0, 0x1384A10F),
    ("bg2_z384",                  2, 384, 0, 1,   0, 0, 19200, 0, 0x2384A10F),
    # 4 full-chain 3GPP TS 38.212 cases (CRC-24B + filler + LDPC + RateMatch + Interleave)
    ("bg1_z384_rv0_qm6_crc",      1, 384, 0, 6,   0, 1, 25344, 0, 0x5184C601),
    ("bg1_z384_rv3_qm8_fill_crc", 1, 384, 3, 8, 100, 1, 25344, 0, 0x5184C802),
    ("bg1_z352_rv2_qm6_fill_crc", 1, 352, 2, 6, 120, 1, 18000, 0, 0x5152C603),
    ("bg2_z384_rv1_qm4_fill_crc", 2, 384, 1, 4,  80, 1, 19200, 0, 0x5284C404),
]

# Decode tuple:
#   (name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb_override,
#    iter_limit, early_stop, eb_n0_db, expect_converged, seed)
# crc_req: 0=NONE, 2=CHECK_24B, 4=DROP_24B
DEC_CASES = [
    ("dec_bg1_z64_r050_crc",   1,  64, 0, 2,  0, 2,  2816, 0, 12, 1,  2.2, True,  0xD1064001),
    ("dec_bg1_z384_r067_crc",  1, 384, 0, 4,  0, 2, 12672, 0, 12, 1,  2.4, True,  0xD1384002),
    ("dec_bg1_z384_r033_full", 1, 384, 0, 2,  0, 0, 25344, 0, 12, 1,  1.2, True,  0xD1384003),
    ("dec_bg2_z384_r020_crc",  2, 384, 0, 2, 64, 4, 19200, 0, 12, 1,  1.2, True,  0xD2384004),
    ("dec_bg1_z64_fail",       1,  64, 0, 2,  0, 2,  2816, 0,  6, 1, -2.5, False, 0xD1064005),
]

# HARQ IR RV0 (fails alone -> writes DDR4) + RV2 (reads DDR4 + combines -> PASSES bit-exact!)
# Tuple: (name, bg, z, rv0, rv2, q_m, n_filler, crc_req, e_bits, iter_limit, eb_n0_db, seed)
HARQ_CASES = [
    ("harq_bg1_z64_ir",  1,  64, 0, 2, 2, 0, 2,  2816, 10, -0.5, 0x4A206401),
    ("harq_bg1_z384_ir", 1, 384, 0, 2, 4, 0, 2, 12672, 10,  0.5, 0x4A238402),
]


def lcg_bytes(seed: int, nbytes: int, nbits: int) -> bytes:
    """Deterministic LCG payload with unused trailing LSBs of final partial byte masked to 0."""
    s = seed & 0xFFFFFFFF
    out = bytearray(nbytes)
    for i in range(nbytes):
        s = (s * 1664525 + 1013904223) & 0xFFFFFFFF
        out[i] = (s >> 16) & 0xFF
    rem = nbits % 8
    if rem != 0:
        mask = (0xFF << (8 - rem)) & 0xFF
        out[-1] &= mask
    return bytes(out)


def encode_case(bg: int, z: int, rv: int, q_m: int, n_filler: int,
                crc_req: int, e_bits: int, ncb_override: int, seed: int):
    kb = 22 if bg == 1 else 10
    n_short = 66 if bg == 1 else 50
    k_bits = kb * z
    ncb = ncb_override if ncb_override > 0 else (n_short * z)
    kp_bits = k_bits - n_filler
    p_bits = (kp_bits - 24) if crc_req == 1 else kp_bits
    assert p_bits >= 0
    src_len = (p_bits + 7) // 8
    dst_len = (e_bits + 7) // 8

    in_bytes = lcg_bytes(seed, src_len, p_bits)
    payload_bits = nr_ldpc.bytes_to_bits(in_bytes, p_bits)
    info_bits = nr_ldpc.attach_crc(payload_bits, "24B") if crc_req == 1 else payload_bits
    assert len(info_bits) == kp_bits
    block = info_bits + [None] * n_filler
    assert len(block) == k_bits

    full_cw = nr_ldpc.encode_code_block(block, bg, z)
    syn = nr_ldpc.syndrome(full_cw, bg, z)
    assert not any(syn), f"Syndrome non-zero for BG{bg} Z={z}"
    punctured = nr_ldpc.puncture_systematic(full_cw, z)
    assert len(punctured) == n_short * z

    rm_bits = nr_ldpc.rate_match(punctured, e_bits, rv, bg, z, q_m, ncb)
    assert len(rm_bits) == e_bits
    out_bytes = nr_ldpc.bits_to_bytes(rm_bits)
    assert len(out_bytes) == dst_len
    return in_bytes, out_bytes, p_bits, ncb


def decode_case(name: str, bg: int, z: int, rv: int, q_m: int, n_filler: int,
                crc_req: int, e_bits: int, ncb_override: int,
                iter_limit: int, early_stop: int, eb_n0_db: float,
                expect_converged: bool, seed: int):
    kb = 22 if bg == 1 else 10
    n_short = 66 if bg == 1 else 50
    k_bits = kb * z
    ncb = ncb_override if ncb_override > 0 else (n_short * z)
    kp_bits = k_bits - n_filler
    use_crc = crc_req in (2, 4)
    payload_bits_len = (kp_bits - 24) if use_crc else kp_bits
    out_bits_len = (kp_bits - 24) if crc_req == 4 else kp_bits
    dst_len = (out_bits_len + 7) // 8

    # Generate valid codeword
    payload_bytes = lcg_bytes(seed, (payload_bits_len + 7) // 8, payload_bits_len)
    payload_bits = nr_ldpc.bytes_to_bits(payload_bytes, payload_bits_len)
    sys_bits = nr_ldpc.attach_crc(payload_bits, "24B") if use_crc else payload_bits
    assert len(sys_bits) == kp_bits
    block = sys_bits + [None] * n_filler
    full_cw = nr_ldpc.encode_code_block(block, bg, z)
    punctured = nr_ldpc.puncture_systematic(full_cw, z)
    tx_bits = np.asarray(nr_ldpc.rate_match(punctured, e_bits, rv, bg, z, q_m, ncb), dtype=np.uint8)

    # Frozen RTL fixed-point profile: W_ch=8, W_v=10, W_c=8, NMS alpha=0.75
    cfg = bler_sim.DecoderConfig(
        name="rtl_8_10_8_nms075",
        mode="fixed",
        w_ch=8,
        w_v=10,
        w_c=8,
        algorithm="nms",
        alpha=0.75,
        llr_scale=2.0,
        max_iter=iter_limit,
        early_stop=bool(early_stop),
        crc24b_check=use_crc,
    )

    code_rate = kp_bits / float(e_bits)
    rng = np.random.default_rng(seed)
    float_llrs = bler_sim.awgn_llr_channel(tx_bits[None, :], eb_n0_db, code_rate, rng)
    q_llrs = bler_sim.quantize_llrs(float_llrs, cfg)  # shape (1, E), int32 in [-127, +127]
    # Count raw channel hard-bit flips to prove noisy AWGN input
    raw_flips = int(np.sum((q_llrs[0] < 0) != (tx_bits == 1)))

    # Dematch & decode with active-row truncation matching nr_rate_dematcher + nr_ldpc_decoder_full
    cb_llrs = bler_sim.rate_dematch_batch(
        q_llrs, bg=bg, z=z, rv=rv, modulation_order=q_m,
        n_cb=ncb, n_filler=n_filler, sat_limit=cfg.ch_max,
    )
    res = bler_sim.decode_batch(
        cb_llrs, bg=bg, z=z, config=cfg, n_filler=n_filler,
        truncate_unreceived_rows=True,
    )

    converged = bool(res.converged[0])
    actual_iters = int(res.iterations[0])
    syn_w = int(res.syndrome_weight[0])
    crc_ok = bool(res.crc_pass[0]) if res.crc_pass is not None else False
    dec_bits = res.bits[0].tolist()

    assert converged == expect_converged, (
        f"{name}: expected converged={expect_converged}, got {converged} "
        f"(iters={actual_iters}, syn={syn_w}, flips={raw_flips})"
    )
    if expect_converged:
        assert dec_bits == sys_bits, f"{name}: decoded bits mismatch transmitted bits!"
        assert actual_iters >= 2, f"{name}: expected multi-iter convergence (>=2), got {actual_iters} (adjust eb_n0_db)"
        if use_crc:
            assert crc_ok, f"{name}: expected CRC pass!"
    else:
        assert actual_iters == iter_limit, f"{name}: expected actual_iters=={iter_limit}, got {actual_iters}"

    # Convert signed int8 LLRs to unsigned byte stream
    llr_bytes = bytes((int(v) & 0xFF) for v in q_llrs[0].tolist())
    assert len(llr_bytes) == e_bits

    exp_out_bits = sys_bits[:out_bits_len]
    exp_out_bytes = nr_ldpc.bits_to_bytes(exp_out_bits)
    assert len(exp_out_bytes) == dst_len

    exp_status = 0 if converged else 6  # FEC_STATUS_OK / FEC_STATUS_DECODE_FAILED
    exp_output_len = dst_len if converged else 0
    exp_crc_res = (1 if crc_ok else 2) if use_crc else 0

    return (
        llr_bytes, exp_out_bytes, out_bits_len, ncb,
        exp_status, exp_output_len, exp_crc_res, actual_iters, raw_flips,
    )


def harq_ir_case(name: str, bg: int, z: int, rv0: int, rv2: int, q_m: int,
                 n_filler: int, crc_req: int, e_bits: int, iter_limit: int,
                 eb_n0_db: float, seed: int):
    kb = 22 if bg == 1 else 10
    n_short = 66 if bg == 1 else 50
    k_bits = kb * z
    ncb = n_short * z
    kp_bits = k_bits - n_filler
    use_crc = crc_req in (2, 4)
    payload_bits_len = (kp_bits - 24) if use_crc else kp_bits
    out_bits_len = (kp_bits - 24) if crc_req == 4 else kp_bits
    dst_len = (out_bits_len + 7) // 8

    payload_bytes = lcg_bytes(seed, (payload_bits_len + 7) // 8, payload_bits_len)
    payload_bits = nr_ldpc.bytes_to_bits(payload_bytes, payload_bits_len)
    sys_bits = nr_ldpc.attach_crc(payload_bits, "24B") if use_crc else payload_bits
    block = sys_bits + [None] * n_filler
    full_cw = nr_ldpc.encode_code_block(block, bg, z)
    punctured = nr_ldpc.puncture_systematic(full_cw, z)

    tx_rv0 = np.asarray(nr_ldpc.rate_match(punctured, e_bits, rv0, bg, z, q_m, ncb), dtype=np.uint8)
    tx_rv2 = np.asarray(nr_ldpc.rate_match(punctured, e_bits, rv2, bg, z, q_m, ncb), dtype=np.uint8)

    cfg = bler_sim.DecoderConfig(
        name="rtl_8_10_8_nms075",
        mode="fixed",
        w_ch=8,
        w_v=10,
        w_c=8,
        algorithm="nms",
        alpha=0.75,
        llr_scale=2.0,
        max_iter=iter_limit,
        early_stop=True,
        crc24b_check=use_crc,
    )

    code_rate = kp_bits / float(e_bits)
    rng = np.random.default_rng(seed)
    q_rv0 = bler_sim.quantize_llrs(bler_sim.awgn_llr_channel(tx_rv0[None, :], eb_n0_db, code_rate, rng), cfg)
    q_rv2 = bler_sim.quantize_llrs(bler_sim.awgn_llr_channel(tx_rv2[None, :], eb_n0_db, code_rate, rng), cfg)

    # 1. RV0 alone MUST fail to converge
    cb0 = bler_sim.rate_dematch_batch(
        q_rv0, bg=bg, z=z, rv=rv0, modulation_order=q_m,
        n_cb=ncb, n_filler=n_filler, sat_limit=cfg.ch_max,
    )
    res0 = bler_sim.decode_batch(cb0, bg=bg, z=z, config=cfg, n_filler=n_filler, truncate_unreceived_rows=True)
    assert not bool(res0.converged[0]), f"{name}: RV0 unexpectedly converged (lower eb_n0_db)!"
    rv0_iters = int(res0.iterations[0])
    rv0_crc_res = (1 if bool(res0.crc_pass[0]) else 2) if use_crc else 0

    # 2. RV2 alone (sanity check) and RV0+RV2 combined (exact sat8 matching nr_rate_dematcher + harq_ddr4_mgr)
    cb2_only = bler_sim.rate_dematch_batch(
        q_rv2, bg=bg, z=z, rv=rv2, modulation_order=q_m,
        n_cb=ncb, n_filler=n_filler, sat_limit=cfg.ch_max,
    )
    cb_comb = np.clip(cb0.astype(np.int32) + cb2_only.astype(np.int32), -cfg.ch_max, cfg.ch_max)
    if n_filler:
        filler_start = (nr_ldpc.SYSTEMATIC_COLUMNS[bg] - 2) * z - n_filler
        cb_comb[:, filler_start:filler_start + n_filler] = cfg.ch_max
    res_comb = bler_sim.decode_batch(cb_comb, bg=bg, z=z, config=cfg, n_filler=n_filler, truncate_unreceived_rows=True)
    assert bool(res_comb.converged[0]), f"{name}: RV0+RV2 combined FAILED to converge (raise eb_n0_db)!"
    assert res_comb.bits[0].tolist() == sys_bits, f"{name}: combined decoded bits mismatch!"
    comb_iters = int(res_comb.iterations[0])
    comb_crc_res = (1 if bool(res_comb.crc_pass[0]) else 2) if use_crc else 0

    rv0_bytes = bytes((int(v) & 0xFF) for v in q_rv0[0].tolist())
    rv2_bytes = bytes((int(v) & 0xFF) for v in q_rv2[0].tolist())
    out_bytes = nr_ldpc.bits_to_bytes(sys_bits[:out_bits_len])
    assert len(out_bytes) == dst_len
    return rv0_bytes, rv2_bytes, out_bytes, out_bits_len, ncb, rv0_iters, rv0_crc_res, comb_iters, comb_crc_res


def fmt_c_array(name: str, data: bytes) -> str:
    lines = [f"static const uint8_t {name}[{len(data)}] = {{"]
    for i in range(0, len(data), 16):
        chunk = ", ".join(f"0x{b:02x}" for b in data[i:i + 16])
        lines.append(f"    {chunk},")
    lines.append("};")
    return "\n".join(lines)


def main() -> None:
    tb_dir = Path(__file__).resolve().parent
    host_dir = REPO_ROOT / "hardware" / "ms1768-a10" / "host"
    vec_dir = tb_dir / "vectors"
    vec_dir.mkdir(exist_ok=True)

    enc_results = []
    print("=== ENCODE GOLDEN VECTORS ===")
    for name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb_ov, seed in ENC_CASES:
        in_b, out_b, p_bits, ncb = encode_case(bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb_ov, seed)
        crc_in = zlib.crc32(in_b) & 0xFFFFFFFF
        crc_out = zlib.crc32(out_b) & 0xFFFFFFFF
        enc_results.append((name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb, p_bits, in_b, out_b, crc_in, crc_out))
        print(f"{name:27s} BG{bg} Z={z:3d} RV={rv} qm={q_m} fill={n_filler:3d} crc={crc_req} "
              f"in={len(in_b):4d}B out={len(out_b):4d}B crc_out=0x{crc_out:08x}")

    dec_results = []
    print("\n=== AWGN DECODE GOLDEN VECTORS (8/10/8 NMS 0.75) ===")
    for (name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb_ov,
         iter_limit, early_stop, eb_n0_db, exp_conv, seed) in DEC_CASES:
        (llr_b, out_b, out_bits, ncb, exp_status, exp_out_len,
         exp_crc_res, act_iters, raw_flips) = decode_case(
            name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb_ov,
            iter_limit, early_stop, eb_n0_db, exp_conv, seed,
        )
        crc_out = zlib.crc32(out_b) & 0xFFFFFFFF
        dec_results.append((
            name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb,
            iter_limit, early_stop, out_bits, llr_b, out_b,
            exp_status, exp_out_len, exp_crc_res, act_iters, crc_out,
        ))
        print(f"{name:27s} BG{bg} Z={z:3d} RV={rv} qm={q_m} fill={n_filler:2d} crc={crc_req} "
              f"in={len(llr_b):5d}B dst={len(out_b):4d}B flips={raw_flips:4d} "
              f"status={exp_status} iters={act_iters:2d}/{iter_limit:2d} crc_res={exp_crc_res} "
              f"crc_out=0x{crc_out:08x}")

    harq_results = []
    print("\n=== AWGN HARQ IR RV0(FAIL)->DDR4->RV2(PASS) GOLDEN VECTORS ===")
    for name, bg, z, rv0, rv2, q_m, n_filler, crc_req, e_bits, iter_limit, eb_n0_db, seed in HARQ_CASES:
        (rv0_b, rv2_b, out_b, out_bits, ncb,
         rv0_iters, rv0_crc_res, comb_iters, comb_crc_res) = harq_ir_case(
            name, bg, z, rv0, rv2, q_m, n_filler, crc_req, e_bits, iter_limit, eb_n0_db, seed
        )
        crc_out = zlib.crc32(out_b) & 0xFFFFFFFF
        harq_results.append((
            name, bg, z, rv0, rv2, q_m, n_filler, crc_req, e_bits, ncb, iter_limit,
            out_bits, rv0_b, rv2_b, out_b, rv0_iters, rv0_crc_res, comb_iters, comb_crc_res, crc_out,
        ))
        print(f"{name:27s} BG{bg} Z={z:3d} RV{rv0}->RV{rv2} qm={q_m} E={e_bits:5d} Ncb={ncb:5d} "
              f"RV0=FAIL({rv0_iters}/{iter_limit}) RV0+RV2=PASS({comb_iters}/{iter_limit}, crc={comb_crc_res}) "
              f"crc_out=0x{crc_out:08x}")

    svh_lines = [
        "// Auto-generated by tb/gen_golden_vectors.py from software/nr_ldpc.py & software/bler_sim.py",
        "// DO NOT EDIT BY HAND.",
        f"localparam int NUM_GOLDEN_CASES      = {len(enc_results)};",
        f"localparam int NUM_DEC_GOLDEN_CASES  = {len(dec_results)};",
        f"localparam int NUM_HARQ_GOLDEN_CASES = {len(harq_results)};",
    ]
    for idx, (name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb, p_bits, in_b, out_b, crc_in, crc_out) in enumerate(enc_results):
        with open(vec_dir / f"{name}_in.hex", "w", encoding="utf-8", newline="\n") as fh:
            fh.write("\n".join(f"{b:02x}" for b in in_b) + "\n")
        with open(vec_dir / f"{name}_out.hex", "w", encoding="utf-8", newline="\n") as fh:
            fh.write("\n".join(f"{b:02x}" for b in out_b) + "\n")
        svh_lines.append(
            f"// Enc {idx:2d}: {name} BG{bg} Z={z} RV={rv} qm={q_m} fill={n_filler} crc={crc_req} "
            f"src={len(in_b)}B dst={len(out_b)}B E={e_bits} Ncb={ncb} crc_out=0x{crc_out:08x}"
        )

    for idx, (name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb,
              iter_limit, early_stop, out_bits, llr_b, out_b,
              exp_status, exp_out_len, exp_crc_res, act_iters, crc_out) in enumerate(dec_results):
        with open(vec_dir / f"{name}_in.hex", "w", encoding="utf-8", newline="\n") as fh:
            fh.write("\n".join(f"{b:02x}" for b in llr_b) + "\n")
        with open(vec_dir / f"{name}_out.hex", "w", encoding="utf-8", newline="\n") as fh:
            fh.write("\n".join(f"{b:02x}" for b in out_b) + "\n")
        svh_lines.append(
            f"// Dec {idx:2d}: {name} BG{bg} Z={z} RV={rv} qm={q_m} fill={n_filler} crc={crc_req} "
            f"src={len(llr_b)}B dst={len(out_b)}B E={e_bits} Ncb={ncb} iter={act_iters}/{iter_limit} "
            f"status={exp_status} crc_res={exp_crc_res} crc_out=0x{crc_out:08x}"
        )

    for idx, (name, bg, z, rv0, rv2, q_m, n_filler, crc_req, e_bits, ncb, iter_limit,
              out_bits, rv0_b, rv2_b, out_b, rv0_iters, rv0_crc_res, comb_iters, comb_crc_res, crc_out) in enumerate(harq_results):
        with open(vec_dir / f"{name}_rv0.hex", "w", encoding="utf-8", newline="\n") as fh:
            fh.write("\n".join(f"{b:02x}" for b in rv0_b) + "\n")
        with open(vec_dir / f"{name}_rv2.hex", "w", encoding="utf-8", newline="\n") as fh:
            fh.write("\n".join(f"{b:02x}" for b in rv2_b) + "\n")
        with open(vec_dir / f"{name}_out.hex", "w", encoding="utf-8", newline="\n") as fh:
            fh.write("\n".join(f"{b:02x}" for b in out_b) + "\n")
        svh_lines.append(
            f"// HARQ {idx:2d}: {name} BG{bg} Z={z} RV{rv0}->RV{rv2} qm={q_m} E={e_bits} Ncb={ncb} "
            f"rv0_it={rv0_iters} comb_it={comb_iters} crc_out=0x{crc_out:08x}"
        )

    with open(tb_dir / "ldpc_golden_vectors.svh", "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(svh_lines) + "\n")

    c_lines = [
        "// Auto-generated by pcie_fec/tb/gen_golden_vectors.py from software/nr_ldpc.py & software/bler_sim.py.",
        "// Full bit-exact 3GPP TS 38.212 NR LDPC encode-chain & AWGN decode-chain golden vectors.",
        "#ifndef A10_FEC_GOLDEN_H",
        "#define A10_FEC_GOLDEN_H",
        "",
        "#include <stdint.h>",
        "",
        "struct a10_ldpc_golden_case {",
        "    const char    *name;",
        "    uint8_t        bg;",
        "    uint16_t       z;",
        "    uint8_t        rv;",
        "    uint8_t        q_m;",
        "    uint16_t       n_filler;",
        "    uint8_t        crc_req;",
        "    uint32_t       e_bits;",
        "    uint32_t       ncb;",
        "    uint32_t       info_bits;",
        "    uint32_t       src_len;",
        "    uint32_t       dst_len;",
        "    uint32_t       crc32_out;",
        "    const uint8_t *in_bytes;",
        "    const uint8_t *out_bytes;",
        "};",
        "",
        "struct a10_ldpc_dec_golden_case {",
        "    const char    *name;",
        "    uint8_t        bg;",
        "    uint16_t       z;",
        "    uint8_t        rv;",
        "    uint8_t        q_m;",
        "    uint16_t       n_filler;",
        "    uint8_t        crc_req;",
        "    uint32_t       e_bits;",
        "    uint32_t       ncb;",
        "    uint16_t       iter_limit;",
        "    uint8_t        early_stop;",
        "    uint32_t       out_bits;",
        "    uint32_t       src_len;",
        "    uint32_t       dst_len;",
        "    uint8_t        exp_status;",
        "    uint32_t       exp_output_len;",
        "    uint8_t        exp_crc_result;",
        "    uint16_t       exp_actual_iters;",
        "    uint32_t       crc32_out;",
        "    const uint8_t *in_llrs;",
        "    const uint8_t *out_bytes;",
        "};",
        "",
        "struct a10_ldpc_harq_golden_case {",
        "    const char    *name;",
        "    uint8_t        bg;",
        "    uint16_t       z;",
        "    uint8_t        rv0;",
        "    uint8_t        rv2;",
        "    uint8_t        q_m;",
        "    uint16_t       n_filler;",
        "    uint8_t        crc_req;",
        "    uint32_t       e_bits;",
        "    uint32_t       ncb;",
        "    uint16_t       iter_limit;",
        "    uint32_t       out_bits;",
        "    uint32_t       src_len;",
        "    uint32_t       dst_len;",
        "    uint16_t       exp_rv0_iters;",
        "    uint8_t        exp_rv0_crc_res;",
        "    uint16_t       exp_comb_iters;",
        "    uint8_t        exp_comb_crc_res;",
        "    uint32_t       crc32_out;",
        "    const uint8_t *rv0_llrs;",
        "    const uint8_t *rv2_llrs;",
        "    const uint8_t *out_bytes;",
        "};",
        "",
    ]
    for name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb, p_bits, in_b, out_b, crc_in, crc_out in enc_results:
        c_lines.append(fmt_c_array(f"g_{name}_in", in_b))
        c_lines.append(fmt_c_array(f"g_{name}_out", out_b))
        c_lines.append("")

    for (name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb,
         iter_limit, early_stop, out_bits, llr_b, out_b,
         exp_status, exp_out_len, exp_crc_res, act_iters, crc_out) in dec_results:
        c_lines.append(fmt_c_array(f"g_{name}_in", llr_b))
        c_lines.append(fmt_c_array(f"g_{name}_out", out_b))
        c_lines.append("")

    c_lines.append(f"#define A10_NUM_GOLDEN_CASES {len(enc_results)}u")
    c_lines.append("#define A10_GOLDEN_IDX_BG1_Z384_RAW   5u")
    c_lines.append("#define A10_GOLDEN_IDX_BG1_Z384_CHAIN 7u")
    c_lines.append("static const struct a10_ldpc_golden_case g_ldpc_golden_cases[A10_NUM_GOLDEN_CASES] = {")
    for name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb, p_bits, in_b, out_b, crc_in, crc_out in enc_results:
        c_lines.append(
            f'    {{"{name}", {bg}u, {z}u, {rv}u, {q_m}u, {n_filler}u, {crc_req}u, '
            f'{e_bits}u, {ncb}u, {p_bits}u, {len(in_b)}u, {len(out_b)}u, '
            f'0x{crc_out:08x}u, g_{name}_in, g_{name}_out}},'
        )
    c_lines.append("};")
    c_lines.append("")

    c_lines.append(f"#define A10_NUM_DEC_GOLDEN_CASES {len(dec_results)}u")
    c_lines.append("#define A10_DEC_GOLDEN_IDX_BG1_Z384_R067 1u")
    c_lines.append("static const struct a10_ldpc_dec_golden_case g_ldpc_dec_golden_cases[A10_NUM_DEC_GOLDEN_CASES] = {")
    for (name, bg, z, rv, q_m, n_filler, crc_req, e_bits, ncb,
         iter_limit, early_stop, out_bits, llr_b, out_b,
         exp_status, exp_out_len, exp_crc_res, act_iters, crc_out) in dec_results:
        c_lines.append(
            f'    {{"{name}", {bg}u, {z}u, {rv}u, {q_m}u, {n_filler}u, {crc_req}u, '
            f'{e_bits}u, {ncb}u, {iter_limit}u, {early_stop}u, {out_bits}u, '
            f'{len(llr_b)}u, {len(out_b)}u, {exp_status}u, {exp_out_len}u, '
            f'{exp_crc_res}u, {act_iters}u, 0x{crc_out:08x}u, g_{name}_in, g_{name}_out}},'
        )
    c_lines.append("};")
    c_lines.append("")
    for (name, bg, z, rv0, rv2, q_m, n_filler, crc_req, e_bits, ncb, iter_limit,
         out_bits, rv0_b, rv2_b, out_b, rv0_iters, rv0_crc_res, comb_iters, comb_crc_res, crc_out) in harq_results:
        c_lines.append(fmt_c_array(f"g_{name}_rv0", rv0_b))
        c_lines.append(fmt_c_array(f"g_{name}_rv2", rv2_b))
        c_lines.append(fmt_c_array(f"g_{name}_out", out_b))
        c_lines.append("")

    c_lines.append(f"#define A10_NUM_HARQ_GOLDEN_CASES {len(harq_results)}u")
    c_lines.append("static const struct a10_ldpc_harq_golden_case g_ldpc_harq_golden_cases[A10_NUM_HARQ_GOLDEN_CASES] = {")
    for (name, bg, z, rv0, rv2, q_m, n_filler, crc_req, e_bits, ncb, iter_limit,
         out_bits, rv0_b, rv2_b, out_b, rv0_iters, rv0_crc_res, comb_iters, comb_crc_res, crc_out) in harq_results:
        c_lines.append(
            f'    {{"{name}", {bg}u, {z}u, {rv0}u, {rv2}u, {q_m}u, {n_filler}u, {crc_req}u, '
            f'{e_bits}u, {ncb}u, {iter_limit}u, {out_bits}u, {len(rv0_b)}u, {len(out_b)}u, '
            f'{rv0_iters}u, {rv0_crc_res}u, {comb_iters}u, {comb_crc_res}u, 0x{crc_out:08x}u, '
            f'g_{name}_rv0, g_{name}_rv2, g_{name}_out}},'
        )
    c_lines.append("};")
    c_lines.append("")
    c_lines.append("#endif // A10_FEC_GOLDEN_H")
    with open(host_dir / "a10_fec_golden.h", "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(c_lines) + "\n")
    print(f"\nWrote {len(enc_results)} encode + {len(dec_results)} decode golden cases to "
          f"{tb_dir / 'ldpc_golden_vectors.svh'} and {host_dir / 'a10_fec_golden.h'}")


if __name__ == "__main__":
    main()
