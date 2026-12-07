#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause-Open-MPI
# Apply MS1768 Arria 10 Phase 5 (5A + 5B) Upper-PHY + TB-level Batched PUSCH/PDSCH + DDR4 HARQ
# + Per-CB LDPC wrappers and liba10fec to an OCUDU 26.04.0 tree.
#
# Usage:
#   ./apply_to_ocudu.sh --ocudu-dir /path/to/ocudu [--dry-run] [--build] [--revert]
#
# Runtime environment variables (after building):
#   OCUDU_A10_BDF=0002:01:00.0   Enable Arria 10 hardware offload
#   OCUDU_A10_HARQ=1             Enable on-board 4 GiB DDR4-2133 HARQ IR (default: 1 when ready)
#   OCUDU_A10_TB_PUSCH=1         Enable TB-level 4-core batched PUSCH decoder (default: 1)
#   OCUDU_A10_TB_PDSCH=1         Enable TB-level batched PDSCH encode+RM chain (default: 1)
#   OCUDU_A10_PHASE5A=1          Enable Phase 5A fused DL Scram+QAM ci8_t modulator (default: 1 when cap present)
#   OCUDU_A10_PUSCH_DEMOD=1      Enable Phase 5B batched MIMO EQ+Demap+Descram demodulator (default: 1 when cap present)
#   OCUDU_A10_PRECODER=0         Enable Phase 5B OP=3 PDSCH precoder (default: 0, opt-in; min RE via OCUDU_A10_PRECODER_MIN_RE)
#   OCUDU_A10_DMRS_CE=0          Enable Phase 5B OP=4 DMRS Type 1 CE when !compensate_cfo (default: 0, opt-in)
#   OCUDU_A10_VERIFY=0           Optional SW cross-check (bit-exact on DL/LDPC, <=1 LSB stats on PUSCH demod)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HOST_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
OCUDU_DIR="${OCUDU_DIR:-/opt/ocudu}"
DRY_RUN=0
DO_BUILD=0
DO_REVERT=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        --ocudu-dir)
            OCUDU_DIR="$2"
            shift 2
            ;;
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        --build)
            DO_BUILD=1
            shift
            ;;
        --revert)
            DO_REVERT=1
            shift
            ;;
        -h|--help)
            sed -n '2,20p' "$0"
            exit 0
            ;;
        *)
            echo "ERROR: unknown argument: $1" >&2
            exit 1
            ;;
    esac
done

CC_DIR="${OCUDU_DIR}/lib/phy/upper/channel_coding"
LDPC_DIR="${CC_DIR}/ldpc"
LDPC_CMAKE="${LDPC_DIR}/CMakeLists.txt"
FACTORIES_CPP="${CC_DIR}/channel_coding_factories.cpp"

PUSCH_DIR="${OCUDU_DIR}/lib/phy/upper/channel_processors/pusch"
PUSCH_CMAKE="${PUSCH_DIR}/CMakeLists.txt"
PUSCH_FACTORIES="${PUSCH_DIR}/processor_factories.cpp"
DEMOD_FACTORIES="${PUSCH_DIR}/demodulator_factories.cpp"

PDSCH_DIR="${OCUDU_DIR}/lib/phy/upper/channel_processors/pdsch"
PDSCH_CMAKE="${PDSCH_DIR}/CMakeLists.txt"
PDSCH_FACTORIES="${PDSCH_DIR}/factories.cpp"

PREC_DIR="${OCUDU_DIR}/lib/phy/generic_functions/precoding"
PREC_CMAKE="${PREC_DIR}/CMakeLists.txt"
PREC_FACTORIES="${PREC_DIR}/precoding_factories.cpp"

SIG_DIR="${OCUDU_DIR}/lib/phy/upper/signal_processors"
SIG_CMAKE="${SIG_DIR}/CMakeLists.txt"
DMRS_DIR="${SIG_DIR}/pusch"
DMRS_FACTORIES="${DMRS_DIR}/factories.cpp"

for req in "${LDPC_CMAKE}" "${FACTORIES_CPP}" \
           "${PUSCH_CMAKE}" "${PUSCH_FACTORIES}" "${DEMOD_FACTORIES}" \
           "${PDSCH_CMAKE}" "${PDSCH_FACTORIES}" \
           "${PREC_CMAKE}" "${PREC_FACTORIES}" \
           "${SIG_CMAKE}" "${DMRS_FACTORIES}" \
           "${HOST_DIR}/liba10fec.h" "${HOST_DIR}/liba10fec.c" \
           "${SCRIPT_DIR}/ldpc_encoder_a10.h" "${SCRIPT_DIR}/ldpc_encoder_a10.cpp" \
           "${SCRIPT_DIR}/ldpc_decoder_a10.h" "${SCRIPT_DIR}/ldpc_decoder_a10.cpp" \
           "${SCRIPT_DIR}/pusch_decoder_a10.h" "${SCRIPT_DIR}/pusch_decoder_a10.cpp" \
           "${SCRIPT_DIR}/pusch_demodulator_a10.h" "${SCRIPT_DIR}/pusch_demodulator_a10.cpp" \
           "${SCRIPT_DIR}/pdsch_encoder_a10.h" "${SCRIPT_DIR}/pdsch_encoder_a10.cpp" \
           "${SCRIPT_DIR}/channel_precoder_a10.h" "${SCRIPT_DIR}/channel_precoder_a10.cpp" \
           "${SCRIPT_DIR}/dmrs_pusch_estimator_a10.h" "${SCRIPT_DIR}/dmrs_pusch_estimator_a10.cpp"; do
    if [[ ! -f "${req}" ]]; then
        echo "ERROR: missing required file: ${req}" >&2
        exit 1
    fi
done

echo "Target OCUDU tree: ${OCUDU_DIR}"
echo "Source host dir  : ${HOST_DIR}"
echo "Mode             : $([[ ${DRY_RUN} -eq 1 ]] && echo DRY-RUN || echo APPLY)"

if [[ ${DO_REVERT} -eq 1 ]]; then
    echo "Reverting nicoBoost-FEC patch in ${OCUDU_DIR}..."
    for f in "${LDPC_CMAKE}" "${FACTORIES_CPP}" \
             "${PUSCH_CMAKE}" "${PUSCH_FACTORIES}" "${DEMOD_FACTORIES}" \
             "${PDSCH_CMAKE}" "${PDSCH_FACTORIES}" \
             "${PREC_CMAKE}" "${PREC_FACTORIES}" \
             "${SIG_CMAKE}" "${DMRS_FACTORIES}"; do
        if [[ -f "${f}.orig" ]]; then
            mv -f "${f}.orig" "${f}"
            echo "Restored ${f}"
        fi
    done
    rm -f "${LDPC_DIR}/liba10fec.h" "${LDPC_DIR}/liba10fec.c" \
          "${LDPC_DIR}/ldpc_encoder_a10.h" "${LDPC_DIR}/ldpc_encoder_a10.cpp" \
          "${LDPC_DIR}/ldpc_decoder_a10.h" "${LDPC_DIR}/ldpc_decoder_a10.cpp" \
          "${PUSCH_DIR}/pusch_decoder_a10.h" "${PUSCH_DIR}/pusch_decoder_a10.cpp" \
          "${PUSCH_DIR}/pusch_demodulator_a10.h" "${PUSCH_DIR}/pusch_demodulator_a10.cpp" \
          "${PDSCH_DIR}/pdsch_encoder_a10.h" "${PDSCH_DIR}/pdsch_encoder_a10.cpp" \
          "${PREC_DIR}/channel_precoder_a10.h" "${PREC_DIR}/channel_precoder_a10.cpp" \
          "${DMRS_DIR}/dmrs_pusch_estimator_a10.h" "${DMRS_DIR}/dmrs_pusch_estimator_a10.cpp"
    echo "Revert complete."
    exit 0
fi

if [[ ${DRY_RUN} -eq 1 ]]; then
    echo "[dry-run] Would copy liba10fec.{h,c} and ldpc_{encoder,decoder}_a10.{h,cpp} into ${LDPC_DIR}"
    echo "[dry-run] Would copy pusch_decoder_a10.{h,cpp} and pusch_demodulator_a10.{h,cpp} into ${PUSCH_DIR}"
    echo "[dry-run] Would copy pdsch_encoder_a10.{h,cpp} into ${PDSCH_DIR}"
    echo "[dry-run] Would copy channel_precoder_a10.{h,cpp} into ${PREC_DIR}"
    echo "[dry-run] Would copy dmrs_pusch_estimator_a10.{h,cpp} into ${DMRS_DIR}"
    echo "[dry-run] Would patch CMakeLists.txt & factories in channel_coding, pusch, pdsch, precoding, and signal_processors"
    exit 0
fi

# 1. Copy library + Phase 4/5 hardware wrappers
cp -f "${HOST_DIR}/liba10fec.h"                 "${LDPC_DIR}/liba10fec.h"
cp -f "${HOST_DIR}/liba10fec.c"                 "${LDPC_DIR}/liba10fec.c"
cp -f "${SCRIPT_DIR}/ldpc_encoder_a10.h"        "${LDPC_DIR}/ldpc_encoder_a10.h"
cp -f "${SCRIPT_DIR}/ldpc_encoder_a10.cpp"      "${LDPC_DIR}/ldpc_encoder_a10.cpp"
cp -f "${SCRIPT_DIR}/ldpc_decoder_a10.h"        "${LDPC_DIR}/ldpc_decoder_a10.h"
cp -f "${SCRIPT_DIR}/ldpc_decoder_a10.cpp"      "${LDPC_DIR}/ldpc_decoder_a10.cpp"

cp -f "${SCRIPT_DIR}/pusch_decoder_a10.h"       "${PUSCH_DIR}/pusch_decoder_a10.h"
cp -f "${SCRIPT_DIR}/pusch_decoder_a10.cpp"     "${PUSCH_DIR}/pusch_decoder_a10.cpp"
cp -f "${SCRIPT_DIR}/pusch_demodulator_a10.h"   "${PUSCH_DIR}/pusch_demodulator_a10.h"
cp -f "${SCRIPT_DIR}/pusch_demodulator_a10.cpp" "${PUSCH_DIR}/pusch_demodulator_a10.cpp"

cp -f "${SCRIPT_DIR}/pdsch_encoder_a10.h"       "${PDSCH_DIR}/pdsch_encoder_a10.h"
cp -f "${SCRIPT_DIR}/pdsch_encoder_a10.cpp"     "${PDSCH_DIR}/pdsch_encoder_a10.cpp"

cp -f "${SCRIPT_DIR}/channel_precoder_a10.h"    "${PREC_DIR}/channel_precoder_a10.h"
cp -f "${SCRIPT_DIR}/channel_precoder_a10.cpp"  "${PREC_DIR}/channel_precoder_a10.cpp"

cp -f "${SCRIPT_DIR}/dmrs_pusch_estimator_a10.h"   "${DMRS_DIR}/dmrs_pusch_estimator_a10.h"
cp -f "${SCRIPT_DIR}/dmrs_pusch_estimator_a10.cpp" "${DMRS_DIR}/dmrs_pusch_estimator_a10.cpp"

# 2. Backup originals once before patching
for f in "${LDPC_CMAKE}" "${FACTORIES_CPP}" \
         "${PUSCH_CMAKE}" "${PUSCH_FACTORIES}" "${DEMOD_FACTORIES}" \
         "${PDSCH_CMAKE}" "${PDSCH_FACTORIES}" \
         "${PREC_CMAKE}" "${PREC_FACTORIES}" \
         "${SIG_CMAKE}" "${DMRS_FACTORIES}"; do
    [[ -f "${f}.orig" ]] || cp "${f}" "${f}.orig"
done

# 3. Patch CMakeLists and factory files idempotently
python3 - "${LDPC_CMAKE}" "${FACTORIES_CPP}" \
          "${PUSCH_CMAKE}" "${PUSCH_FACTORIES}" "${DEMOD_FACTORIES}" \
          "${PDSCH_CMAKE}" "${PDSCH_FACTORIES}" \
          "${PREC_CMAKE}" "${PREC_FACTORIES}" \
          "${SIG_CMAKE}" "${DMRS_FACTORIES}" <<'PYEOF'
import pathlib
import sys

(
    ldpc_cmake,
    cc_fact,
    pusch_cmake,
    pusch_fact,
    demod_fact,
    pdsch_cmake,
    pdsch_fact,
    prec_cmake,
    prec_fact,
    sig_cmake,
    dmrs_fact,
) = [pathlib.Path(p) for p in sys.argv[1:12]]

# --- 1. Patch ldpc/CMakeLists.txt ---
txt = ldpc_cmake.read_text(encoding="utf-8")
if "ldpc_encoder_a10.cpp" not in txt:
    anchor = "ldpc_encoder_generic.cpp"
    if anchor not in txt:
        raise SystemExit(f"ERROR: anchor '{anchor}' not found in {ldpc_cmake}")
    txt = txt.replace(
        anchor,
        anchor + "\n        liba10fec.c\n        ldpc_encoder_a10.cpp\n        ldpc_decoder_a10.cpp",
        1,
    )
    txt += (
        "\n# MS1768 Arria 10 DMA FEC library (C11)\n"
        "set_source_files_properties(liba10fec.c PROPERTIES COMPILE_OPTIONS \"-std=gnu11;-Wall;-Wextra;-Werror\")\n"
    )
    ldpc_cmake.write_text(txt, encoding="utf-8")
    print(f"Patched {ldpc_cmake}")
else:
    print(f"Already patched: {ldpc_cmake}")

# --- 2. Patch channel_coding_factories.cpp ---
txt = cc_fact.read_text(encoding="utf-8")
changed = False
if '#include "ldpc/ldpc_encoder_a10.h"' not in txt:
    inc_anchor = '#include "ldpc/ldpc_encoder_generic.h"'
    if inc_anchor not in txt:
        raise SystemExit(f"ERROR: include anchor not found in {cc_fact}")
    txt = txt.replace(
        inc_anchor,
        inc_anchor + '\n#include "ldpc/ldpc_decoder_a10.h"\n#include "ldpc/ldpc_encoder_a10.h"',
        1,
    )
    changed = True

if "OCUDU_A10_BDF" not in txt:
    enc_inject = (
        '    const char* a10_bdf = std::getenv("OCUDU_A10_BDF");\n'
        '    if (encoder && a10_bdf && *a10_bdf) {\n'
        '      std::fprintf(stderr, "A10 LDPC encoder factory: selected device %s\\n", a10_bdf);\n'
        '      return create_ldpc_encoder_a10(std::move(encoder));\n'
        '    }\n'
    )
    enc_ret = "    return encoder;\n  }\n};"
    if enc_ret not in txt:
        raise SystemExit(f"ERROR: encoder factory return anchor not found in {cc_fact}")
    txt = txt.replace(enc_ret, enc_inject + enc_ret, 1)

    dec_old = """  std::unique_ptr<ldpc_decoder> create() override
  {
#ifdef __x86_64__
    bool supports_avx2   = cpu_supports_feature(cpu_feature::avx2);
    bool supports_avx512 = cpu_supports_feature(cpu_feature::avx512f) && cpu_supports_feature(cpu_feature::avx512bw);

    if (((dec_type == "avx512") || (dec_type == "auto")) && supports_avx512) {
      return std::make_unique<ldpc_decoder_avx512>(cfg.force_decoding, cfg.early_stop_syndrome);
    }
    if (((dec_type == "avx2") || (dec_type == "auto")) && supports_avx2) {
      return std::make_unique<ldpc_decoder_avx2>(cfg.force_decoding, cfg.early_stop_syndrome);
    }
#endif // __x86_64__
#ifdef __aarch64__
    bool support_neon = cpu_supports_feature(cpu_feature::neon);

    if (((dec_type == "neon") || (dec_type == "auto")) && support_neon) {
      return std::make_unique<ldpc_decoder_neon>(cfg.force_decoding, cfg.early_stop_syndrome);
    }
#endif // __aarch64__
    if ((dec_type == "auto") || (dec_type == "generic")) {
      return std::make_unique<ldpc_decoder_generic>(cfg.force_decoding, cfg.early_stop_syndrome);
    }
    return {};
  }"""

    dec_new = """  std::unique_ptr<ldpc_decoder> create() override
  {
    std::unique_ptr<ldpc_decoder> decoder;
#ifdef __x86_64__
    bool supports_avx2   = cpu_supports_feature(cpu_feature::avx2);
    bool supports_avx512 = cpu_supports_feature(cpu_feature::avx512f) && cpu_supports_feature(cpu_feature::avx512bw);

    if (((dec_type == "avx512") || (dec_type == "auto")) && supports_avx512) {
      decoder = std::make_unique<ldpc_decoder_avx512>(cfg.force_decoding, cfg.early_stop_syndrome);
    }
    if (!decoder && ((dec_type == "avx2") || (dec_type == "auto")) && supports_avx2) {
      decoder = std::make_unique<ldpc_decoder_avx2>(cfg.force_decoding, cfg.early_stop_syndrome);
    }
#endif // __x86_64__
#ifdef __aarch64__
    bool support_neon = cpu_supports_feature(cpu_feature::neon);

    if (!decoder && ((dec_type == "neon") || (dec_type == "auto")) && support_neon) {
      decoder = std::make_unique<ldpc_decoder_neon>(cfg.force_decoding, cfg.early_stop_syndrome);
    }
#endif // __aarch64__
    if (!decoder && ((dec_type == "auto") || (dec_type == "generic"))) {
      decoder = std::make_unique<ldpc_decoder_generic>(cfg.force_decoding, cfg.early_stop_syndrome);
    }
    const char* a10_bdf = std::getenv("OCUDU_A10_BDF");
    if (decoder && a10_bdf && *a10_bdf) {
      std::fprintf(stderr, "A10 LDPC decoder factory: selected device %s\\n", a10_bdf);
      return create_ldpc_decoder_a10(std::move(decoder), cfg.force_decoding);
    }
    return decoder;
  }"""
    if dec_old not in txt:
        raise SystemExit(f"ERROR: decoder factory create() block did not match in {cc_fact}")
    txt = txt.replace(dec_old, dec_new, 1)
    changed = True

if changed:
    cc_fact.write_text(txt, encoding="utf-8")
    print(f"Patched {cc_fact}")
else:
    print(f"Already patched: {cc_fact}")

# --- 3. Patch pusch/CMakeLists.txt (decoder + Phase 5B demodulator) ---
txt = pusch_cmake.read_text(encoding="utf-8")
changed = False
if "pusch_demodulator_a10.cpp" not in txt:
    if "pusch_demodulator_impl.cpp" not in txt:
        raise SystemExit(f"ERROR: pusch_demodulator_impl.cpp not found in {pusch_cmake}")
    txt = txt.replace(
        "pusch_demodulator_impl.cpp",
        "pusch_demodulator_impl.cpp\n        pusch_demodulator_a10.cpp",
        1,
    )
    txt = txt.replace(
        "        demodulator_factories.cpp)",
        "        demodulator_factories.cpp)\ntarget_link_libraries(ocudu_pusch_demodulator ocudu_ldpc)",
        1,
    )
    changed = True
if "pusch_decoder_a10.cpp" not in txt:
    if "pusch_decoder_impl.cpp" not in txt:
        raise SystemExit(f"ERROR: pusch_decoder_impl.cpp not found in {pusch_cmake}")
    txt = txt.replace("pusch_decoder_impl.cpp", "pusch_decoder_impl.cpp\n        pusch_decoder_a10.cpp", 1)
    if "ocudu_pusch_demodulator ocudu_ldpc)" not in txt:
        txt = txt.replace("ocudu_pusch_demodulator)", "ocudu_pusch_demodulator ocudu_ldpc)", 1)
    changed = True
if changed:
    pusch_cmake.write_text(txt, encoding="utf-8")
    print(f"Patched {pusch_cmake}")
else:
    print(f"Already patched: {pusch_cmake}")

# --- 4. Patch pusch/processor_factories.cpp ---
txt = pusch_fact.read_text(encoding="utf-8")
if "pusch_decoder_a10.h" not in txt:
    inc_anchor = '#include "pusch_decoder_impl.h"'
    if inc_anchor not in txt:
        raise SystemExit(f"ERROR: include anchor not found in {pusch_fact}")
    txt = txt.replace(inc_anchor, inc_anchor + '\n#include "pusch_decoder_a10.h"\n#include <cstdlib>', 1)

    create_old = """    return std::make_unique<pusch_decoder_impl>(
        segmenter_factory->create(), decoder_pool, std::move(crcs), executor, nof_prb, nof_layers);"""
    create_new = """    const char* a10_bdf = std::getenv("OCUDU_A10_BDF");
    const char* a10_tb  = std::getenv("OCUDU_A10_TB_PUSCH");
    if (a10_bdf != nullptr && *a10_bdf != '\\0' &&
        (a10_tb == nullptr || *a10_tb == '\\0' || std::atoi(a10_tb) != 0)) {
      return create_pusch_decoder_a10(
          segmenter_factory->create(), decoder_pool, std::move(crcs), executor, nof_prb, nof_layers);
    }
    return std::make_unique<pusch_decoder_impl>(
        segmenter_factory->create(), decoder_pool, std::move(crcs), executor, nof_prb, nof_layers);"""
    if create_old not in txt:
        raise SystemExit(f"ERROR: pusch_decoder_impl create anchor not found in {pusch_fact}")
    txt = txt.replace(create_old, create_new, 1)
    pusch_fact.write_text(txt, encoding="utf-8")
    print(f"Patched {pusch_fact}")
else:
    print(f"Already patched: {pusch_fact}")

# --- 5. Patch pusch/demodulator_factories.cpp (Phase 5B PUSCH demodulator) ---
txt = demod_fact.read_text(encoding="utf-8")
if "pusch_demodulator_a10.h" not in txt:
    inc_anchor = '#include "pusch_demodulator_impl.h"'
    if inc_anchor not in txt:
        raise SystemExit(f"ERROR: include anchor not found in {demod_fact}")
    txt = txt.replace(inc_anchor, inc_anchor + '\n#include "pusch_demodulator_a10.h"\n#include <cstdlib>', 1)

    demod_old = """    return std::make_unique<pusch_demodulator_impl>(equalizer_factory->create(),
                                                    precoder_factory->create(),
                                                    demodulation_factory->create(),
                                                    std::move(evm_calc),
                                                    prg_factory->create(),
                                                    max_nof_prb,
                                                    enable_post_eq_sinr);"""
    demod_new = """    const bool has_evm = static_cast<bool>(evm_calc);
    auto sw_demod = std::make_unique<pusch_demodulator_impl>(equalizer_factory->create(),
                                                             precoder_factory->create(),
                                                             demodulation_factory->create(),
                                                             std::move(evm_calc),
                                                             prg_factory->create(),
                                                             max_nof_prb,
                                                             enable_post_eq_sinr);
    const char* a10_bdf   = std::getenv("OCUDU_A10_BDF");
    const char* a10_demod = std::getenv("OCUDU_A10_PUSCH_DEMOD");
    if (a10_bdf != nullptr && *a10_bdf != '\\0' &&
        (a10_demod == nullptr || *a10_demod == '\\0' || std::atoi(a10_demod) != 0)) {
      return create_pusch_demodulator_a10(std::move(sw_demod), prg_factory->create(), has_evm, enable_post_eq_sinr);
    }
    return sw_demod;"""
    if demod_old not in txt:
        raise SystemExit(f"ERROR: pusch_demodulator_impl create anchor not found in {demod_fact}")
    txt = txt.replace(demod_old, demod_new, 1)
    demod_fact.write_text(txt, encoding="utf-8")
    print(f"Patched {demod_fact}")
else:
    print(f"Already patched: {demod_fact}")

# --- 6. Patch pdsch/CMakeLists.txt ---
txt = pdsch_cmake.read_text(encoding="utf-8")
if "pdsch_encoder_a10.cpp" not in txt:
    if "pdsch_encoder_impl.cpp" not in txt:
        raise SystemExit(f"ERROR: pdsch_encoder_impl.cpp not found in {pdsch_cmake}")
    txt = txt.replace("pdsch_encoder_impl.cpp", "pdsch_encoder_impl.cpp\n        pdsch_encoder_a10.cpp", 1)
    if "ocudu_ldpc" not in txt:
        txt = txt.replace("ocudu_upper_phy_support)", "ocudu_upper_phy_support\n        ocudu_ldpc)", 1)
    pdsch_cmake.write_text(txt, encoding="utf-8")
    print(f"Patched {pdsch_cmake}")
else:
    print(f"Already patched: {pdsch_cmake}")

# --- 7. Patch pdsch/factories.cpp ---
txt = pdsch_fact.read_text(encoding="utf-8")
if "pdsch_encoder_a10.h" not in txt:
    inc_anchor = '#include "pdsch_encoder_impl.h"'
    if inc_anchor not in txt:
        raise SystemExit(f"ERROR: include anchor not found in {pdsch_fact}")
    txt = txt.replace(inc_anchor, inc_anchor + '\n#include "pdsch_encoder_a10.h"\n#include <cstdlib>', 1)

    enc_old = """    return std::make_unique<pdsch_encoder_impl>(
        segmenter_factory->create(), encoder_factory->create(), rate_matcher_factory->create());"""
    enc_new = """    const char* a10_bdf = std::getenv("OCUDU_A10_BDF");
    const char* a10_tb  = std::getenv("OCUDU_A10_TB_PDSCH");
    if (a10_bdf != nullptr && *a10_bdf != '\\0' &&
        (a10_tb == nullptr || *a10_tb == '\\0' || std::atoi(a10_tb) != 0)) {
      return create_pdsch_encoder_a10(
          segmenter_factory->create(), encoder_factory->create(), rate_matcher_factory->create());
    }
    return std::make_unique<pdsch_encoder_impl>(
        segmenter_factory->create(), encoder_factory->create(), rate_matcher_factory->create());"""
    if enc_old not in txt:
        raise SystemExit(f"ERROR: pdsch_encoder_impl create anchor not found in {pdsch_fact}")
    txt = txt.replace(enc_old, enc_new, 1)

    blk_old = """    return std::make_unique<pdsch_block_processor_impl>(
        encoder_factory->create(), rate_matcher_factory->create(), prg_factory->create(), modulator_factory->create());"""
    blk_new = """    const char* a10_bdf = std::getenv("OCUDU_A10_BDF");
    const char* a10_tb  = std::getenv("OCUDU_A10_TB_PDSCH");
    if (a10_bdf != nullptr && *a10_bdf != '\\0' &&
        (a10_tb == nullptr || *a10_tb == '\\0' || std::atoi(a10_tb) != 0)) {
      return create_pdsch_block_processor_a10(
          encoder_factory->create(), rate_matcher_factory->create(), prg_factory->create(), modulator_factory->create());
    }
    return std::make_unique<pdsch_block_processor_impl>(
        encoder_factory->create(), rate_matcher_factory->create(), prg_factory->create(), modulator_factory->create());"""
    if blk_old not in txt:
        raise SystemExit(f"ERROR: pdsch_block_processor_impl create anchor not found in {pdsch_fact}")
    txt = txt.replace(blk_old, blk_new, 1)

    pdsch_fact.write_text(txt, encoding="utf-8")
    print(f"Patched {pdsch_fact}")
else:
    print(f"Already patched: {pdsch_fact}")

# --- 8. Patch precoding/CMakeLists.txt & precoding_factories.cpp (Phase 5B optional precoder) ---
txt = prec_cmake.read_text(encoding="utf-8")
if "channel_precoder_a10.cpp" not in txt:
    if "channel_precoder_generic.cpp" not in txt:
        raise SystemExit(f"ERROR: channel_precoder_generic.cpp not found in {prec_cmake}")
    txt = txt.replace(
        "channel_precoder_generic.cpp",
        "channel_precoder_generic.cpp\n        channel_precoder_a10.cpp",
        1,
    )
    txt = txt.replace(
        "add_library(ocudu_channel_precoder STATIC ${channel_precoder_sources})",
        "add_library(ocudu_channel_precoder STATIC ${channel_precoder_sources})\ntarget_link_libraries(ocudu_channel_precoder ocudu_ldpc)",
        1,
    )
    prec_cmake.write_text(txt, encoding="utf-8")
    print(f"Patched {prec_cmake}")
else:
    print(f"Already patched: {prec_cmake}")

txt = prec_fact.read_text(encoding="utf-8")
if "channel_precoder_a10.h" not in txt:
    inc_anchor = '#include "channel_precoder_generic.h"'
    if inc_anchor not in txt:
        raise SystemExit(f"ERROR: include anchor not found in {prec_fact}")
    txt = txt.replace(inc_anchor, inc_anchor + '\n#include "channel_precoder_a10.h"\n#include <cstdlib>', 1)

    prec_old = """  std::unique_ptr<channel_precoder> create() override
  {
#ifdef __x86_64__
    bool supports_avx512 = cpu_supports_feature(cpu_feature::avx512f) && cpu_supports_feature(cpu_feature::avx512bw);
    bool supports_avx2   = cpu_supports_feature(cpu_feature::avx2);
    bool supports_fma    = cpu_supports_feature(cpu_feature::fma);
    if (((precoder_type == "avx512") || (precoder_type == "auto")) && supports_avx512) {
      return std::make_unique<channel_precoder_avx512>();
    }
    if (((precoder_type == "avx2") || (precoder_type == "auto")) && supports_avx2 && supports_fma) {
      return std::make_unique<channel_precoder_avx2>();
    }
#endif // __x86_64__
#ifdef __ARM_NEON
    bool supports_neon = cpu_supports_feature(cpu_feature::neon);
    if (((precoder_type == "neon") || (precoder_type == "auto")) && supports_neon) {
      return std::make_unique<channel_precoder_neon>();
    }
#endif // //__ARM_NEON

    if ((precoder_type == "generic") || (precoder_type == "auto")) {
      return std::make_unique<channel_precoder_generic>();
    }
    // Do not instantiate the channel precoder if the hardware does not support the implementation.
    return nullptr;
  }"""

    prec_new = """  std::unique_ptr<channel_precoder> create() override
  {
    std::unique_ptr<channel_precoder> precoder;
#ifdef __x86_64__
    bool supports_avx512 = cpu_supports_feature(cpu_feature::avx512f) && cpu_supports_feature(cpu_feature::avx512bw);
    bool supports_avx2   = cpu_supports_feature(cpu_feature::avx2);
    bool supports_fma    = cpu_supports_feature(cpu_feature::fma);
    if (((precoder_type == "avx512") || (precoder_type == "auto")) && supports_avx512) {
      precoder = std::make_unique<channel_precoder_avx512>();
    }
    if (!precoder && ((precoder_type == "avx2") || (precoder_type == "auto")) && supports_avx2 && supports_fma) {
      precoder = std::make_unique<channel_precoder_avx2>();
    }
#endif // __x86_64__
#ifdef __ARM_NEON
    bool supports_neon = cpu_supports_feature(cpu_feature::neon);
    if (!precoder && ((precoder_type == "neon") || (precoder_type == "auto")) && supports_neon) {
      precoder = std::make_unique<channel_precoder_neon>();
    }
#endif // //__ARM_NEON

    if (!precoder && ((precoder_type == "generic") || (precoder_type == "auto"))) {
      precoder = std::make_unique<channel_precoder_generic>();
    }
    const char* a10_bdf  = std::getenv("OCUDU_A10_BDF");
    const char* a10_prec = std::getenv("OCUDU_A10_PRECODER");
    if (precoder && a10_bdf != nullptr && *a10_bdf != '\\0' &&
        a10_prec != nullptr && std::atoi(a10_prec) != 0) {
      return create_channel_precoder_a10(std::move(precoder));
    }
    return precoder;
  }"""
    if prec_old not in txt:
        raise SystemExit(f"ERROR: channel_precoder_factory_impl::create() anchor not found in {prec_fact}")
    txt = txt.replace(prec_old, prec_new, 1)
    prec_fact.write_text(txt, encoding="utf-8")
    print(f"Patched {prec_fact}")
else:
    print(f"Already patched: {prec_fact}")

# --- 9. Patch signal_processors/CMakeLists.txt & pusch/factories.cpp (Phase 5B optional DMRS CE) ---
txt = sig_cmake.read_text(encoding="utf-8")
if "pusch/dmrs_pusch_estimator_a10.cpp" not in txt:
    if "pusch/dmrs_pusch_estimator_impl.cpp" not in txt:
        raise SystemExit(f"ERROR: dmrs_pusch_estimator_impl.cpp not found in {sig_cmake}")
    txt = txt.replace(
        "pusch/dmrs_pusch_estimator_impl.cpp",
        "pusch/dmrs_pusch_estimator_impl.cpp\n    pusch/dmrs_pusch_estimator_a10.cpp",
        1,
    )
    txt = txt.replace(
        "target_link_libraries(ocudu_dmrs_pusch ocudu_dmrs_helper)",
        "target_link_libraries(ocudu_dmrs_pusch ocudu_dmrs_helper ocudu_ldpc)",
        1,
    )
    sig_cmake.write_text(txt, encoding="utf-8")
    print(f"Patched {sig_cmake}")
else:
    print(f"Already patched: {sig_cmake}")

txt = dmrs_fact.read_text(encoding="utf-8")
if "dmrs_pusch_estimator_a10.h" not in txt:
    inc_anchor = '#include "dmrs_pusch_estimator_impl.h"'
    if inc_anchor not in txt:
        raise SystemExit(f"ERROR: include anchor not found in {dmrs_fact}")
    txt = txt.replace(inc_anchor, inc_anchor + '\n#include "dmrs_pusch_estimator_a10.h"\n#include <cstdlib>', 1)

    dmrs_old = """    return std::make_unique<dmrs_pusch_estimator_impl>(
        prg_factory->create(), low_papr_gen_factory->create(), std::move(estimators), executor);"""
    dmrs_new = """    auto sw_est = std::make_unique<dmrs_pusch_estimator_impl>(
        prg_factory->create(), low_papr_gen_factory->create(), std::move(estimators), executor);
    const char* a10_bdf  = std::getenv("OCUDU_A10_BDF");
    const char* a10_dmrs = std::getenv("OCUDU_A10_DMRS_CE");
    if (a10_bdf != nullptr && *a10_bdf != '\\0' &&
        a10_dmrs != nullptr && std::atoi(a10_dmrs) != 0) {
      return create_dmrs_pusch_estimator_a10(std::move(sw_est), compensate_cfo);
    }
    return sw_est;"""
    if dmrs_old not in txt:
        raise SystemExit(f"ERROR: dmrs_pusch_estimator_impl create anchor not found in {dmrs_fact}")
    txt = txt.replace(dmrs_old, dmrs_new, 1)
    dmrs_fact.write_text(txt, encoding="utf-8")
    print(f"Patched {dmrs_fact}")
else:
    print(f"Already patched: {dmrs_fact}")
PYEOF

if [[ ${DO_BUILD} -eq 1 ]]; then
    echo "Building OCUDU targets (gnb, pusch_processor_unittest, pdsch_processor_unittest, pusch_demodulator_test, ldpc_encoder_benchmark, ldpc_decoder_benchmark)..."
    cmake --build "${OCUDU_DIR}/build" \
        --target gnb pusch_processor_unittest pdsch_processor_unittest ldpc_encoder_benchmark ldpc_decoder_benchmark \
        -j"$(nproc)"
fi

echo "Done."
