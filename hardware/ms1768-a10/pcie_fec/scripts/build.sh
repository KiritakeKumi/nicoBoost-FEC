#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-only
# Build MS1768 Arria 10 PCIe + FEC accelerator (Quartus Prime Pro 26.3+, Linux or Git Bash/MSYS2)
#
# Prerequisites:
#   - Quartus Prime Pro tools on PATH, OR set QUARTUS_ROOTDIR (e.g. /opt/intelFPGA_pro/26.3/quartus).
#   - Valid Quartus license configured via LM_LICENSE_FILE (or Quartus settings).
#
# Usage:
#   scripts/build.sh              # full flow: Qsys -> QSF -> compile
#   scripts/build.sh --qsys-only  # generate pcie_sys_a.qsys + synthesis HDL only
set -euo pipefail
cd "$(dirname "$0")/.."

if [[ -n "${QUARTUS_ROOTDIR:-}" ]]; then
  INSTALL_ROOT="$(dirname "${QUARTUS_ROOTDIR}")"
  export PATH="${QUARTUS_ROOTDIR}/bin64:${QUARTUS_ROOTDIR}/bin:${INSTALL_ROOT}/qsys/bin:${PATH}"
fi

resolve_tool() {
  local base="$1"
  if command -v "${base}" >/dev/null 2>&1; then
    command -v "${base}"
  elif command -v "${base}.exe" >/dev/null 2>&1; then
    command -v "${base}.exe"
  else
    echo "ERROR: required Quartus tool '${base}' not found in PATH (set QUARTUS_ROOTDIR)." >&2
    exit 1
  fi
}

QSYS_SCRIPT="$(resolve_tool qsys-script)"
QSYS_GEN="$(resolve_tool qsys-generate)"
QUARTUS_SH="$(resolve_tool quartus_sh)"

STAGING_BYTES="${STAGING_BYTES:-262144}"
DEVID="${DEVID:-0xA768}"
QSYS_ONLY=0

for arg in "$@"; do
  case "$arg" in
    --qsys-only) QSYS_ONLY=1 ;;
    *) echo "Unknown argument: $arg" >&2; exit 2 ;;
  esac
done

python3 scripts/gen_qsf.py 2>/dev/null || python scripts/gen_qsf.py
"${QSYS_SCRIPT}" --script=scripts/make_pcie_fec_sys.tcl \
  --quartus-project=ms1768_pcie_fec --rev=pcie_fec \
  --cmd="set SYS pcie_sys_a; set DEVID ${DEVID}; set STAGING_BYTES ${STAGING_BYTES}"
"${QSYS_GEN}" pcie_sys_a.qsys --synthesis=VERILOG \
  --quartus-project=ms1768_pcie_fec --rev=pcie_fec
python3 scripts/gen_qsf.py 2>/dev/null || python scripts/gen_qsf.py

if [ "$QSYS_ONLY" -eq 1 ]; then
  echo "Qsys generation complete (--qsys-only)."
  exit 0
fi

"${QUARTUS_SH}" --flow compile ms1768_pcie_fec -c pcie_fec > build_pcie_fec.log 2>&1 \
  && echo "pcie_fec OK -> output_files/pcie_fec.sof" \
  || { echo "pcie_fec FAILED"; grep -E "^Error" build_pcie_fec.log | head -20; exit 1; }
