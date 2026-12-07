# SPDX-License-Identifier: GPL-3.0-only
# Build MS1768 Arria 10 PCIe + FEC accelerator (Quartus Prime Pro 26.3+)
#
# Prerequisites:
#   - Quartus Prime Pro installed with `quartus_sh`, `qsys-script`, and
#     `qsys-generate` on PATH, OR set $env:QUARTUS_ROOTDIR (e.g. C:\altera_pro\26.3\quartus).
#   - Valid Quartus license configured via $env:LM_LICENSE_FILE (or Quartus GUI).
#
# Usage:
#   .\scripts\build.ps1                # full flow: Qsys -> QSF -> compile
#   .\scripts\build.ps1 -QsysOnly      # generate pcie_sys_a.qsys + IP only
#   .\scripts\build.ps1 -StagingBytes 262144
param(
    [switch]$QsysOnly,
    [switch]$SkipQsys,
    [int]$StagingBytes = 262144,
    [string]$DeviceId = "0xA768"
)

$ErrorActionPreference = "Stop"
$ProjDir = Split-Path -Parent $PSScriptRoot
Set-Location $ProjDir

function Resolve-Tool {
    param([string]$Name, [string[]]$SubPaths)
    $cmd = Get-Command $Name -ErrorAction SilentlyContinue
    if ($null -ne $cmd) { return $cmd.Source }
    $roots = @()
    if ($env:QUARTUS_ROOTDIR) {
        $roots += $env:QUARTUS_ROOTDIR
        $roots += (Split-Path -Parent $env:QUARTUS_ROOTDIR)
    }
    foreach ($r in $roots) {
        foreach ($sub in $SubPaths) {
            $cand = Join-Path $r $sub
            if (Test-Path $cand) { return $cand }
        }
    }
    throw "Required Quartus tool '$Name' not found. Add Quartus/Qsys bin directories to PATH or set QUARTUS_ROOTDIR."
}

$QSysScript = Resolve-Tool "qsys-script.exe" @("qsys\bin\qsys-script.exe", "..\qsys\bin\qsys-script.exe")
$QSysGen    = Resolve-Tool "qsys-generate.exe" @("qsys\bin\qsys-generate.exe", "..\qsys\bin\qsys-generate.exe")
$QuartusSh  = Resolve-Tool "quartus_sh.exe" @("bin64\quartus_sh.exe", "quartus\bin64\quartus_sh.exe")

if (-not $SkipQsys) {
    Write-Host "[1/4] Generating initial QSF..."
    python scripts/gen_qsf.py

    Write-Host "[2/4] Building pcie_sys_a.qsys (DEVID=$DeviceId, STAGING_BYTES=$StagingBytes)..."
    & $QSysScript --script=scripts/make_pcie_fec_sys.tcl `
        --quartus-project=ms1768_pcie_fec --rev=pcie_fec `
        --cmd="set SYS pcie_sys_a; set DEVID $DeviceId; set STAGING_BYTES $StagingBytes"
    if ($LASTEXITCODE -ne 0) { throw "qsys-script failed with exit code $LASTEXITCODE" }

    Write-Host "[3/4] Running qsys-generate for synthesis..."
    & $QSysGen pcie_sys_a.qsys --synthesis=VERILOG --quartus-project=ms1768_pcie_fec --rev=pcie_fec
    if ($LASTEXITCODE -ne 0) { throw "qsys-generate failed with exit code $LASTEXITCODE" }

    Write-Host "Refreshing pcie_fec.qsf with generated IP files..."
    python scripts/gen_qsf.py
}

if ($QsysOnly) {
    Write-Host "Qsys generation complete (QsysOnly)."
    exit 0
}

Write-Host "[4/4] Running Quartus Prime Pro full compile (ms1768_pcie_fec / pcie_fec)..."
& $QuartusSh --flow compile ms1768_pcie_fec -c pcie_fec 2>&1 | Tee-Object -FilePath "build_pcie_fec.log"
if ($LASTEXITCODE -ne 0) {
    Write-Error "Quartus compile FAILED. Check build_pcie_fec.log"
    exit $LASTEXITCODE
}
Write-Host "Build SUCCEEDED: output_files/pcie_fec.sof"
