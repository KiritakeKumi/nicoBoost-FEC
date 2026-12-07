# SPDX-License-Identifier: GPL-3.0-only
$ErrorActionPreference = 'Stop'

$root      = Split-Path -Parent $PSScriptRoot
$genScript = Join-Path $root 'sim\gen_phase5b_vectors.py'
$build     = Join-Path $root 'build\nr_phase5b_sim'

if (Test-Path $build) { Remove-Item -Recurse -Force $build }
New-Item -ItemType Directory -Force $build | Out-Null

# 1. Generate bit-exact golden vectors from software/nr_phy_phase5.py
$pyCmd = Get-Command py -ErrorAction SilentlyContinue
if ($null -ne $pyCmd) {
    & py -3 $genScript --out-dir $build
} else {
    $pythonCmd = Get-Command python -ErrorAction SilentlyContinue
    if ($null -eq $pythonCmd) { throw "Python 3 not found in PATH" }
    & python $genScript --out-dir $build
}
if ($LASTEXITCODE -ne 0) { throw "Vector generation failed: $LASTEXITCODE" }

# 2. Locate simulator via PATH / QUESTA_BIN / QUARTUS_ROOTDIR / XILINX_VIVADO
$questaBin = $null
$vlogCmd = Get-Command vlog -ErrorAction SilentlyContinue
if ($null -ne $vlogCmd) {
    $cand = Split-Path -Parent $vlogCmd.Source
    if (Test-Path (Join-Path $cand 'vsim.exe')) { $questaBin = $cand }
}
if ($null -eq $questaBin) {
    $qCands = @()
    if ($env:QUESTA_BIN) { $qCands += $env:QUESTA_BIN }
    if ($env:QUARTUS_ROOTDIR) {
        $qRoot = Split-Path -Parent $env:QUARTUS_ROOTDIR
        $qCands += (Join-Path $qRoot 'questa_fe\win64')
        $qCands += (Join-Path $qRoot 'questa_fse\win64')
    }
    foreach ($dir in $qCands) {
        if ((Test-Path (Join-Path $dir 'vlog.exe')) -and (Test-Path (Join-Path $dir 'vsim.exe'))) {
            $questaBin = $dir; break
        }
    }
}

$xsimBin = $null
$xvlogCmd = Get-Command xvlog.bat -ErrorAction SilentlyContinue
if ($null -ne $xvlogCmd) {
    $xsimBin = Split-Path -Parent $xvlogCmd.Source
} elseif ($env:XILINX_VIVADO -and (Test-Path (Join-Path $env:XILINX_VIVADO 'bin\xvlog.bat'))) {
    $xsimBin = Join-Path $env:XILINX_VIVADO 'bin'
}

if ($null -eq $questaBin -and $null -eq $xsimBin) {
    throw "No supported SystemVerilog simulator found (add Questa or XSim to PATH, or set QUESTA_BIN / QUARTUS_ROOTDIR / XILINX_VIVADO)."
}

$rtlDir = Join-Path $root 'rtl'
$srcs   = @(
    (Join-Path $root 'rtl\nr_fp24_ops.sv'),
    (Join-Path $root 'rtl\nr_gold_prg.sv'),
    (Join-Path $root 'rtl\nr_mimo_equalizer.sv'),
    (Join-Path $root 'rtl\nr_dmrs_ch_est.sv'),
    (Join-Path $root 'rtl\nr_pdsch_precoder.sv'),
    (Join-Path $root 'sim\tb_nr_phase5b.sv')
)

Push-Location $build
try {
    if ($null -ne $questaBin) {
        Write-Output "Using Questa from: $questaBin"
        & (Join-Path $questaBin 'vlib.exe') work
        if ($LASTEXITCODE -ne 0) { throw "vlib failed: $LASTEXITCODE" }
        & (Join-Path $questaBin 'vlog.exe') -sv "+incdir+$rtlDir" @srcs
        if ($LASTEXITCODE -ne 0) { throw "vlog failed: $LASTEXITCODE" }
        $simOutput = & (Join-Path $questaBin 'vsim.exe') -c -do "run -all; quit -f" work.tb_nr_phase5b 2>&1
        $simOutput | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "vsim failed: $LASTEXITCODE" }
    } else {
        Write-Output "Using XSim from: $xsimBin"
        $xvlogOut = & (Join-Path $xsimBin 'xvlog.bat') -sv -work worklib -i $rtlDir @srcs 2>&1
        $xvlogOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xvlog failed: $LASTEXITCODE" }
        $xvlogWarns = $xvlogOut | Where-Object { $_ -match '^WARNING:' }
        if ($xvlogWarns.Count -gt 0) { throw "xvlog emitted $($xvlogWarns.Count) warning(s)" }

        $xelabOut = & (Join-Path $xsimBin 'xelab.bat') -debug off -L worklib -s nr_phase5b_sim worklib.tb_nr_phase5b 2>&1
        $xelabOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xelab failed: $LASTEXITCODE" }
        $xelabWarns = $xelabOut | Where-Object { $_ -match '^WARNING:' }
        if ($xelabWarns.Count -gt 0) { throw "xelab emitted $($xelabWarns.Count) warning(s)" }

        $simOutput = & (Join-Path $xsimBin 'xsim.bat') nr_phase5b_sim -runall 2>&1
        $simOutput | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xsim failed: $LASTEXITCODE" }
    }

    if (-not ($simOutput -match 'NR_PHASE5B_PASS')) {
        throw "Simulation did not print NR_PHASE5B_PASS"
    }
} finally {
    Pop-Location
}
