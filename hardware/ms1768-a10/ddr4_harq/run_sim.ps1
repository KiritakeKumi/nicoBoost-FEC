# SPDX-License-Identifier: GPL-3.0-only
# Self-checking RTL simulation for harq_ddr4_mgr + nr_rate_dematcher.
# Auto-detects Questa (PATH / QUESTA_BIN / QUARTUS_ROOTDIR) or XSim (PATH / XILINX_VIVADO).
$ErrorActionPreference = 'Stop'

$harqDir = $PSScriptRoot
$repoRoot = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $harqDir))
$build = Join-Path $repoRoot 'build\harq_ddr4_sim'

if (Test-Path $build) { Remove-Item -Recurse -Force $build }
New-Item -ItemType Directory -Force $build | Out-Null

# Locate Questa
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
            $questaBin = $dir
            break
        }
    }
}

# Locate XSim
$xsimBin = $null
$xvlogCmd = Get-Command xvlog.bat -ErrorAction SilentlyContinue
if ($null -ne $xvlogCmd) {
    $xsimBin = Split-Path -Parent $xvlogCmd.Source
} elseif ($env:XILINX_VIVADO -and (Test-Path (Join-Path $env:XILINX_VIVADO 'bin\xvlog.bat'))) {
    $xsimBin = Join-Path $env:XILINX_VIVADO 'bin'
}

if ($null -eq $questaBin -and $null -eq $xsimBin) {
    throw "No supported SystemVerilog simulator found. Add Questa (vlog/vsim) or XSim (xvlog/xsim) to PATH, or set QUESTA_BIN / QUARTUS_ROOTDIR."
}

$mgrSrc = Join-Path $harqDir 'rtl\harq_ddr4_mgr.sv'
$dmSrc  = Join-Path $repoRoot 'rtl\nr_rate_dematcher.sv'
$tbSrc  = Join-Path $harqDir 'tb\tb_harq_ddr4_mgr.sv'

Push-Location $build
try {
    if ($null -ne $questaBin) {
        Write-Output "Using Questa from: $questaBin"
        & (Join-Path $questaBin 'vlib.exe') work
        if ($LASTEXITCODE -ne 0) { throw "vlib failed: $LASTEXITCODE" }

        & (Join-Path $questaBin 'vlog.exe') -sv $dmSrc $mgrSrc $tbSrc
        if ($LASTEXITCODE -ne 0) { throw "vlog failed: $LASTEXITCODE" }

        $simOut = & (Join-Path $questaBin 'vsim.exe') -c -do "run -all; quit -f" work.tb_harq_ddr4_mgr 2>&1
        $simOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "vsim failed: $LASTEXITCODE" }
    } else {
        Write-Output "Using XSim from: $xsimBin"
        $vlogOut = & (Join-Path $xsimBin 'xvlog.bat') -sv -work worklib $dmSrc $mgrSrc $tbSrc 2>&1
        $vlogOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xvlog failed: $LASTEXITCODE" }

        $elabOut = & (Join-Path $xsimBin 'xelab.bat') -debug off -L worklib -s harq_ddr4_sim worklib.tb_harq_ddr4_mgr 2>&1
        $elabOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xelab failed: $LASTEXITCODE" }

        $simOut = & (Join-Path $xsimBin 'xsim.bat') harq_ddr4_sim -runall 2>&1
        $simOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xsim failed: $LASTEXITCODE" }
    }

    if (-not ($simOut -match 'HARQ_DDR4_MGR_PASS')) {
        throw "Simulation did not print HARQ_DDR4_MGR_PASS"
    }
} finally {
    Pop-Location
}
