$ErrorActionPreference = 'Stop'

$root      = Split-Path -Parent $PSScriptRoot
$genScript = Join-Path $root 'sim\gen_phase5a_vectors.py'
$build     = Join-Path $root 'build\nr_phase5a_sim'

if (Test-Path $build) { Remove-Item -Recurse -Force $build }
New-Item -ItemType Directory -Force $build | Out-Null

# 1. Generate golden vectors directly from software/nr_phy_phase5.py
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
$vivadoBin = $null
$xvlogCmd = Get-Command xvlog.bat -ErrorAction SilentlyContinue
if ($null -ne $xvlogCmd) {
    $vivadoBin = Split-Path -Parent $xvlogCmd.Source
} elseif ($env:XILINX_VIVADO -and (Test-Path (Join-Path $env:XILINX_VIVADO 'bin\xvlog.bat'))) {
    $vivadoBin = Join-Path $env:XILINX_VIVADO 'bin'
}

$questaBin = $null
$vlogCmd = Get-Command vlog -ErrorAction SilentlyContinue
if ($null -ne $vlogCmd) {
    $cand = Split-Path -Parent $vlogCmd.Source
    if (Test-Path (Join-Path $cand 'vsim.exe')) { $questaBin = $cand }
}
if ($null -eq $questaBin) {
    $questaCandidates = @()
    if ($env:QUESTA_BIN) { $questaCandidates += $env:QUESTA_BIN }
    if ($env:QUARTUS_ROOTDIR) {
        $qRoot = Split-Path -Parent $env:QUARTUS_ROOTDIR
        $questaCandidates += (Join-Path $qRoot 'questa_fe\win64')
        $questaCandidates += (Join-Path $qRoot 'questa_fse\win64')
    }
    foreach ($dir in $questaCandidates) {
        if ((Test-Path (Join-Path $dir 'vlog.exe')) -and (Test-Path (Join-Path $dir 'vsim.exe'))) {
            $questaBin = $dir
            break
        }
    }
}

if ($null -eq $vivadoBin -and $null -eq $questaBin) {
    throw "No supported SystemVerilog simulator found (add Questa or XSim to PATH, or set QUESTA_BIN / QUARTUS_ROOTDIR / XILINX_VIVADO)."
}

$rtlDir = Join-Path $root 'rtl'
$srcs   = @(
    (Join-Path $root 'rtl\nr_fp24_ops.sv'),
    (Join-Path $root 'rtl\nr_gold_prg.sv'),
    (Join-Path $root 'rtl\nr_qam_modulator.sv'),
    (Join-Path $root 'rtl\nr_qam_demapper.sv'),
    (Join-Path $root 'sim\tb_nr_phase5a.sv')
)

Push-Location $build
try {
    if ($null -ne $vivadoBin) {
        Write-Output "Using Vivado XSim from: $vivadoBin"
        $xvlog = Join-Path $vivadoBin 'xvlog.bat'
        $xelab = Join-Path $vivadoBin 'xelab.bat'
        $xsim  = Join-Path $vivadoBin 'xsim.bat'

        $xvlogOut = & $xvlog -sv -work worklib -i $rtlDir @srcs 2>&1
        $xvlogOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xvlog failed: $LASTEXITCODE" }
        if ($xvlogOut -match 'WARNING:') { throw "xvlog emitted warnings!" }

        $xelabOut = & $xelab -debug off -L worklib -s nr_phase5a_sim worklib.tb_nr_phase5a 2>&1
        $xelabOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xelab failed: $LASTEXITCODE" }
        if ($xelabOut -match 'WARNING:') { throw "xelab emitted warnings!" }

        $simOutput = & $xsim nr_phase5a_sim -runall 2>&1
        $simOutput | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xsim failed: $LASTEXITCODE" }
    } else {
        Write-Output "Using Questa from: $questaBin"
        $vlib = Join-Path $questaBin 'vlib.exe'
        $vlog = Join-Path $questaBin 'vlog.exe'
        $vsim = Join-Path $questaBin 'vsim.exe'

        & $vlib work
        if ($LASTEXITCODE -ne 0) { throw "vlib failed: $LASTEXITCODE" }

        & $vlog -sv "+incdir+$rtlDir" @srcs
        if ($LASTEXITCODE -ne 0) { throw "vlog failed: $LASTEXITCODE" }

        $simOutput = & $vsim -c -do "run -all; quit -f" work.tb_nr_phase5a 2>&1
        $simOutput | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "vsim failed: $LASTEXITCODE" }
    }

    if (-not ($simOutput -match 'NR_PHASE5A_PASS')) {
        throw "Simulation did not print NR_PHASE5A_PASS"
    }
} finally {
    Pop-Location
}
