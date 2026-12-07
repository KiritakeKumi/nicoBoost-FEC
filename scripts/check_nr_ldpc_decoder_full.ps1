$ErrorActionPreference = 'Stop'

$root      = Split-Path -Parent $PSScriptRoot
$genScript = Join-Path $root 'scripts\generate_nr_ldpc_dec_tables.py'
$build     = Join-Path $root 'build\nr_ldpc_dec_sim'
$decVec    = Join-Path $build 'dec_vectors.mem'
$dmVec     = Join-Path $build 'dm_vectors.mem'

if (Test-Path $build) { Remove-Item -Recurse -Force $build }
New-Item -ItemType Directory -Force $build | Out-Null

# 1. Regenerate rtl/nr_ldpc_dec_tables.svh and golden vectors in build/nr_ldpc_dec_sim
$ranPy = $false
$pythonCmd = Get-Command python -ErrorAction SilentlyContinue
if ($null -ne $pythonCmd) {
    & python -c "import numpy" 2>$null
    if ($LASTEXITCODE -eq 0) {
        & python $genScript --dec-vectors $decVec --dm-vectors $dmVec
        $ranPy = $true
    }
}
if (-not $ranPy) {
    $pyCmd = Get-Command py -ErrorAction SilentlyContinue
    if ($null -ne $pyCmd) {
        & py -3 $genScript --dec-vectors $decVec --dm-vectors $dmVec
        $ranPy = $true
    }
}
if (-not $ranPy) { throw "Python 3 with numpy not found in PATH" }
if ($LASTEXITCODE -ne 0) { throw "Decoder table/vector generation failed: $LASTEXITCODE" }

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
$decSrc = Join-Path $root 'rtl\nr_ldpc_decoder_full.sv'
$dmSrc  = Join-Path $root 'rtl\nr_rate_dematcher.sv'
$crcSrc = Join-Path $root 'rtl\nr_crc24b.sv'
$tbSrc  = Join-Path $root 'tb\tb_nr_ldpc_decoder_full.sv'

Push-Location $build
try {
    if ($null -ne $vivadoBin) {
        Write-Output "Using Vivado XSim from: $vivadoBin"
        $xvlog = Join-Path $vivadoBin 'xvlog.bat'
        $xelab = Join-Path $vivadoBin 'xelab.bat'
        $xsim  = Join-Path $vivadoBin 'xsim.bat'

        $vlogOut = & $xvlog -sv -work worklib -i $rtlDir $crcSrc $dmSrc $decSrc $tbSrc 2>&1
        $vlogOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xvlog failed: $LASTEXITCODE" }

        $elabOut = & $xelab -debug off -L worklib -s nr_ldpc_dec_sim worklib.tb_nr_ldpc_decoder_full 2>&1
        $elabOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xelab failed: $LASTEXITCODE" }

        $simOut = & $xsim nr_ldpc_dec_sim -runall 2>&1
        $simOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "xsim failed: $LASTEXITCODE" }
    } else {
        Write-Output "Using Questa from: $questaBin"
        $vlib = Join-Path $questaBin 'vlib.exe'
        $vlog = Join-Path $questaBin 'vlog.exe'
        $vsim = Join-Path $questaBin 'vsim.exe'

        & $vlib work
        if ($LASTEXITCODE -ne 0) { throw "vlib failed: $LASTEXITCODE" }

        & $vlog -sv "+incdir+$rtlDir" $crcSrc $dmSrc $decSrc $tbSrc
        if ($LASTEXITCODE -ne 0) { throw "vlog failed: $LASTEXITCODE" }

        $simOut = & $vsim -c -do "run -all; quit -f" work.tb_nr_ldpc_decoder_full 2>&1
        $simOut | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "vsim failed: $LASTEXITCODE" }
    }

    if (-not ($simOut -match 'NR_LDPC_FULL_DECODER_PASS')) {
        throw "Simulation did not print NR_LDPC_FULL_DECODER_PASS"
    }
} finally {
    Pop-Location
}
