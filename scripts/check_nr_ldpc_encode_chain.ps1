$ErrorActionPreference = 'Stop'

$root      = Split-Path -Parent $PSScriptRoot
$genScript = Join-Path $root 'scripts\generate_encode_chain_vectors.py'
$build     = Join-Path $root 'build\nr_ldpc_encode_chain_sim'
$vecFile   = Join-Path $build 'encode_chain_vectors.mem'

if (Test-Path $build) { Remove-Item -Recurse -Force $build }
New-Item -ItemType Directory -Force $build | Out-Null

# 1. Generate golden vectors directly from software/nr_ldpc.py
$pyCmd = Get-Command py -ErrorAction SilentlyContinue
if ($null -ne $pyCmd) {
    & py -3 $genScript --out $vecFile
} else {
    $pythonCmd = Get-Command python -ErrorAction SilentlyContinue
    if ($null -eq $pythonCmd) { throw "Python 3 not found in PATH" }
    & python $genScript --out $vecFile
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
    (Join-Path $root 'rtl\nr_crc24b.sv'),
    (Join-Path $root 'rtl\nr_ldpc_encoder_full.sv'),
    (Join-Path $root 'rtl\nr_rate_matcher.sv'),
    (Join-Path $root 'rtl\nr_ldpc_encode_chain.sv'),
    (Join-Path $root 'tb\tb_nr_ldpc_encode_chain.sv')
)

Push-Location $build
try {
    if ($null -ne $vivadoBin) {
        Write-Output "Using Vivado XSim from: $vivadoBin"
        $xvlog = Join-Path $vivadoBin 'xvlog.bat'
        $xelab = Join-Path $vivadoBin 'xelab.bat'
        $xsim  = Join-Path $vivadoBin 'xsim.bat'

        & $xvlog -sv -work worklib -i $rtlDir @srcs
        if ($LASTEXITCODE -ne 0) { throw "xvlog failed: $LASTEXITCODE" }

        & $xelab -debug off -L worklib -s nr_ldpc_encode_chain_sim worklib.tb_nr_ldpc_encode_chain
        if ($LASTEXITCODE -ne 0) { throw "xelab failed: $LASTEXITCODE" }

        $simOutput = & $xsim nr_ldpc_encode_chain_sim -runall 2>&1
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

        $simOutput = & $vsim -c -do "run -all; quit -f" work.tb_nr_ldpc_encode_chain 2>&1
        $simOutput | Write-Output
        if ($LASTEXITCODE -ne 0) { throw "vsim failed: $LASTEXITCODE" }
    }

    if (-not ($simOutput -match 'NR_LDPC_ENCODE_CHAIN_PASS')) {
        throw "Simulation did not print NR_LDPC_ENCODE_CHAIN_PASS"
    }
} finally {
    Pop-Location
}
