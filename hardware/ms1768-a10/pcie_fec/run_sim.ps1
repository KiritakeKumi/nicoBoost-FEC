# SPDX-License-Identifier: GPL-3.0-only
# Run self-checking RTL simulation of fec_avmm_engine + fec_unified_worker (encode + decode + HARQ + Phase 5).
# Auto-detects Questa (vlog/vsim on PATH or $env:QUESTA_BIN / $env:QUARTUS_ROOTDIR),
# XSim (xvlog/xelab/xsim on PATH or $env:XILINX_VIVADO), or Verilator (on PATH).
#
# Usage:
#   .\run_sim.ps1                # auto-select simulator
#   .\run_sim.ps1 -Sim questa    # force Questa vlog/vsim
#   .\run_sim.ps1 -Sim xsim      # force XSim xvlog/xelab/xsim
#   .\run_sim.ps1 -Sim verilator # force Verilator lint
param(
    [ValidateSet("auto", "questa", "xsim", "verilator")]
    [string]$Sim = "auto"
)

$ErrorActionPreference = "Stop"
$ProjDir     = $PSScriptRoot
$IncDir      = Resolve-Path (Join-Path $ProjDir "..\..\..\rtl")
$Fp24File    = Join-Path $IncDir "nr_fp24_ops.sv"
$GoldFile    = Join-Path $IncDir "nr_gold_prg.sv"
$ModFile     = Join-Path $IncDir "nr_qam_modulator.sv"
$DemapFile   = Join-Path $IncDir "nr_qam_demapper.sv"
$EqFile      = Join-Path $IncDir "nr_mimo_equalizer.sv"
$DmrsFile    = Join-Path $IncDir "nr_dmrs_ch_est.sv"
$PrecFile    = Join-Path $IncDir "nr_pdsch_precoder.sv"
$CrcFile     = Join-Path $IncDir "nr_crc24b.sv"
$EncFile     = Join-Path $IncDir "nr_ldpc_encoder_full.sv"
$RmFile      = Join-Path $IncDir "nr_rate_matcher.sv"
$ChainFile   = Join-Path $IncDir "nr_ldpc_encode_chain.sv"
$DmFile      = Join-Path $IncDir "nr_rate_dematcher.sv"
$DecFile     = Join-Path $IncDir "nr_ldpc_decoder_full.sv"
$HarqFile    = Resolve-Path (Join-Path $ProjDir "..\ddr4_harq\rtl\harq_ddr4_mgr.sv")
$PipeFile    = Join-Path $ProjDir "rtl\fec_pipe_slices.sv"
$EncWrkFile  = Join-Path $ProjDir "rtl\fec_ldpc_enc_worker.sv"
$DecWrkFile  = Join-Path $ProjDir "rtl\fec_ldpc_dec_worker.sv"
$P5WrkFile   = Join-Path $ProjDir "rtl\fec_phase5_worker.sv"
$UniWrkFile  = Join-Path $ProjDir "rtl\fec_unified_worker.sv"
$RtlFile     = Join-Path $ProjDir "rtl\fec_avmm_engine.sv"
$TbFile      = Join-Path $ProjDir "tb\tb_fec_avmm_engine.sv"
$WorkDir     = Join-Path $ProjDir "sim_work"

$RtlFiles = @(
    $Fp24File, $GoldFile, $ModFile, $DemapFile, $EqFile, $DmrsFile, $PrecFile,
    $CrcFile, $EncFile, $RmFile, $ChainFile, $DmFile, $DecFile, $HarqFile, $PipeFile,
    $EncWrkFile, $DecWrkFile, $P5WrkFile, $UniWrkFile, $RtlFile
)

New-Item -ItemType Directory -Force -Path $WorkDir | Out-Null
Set-Location $WorkDir

# Locate Questa via PATH, QUESTA_BIN, or QUARTUS_ROOTDIR
$QuestaBin = $null
$vlogCmd = Get-Command vlog -ErrorAction SilentlyContinue
if ($null -ne $vlogCmd) {
    $cand = Split-Path -Parent $vlogCmd.Source
    if (Test-Path (Join-Path $cand "vsim.exe")) { $QuestaBin = $cand }
}
if ($null -eq $QuestaBin) {
    $qCands = @()
    if ($env:QUESTA_BIN) { $qCands += $env:QUESTA_BIN }
    if ($env:QUARTUS_ROOTDIR) {
        $qRoot = Split-Path -Parent $env:QUARTUS_ROOTDIR
        $qCands += (Join-Path $qRoot "questa_fe\win64")
        $qCands += (Join-Path $qRoot "questa_fse\win64")
    }
    foreach ($cand in $qCands) {
        if ((Test-Path (Join-Path $cand "vlog.exe")) -and (Test-Path (Join-Path $cand "vsim.exe"))) {
            $QuestaBin = $cand
            break
        }
    }
}

# Locate XSim via PATH or XILINX_VIVADO
$XSimBin = $null
$xvlogCmd = Get-Command xvlog.bat -ErrorAction SilentlyContinue
if ($null -ne $xvlogCmd) {
    $XSimBin = Split-Path -Parent $xvlogCmd.Source
} elseif ($env:XILINX_VIVADO -and (Test-Path (Join-Path $env:XILINX_VIVADO "bin\xvlog.bat"))) {
    $XSimBin = Join-Path $env:XILINX_VIVADO "bin"
}

# Locate Verilator via PATH
$VerilatorBin = $null
foreach ($name in @("verilator_bin.exe", "verilator_bin", "verilator")) {
    $vCmd = Get-Command $name -ErrorAction SilentlyContinue
    if ($null -ne $vCmd) { $VerilatorBin = $vCmd.Source; break }
}

if ($Sim -eq "auto") {
    if ($QuestaBin)        { $Sim = "questa" }
    elseif ($XSimBin)      { $Sim = "xsim" }
    elseif ($VerilatorBin) { $Sim = "verilator" }
    else { throw "No SystemVerilog simulator found. Add Questa (vlog/vsim), XSim (xvlog/xsim), or Verilator to PATH, or set QUESTA_BIN / QUARTUS_ROOTDIR." }
}

Write-Host "Using simulator: $Sim"

if ($Sim -eq "questa") {
    if (-not $QuestaBin) { throw "Questa vlog.exe/vsim.exe not found. Add to PATH or set QUESTA_BIN." }
    & (Join-Path $QuestaBin "vlib.exe") work | Out-Null
    & (Join-Path $QuestaBin "vlog.exe") -sv "+incdir+$IncDir" @RtlFiles $TbFile
    if ($LASTEXITCODE -ne 0) { throw "Questa vlog failed" }
    & (Join-Path $QuestaBin "vsim.exe") -c -do "run -all; quit -f" work.tb_fec_avmm_engine
    if ($LASTEXITCODE -ne 0) { throw "Questa vsim failed" }
}
elseif ($Sim -eq "xsim") {
    if (-not $XSimBin) { throw "xvlog.bat not found. Add to PATH or set XILINX_VIVADO." }
    & (Join-Path $XSimBin "xvlog.bat") --sv -i "$IncDir" @RtlFiles "$TbFile"
    if ($LASTEXITCODE -ne 0) { throw "xvlog failed" }
    & (Join-Path $XSimBin "xelab.bat") -debug off tb_fec_avmm_engine -s tb_fec_avmm_engine_sim
    if ($LASTEXITCODE -ne 0) { throw "xelab failed" }
    & (Join-Path $XSimBin "xsim.bat") tb_fec_avmm_engine_sim -R
    if ($LASTEXITCODE -ne 0) { throw "xsim failed" }
}
elseif ($Sim -eq "verilator") {
    if (-not $VerilatorBin) { throw "Verilator not found in PATH" }
    & $VerilatorBin --lint-only --no-std -Wall "-I$IncDir" @RtlFiles
    if ($LASTEXITCODE -ne 0) { throw "Verilator lint failed" }
    Write-Host "Verilator lint passed cleanly."
}
