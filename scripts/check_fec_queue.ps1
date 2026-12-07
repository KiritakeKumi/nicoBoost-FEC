$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$python = Get-Command python -ErrorAction SilentlyContinue
if ($null -eq $python) { throw 'python is required' }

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
if ($null -ne $xvlogCmd) { $xsimBin = Split-Path -Parent $xvlogCmd.Source }
elseif ($env:XILINX_VIVADO -and (Test-Path (Join-Path $env:XILINX_VIVADO 'bin\xvlog.bat'))) {
    $xsimBin = Join-Path $env:XILINX_VIVADO 'bin'
}
if ($null -eq $questaBin -and $null -eq $xsimBin) {
    throw 'No supported SystemVerilog simulator found (add Questa or XSim to PATH, or set QUESTA_BIN / QUARTUS_ROOTDIR / XILINX_VIVADO).'
}

$svh = Get-Content (Join-Path $root 'rtl\fec_protocol.svh') -Raw
$py = Get-Content (Join-Path $root 'software\protocol.py') -Raw
if ($svh -notmatch 'FEC_DESCRIPTOR_BYTES 128' -or $svh -notmatch 'FEC_COMPLETION_BYTES 64' -or
    $py -notmatch 'DESCRIPTOR_BYTES = 128' -or $py -notmatch 'COMPLETION_BYTES = 64' -or
    $py -notmatch 'DESCRIPTOR_MAGIC = 0x56463950' -or
    $svh -notmatch 'FEC_DESC_COOKIE_OFFSET\s+8' -or $py -notmatch '"cookie": 8' -or
    $svh -notmatch 'FEC_DESC_BG_OFFSET\s+40' -or $py -notmatch '"bg": 40' -or
    $svh -notmatch 'FEC_DESC_Z_OFFSET\s+41' -or $py -notmatch '"z": 41' -or
    $svh -notmatch 'FEC_COMP_OUTPUT_LENGTH_OFFSET\s+16' -or $py -notmatch '"output_length": 16') {
    throw 'protocol source consistency check failed'
}
$enumChecks = @(
    @('FEC_OP_LDPC_ENCODE', 'OpType.LDPC_ENCODE', '1'), @('FEC_OP_LDPC_DECODE', 'OpType.LDPC_DECODE', '2'),
    @('FEC_STATUS_OK', 'Status.OK', '0'), @('FEC_STATUS_INVALID', 'Status.INVALID', '1'),
    @('FEC_STATUS_UNSUPPORTED', 'Status.UNSUPPORTED', '2'), @('FEC_STATUS_TIMEOUT', 'Status.TIMEOUT', '3'),
    @('FEC_STATUS_CANCELLED', 'Status.CANCELLED', '4'), @('FEC_STATUS_RESET', 'Status.RESET', '5'),
    @('FEC_STATUS_DECODE_FAILED', 'Status.DECODE_FAILED', '6'), @('FEC_CRC_NONE', 'CrcRequest.NONE', '0'),
    @('FEC_CRC_ATTACH_24B', 'CrcRequest.ATTACH_24B', '1'), @('FEC_CRC_CHECK_24B', 'CrcRequest.CHECK_24B', '2'),
    @('FEC_CRC_DROP_24B', 'CrcRequest.DROP_24B', '4'), @('FEC_CB_MODE_TB', 'CodeBlockMode.TB', '0'),
    @('FEC_CB_MODE_CB', 'CodeBlockMode.CB', '1'))
foreach ($check in $enumChecks) {
    $rtlPattern = [regex]::Escape('`define ' + $check[0]) + '\s+8''d' + $check[2]
    $pyPattern = [regex]::Escape(($check[1] -split '\.')[-1]) + '\s*=\s*' + $check[2]
    if ($svh -notmatch $rtlPattern -or $py -notmatch $pyPattern) { throw "enum consistency failed: $($check[0])" }
}
foreach ($check in @(@('FEC_FLAG_HARQ_COMBINE_IN', 'HARQ_COMBINE_IN', '1'), @('FEC_FLAG_HARQ_CONTEXT_CLEAR', 'HARQ_CONTEXT_CLEAR', '2'))) {
    if ($svh -notmatch ([regex]::Escape('`define ' + $check[0]) + '\s+8''h0*' + ('{0:x2}' -f [int]$check[2])) -or
        $py -notmatch ([regex]::Escape($check[1]) + '\s*=\s*1\s*<<\s*' + ([int]([math]::Log([int]$check[2], 2))))) { throw "flag consistency failed: $($check[0])" }
}
& $python.Source -m unittest software.test_reference
if ($LASTEXITCODE -ne 0) { throw 'Python ABI tests failed' }
& (Join-Path $root 'scripts\check_profiles.ps1')
if ($LASTEXITCODE -ne 0) { throw 'profile check failed' }

$build = Join-Path $root 'build\fec_queue'
New-Item -ItemType Directory -Force $build | Out-Null
Push-Location $build
try {
    if ($null -ne $questaBin) {
        & (Join-Path $questaBin 'vlib.exe') work | Out-Null
        & (Join-Path $questaBin 'vlog.exe') -sv (Join-Path $root 'rtl\fec_queue_shell.sv') (Join-Path $root 'tb\tb_fec_queue_shell.sv')
        if ($LASTEXITCODE -ne 0) { throw 'vlog failed' }
        $log = & (Join-Path $questaBin 'vsim.exe') -c -do 'run -all; quit -f' work.tb_fec_queue_shell 2>&1
    } else {
        & (Join-Path $xsimBin 'xvlog.bat') -sv (Join-Path $root 'rtl\fec_queue_shell.sv') (Join-Path $root 'tb\tb_fec_queue_shell.sv')
        if ($LASTEXITCODE -ne 0) { throw 'xvlog failed' }
        & (Join-Path $xsimBin 'xelab.bat') -debug off tb_fec_queue_shell -s tb_fec_queue_shell
        if ($LASTEXITCODE -ne 0) { throw 'xelab failed' }
        $log = & (Join-Path $xsimBin 'xsim.bat') tb_fec_queue_shell -runall 2>&1
    }
    if ($LASTEXITCODE -ne 0 -or ($log | Select-String -Pattern 'Fatal:|Error:|assertion failed' -Quiet) -or
        -not ($log | Select-String -SimpleMatch 'FEC_QUEUE_PASS' -Quiet)) { throw 'simulation failed' }
} finally { Pop-Location }
Write-Output 'PASS'
