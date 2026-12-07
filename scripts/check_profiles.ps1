# SPDX-License-Identifier: GPL-3.0-only
# Validate MS1768 Arria 10 hardware profile invariants.
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot

$a10Profile = Join-Path $root 'profiles\ms1768-a10\profile.tcl'
if (-not (Test-Path $a10Profile)) { throw 'missing hardware profile: profiles/ms1768-a10/profile.tcl' }
$a10Text = Get-Content $a10Profile -Raw
if ($a10Text -notmatch 'set PROFILE_NAME ms1768-a10\b') { throw 'ms1768-a10 does not declare its own name' }
if ($a10Text -notmatch 'set FPGA_PART 10AXF40AA\b') { throw 'ms1768-a10 must target 10AXF40AA' }
if ($a10Text -notmatch 'set PCIE_TXS_ADDR_WIDTH 48\b') { throw 'ms1768-a10 must keep 48-bit TXS address width' }

Write-Output 'PROFILE_CHECK_PASS target=ms1768-a10'
