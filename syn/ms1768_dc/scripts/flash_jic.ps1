# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi
#
# Program a Quartus .jic image into the MS1768 onboard QSPI flash (MT25QU01G)
# using any JTAG cable detected by Quartus jtagconfig.

param(
    [string]$JicPath = "syn\ms1768_dc\build\output_files\nicodc_ms1768.jic",
    [string]$QuartusBin = $env:QUARTUS_BIN,
    [string]$Cable = "",
    [switch]$NoVerify
)

$ErrorActionPreference = 'Stop'

function Resolve-QuartusTool([string]$Name) {
    if ($QuartusBin) {
        $candidate = Join-Path $QuartusBin "$Name.exe"
        if (Test-Path $candidate) { return $candidate }
        $candidate = Join-Path $QuartusBin $Name
        if (Test-Path $candidate) { return $candidate }
    }
    $cmd = Get-Command $Name -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    throw "$Name not found. Pass -QuartusBin or set QUARTUS_BIN / PATH."
}

$jtagconfig  = Resolve-QuartusTool "jtagconfig"
$quartus_pgm = Resolve-QuartusTool "quartus_pgm"
$jic         = (Resolve-Path $JicPath).Path

if (-not $Cable) {
    $cfg = & $jtagconfig -n 2>&1
    $cfg | ForEach-Object { Write-Output $_ }
    $cableLine = ($cfg | Where-Object { $_ -match '^\d+\)\s+(.+)$' } | Select-Object -First 1)
    if (-not ($cableLine -match '^\d+\)\s+(.+)$')) {
        throw "No JTAG cable found. Connect a supported JTAG probe or pass -Cable."
    }
    $Cable = $Matches[1].Trim()
}

$ops = if ($NoVerify) { "ip" } else { "ipv" }
Write-Output "=== QSPI Flash ($ops): $jic on $Cable ==="
& $quartus_pgm -c $Cable -m jtag -o "${ops};${jic}" 2>&1
if ($LASTEXITCODE -ne 0) {
    throw "quartus_pgm failed with exit code $LASTEXITCODE"
}
Write-Output "=== QSPI Flash programming succeeded ==="
