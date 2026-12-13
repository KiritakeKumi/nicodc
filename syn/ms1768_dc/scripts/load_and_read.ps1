# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi
#
# Load the MS1768 volatile SRAM bitstream (.sof) via JTAG and read live
# telemetry from the onboard ISSP ("NDCS") instance.

param(
    [string]$SofPath = "syn\ms1768_dc\build\output_files\nicodc_ms1768.sof",
    [string]$QuartusBin = $env:QUARTUS_BIN,
    [string]$Cable = "",
    [switch]$SkipLoad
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
$quartus_stp = Resolve-QuartusTool "quartus_stp"
$tcl         = (Resolve-Path (Join-Path $PSScriptRoot "read_ndcs.tcl")).Path

if (-not $Cable) {
    $cfg = & $jtagconfig -n 2>&1
    $cfg | ForEach-Object { Write-Output $_ }
    $cableLine = ($cfg | Where-Object { $_ -match '^\d+\)\s+(.+)$' } | Select-Object -First 1)
    if (-not ($cableLine -match '^\d+\)\s+(.+)$')) {
        throw "No JTAG cable found. Connect a supported JTAG probe or pass -Cable."
    }
    $Cable = $Matches[1].Trim()
}

if (-not $SkipLoad) {
    $sof = (Resolve-Path $SofPath).Path
    Write-Output "=== Volatile SRAM load: $sof @1 on $Cable ==="
    & $quartus_pgm -c $Cable -m jtag -o "p;$sof@1" 2>&1 | Select-Object -Last 12
    if ($LASTEXITCODE -ne 0) {
        throw "quartus_pgm failed with exit code $LASTEXITCODE"
    }
    Start-Sleep -Seconds 2
    & $jtagconfig -n 2>&1 | Out-Null
}

$env:JTAG_CABLE = $Cable
Write-Output "=== Reading NDCS ISSP ==="
& $quartus_stp -t $tcl 2>&1 | Select-Object -Last 25
