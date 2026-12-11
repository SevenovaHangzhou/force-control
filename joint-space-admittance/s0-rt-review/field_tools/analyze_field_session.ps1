[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)][string]$SessionRoot,
    [Parameter(Mandatory = $true)][string]$PythonExe
)

$ErrorActionPreference = 'Stop'
$Root = Split-Path -Parent $PSScriptRoot
$Run1 = Join-Path $SessionRoot 'run1\raw_1khz.csv'
$Run2 = Join-Path $SessionRoot 'run2\raw_1khz.csv'
$Sync = Join-Path $SessionRoot 'timestamp_pairs.csv'
$Output = Join-Path $SessionRoot 'analysis'

foreach ($Path in @($Run1, $Run2, $Sync)) {
    if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) {
        throw "Missing required field evidence: $Path"
    }
}

& $PythonExe (Join-Path $PSScriptRoot 'verify_static_capture.py') $Run1 `
    --output (Join-Path $SessionRoot 'run1\integrity.json')
if ($LASTEXITCODE -ne 0) { throw 'Run 1 integrity check failed.' }

& $PythonExe (Join-Path $PSScriptRoot 'verify_static_capture.py') $Run2 `
    --output (Join-Path $SessionRoot 'run2\integrity.json')
if ($LASTEXITCODE -ne 0) { throw 'Run 2 integrity check failed.' }

& $PythonExe (Join-Path $Root 'tools\analyze_static_capture.py') $Run1 $Run2 `
    --output $Output --sync-csv $Sync
if ($LASTEXITCODE -ne 0) { throw 'Static-capture analysis failed.' }

Write-Host "Analysis saved: $Output"
