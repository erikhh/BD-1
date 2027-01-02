# Offline checks only. No shell activation or device access. Only -Physics steps the simulator.
[CmdletBinding()]
param(
    [string]$Python,
    [switch]$Replay,
    [switch]$Physics
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
if (-not $Python) { $Python = Join-Path $root 'simulation\.venv\Scripts\python.exe' }
$Python = (Get-Command $Python -CommandType Application -ErrorAction Stop).Source
function Invoke-BarnabyPython {
    & $Python -B @args
    if ($LASTEXITCODE -ne 0) { throw "Offline check failed with exit code $LASTEXITCODE" }
}
Push-Location -LiteralPath (Join-Path $root 'BarnabyRuntime')
try {
    Invoke-BarnabyPython -m unittest -b test_runtime test_supported test_penalties
    Invoke-BarnabyPython walk.py offline
    Invoke-BarnabyPython (Join-Path $PSScriptRoot 'check_models.py')
    if ($Physics) { Invoke-BarnabyPython -m unittest -b test_penalty_physics }
    if ($Replay) {
        $logs = @(Get-ChildItem -LiteralPath runs -Filter '*-drive.npz' -File)
        if ($logs.Count -eq 0) { throw 'No saved drives in BarnabyRuntime/runs' }
        foreach ($log in $logs) {
            Write-Output $log.Name
            Invoke-BarnabyPython walk.py offline --replay $log.FullName
        }
    }
} finally {
    Pop-Location
}
