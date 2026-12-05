param(
    [switch]$IncludeHost,
    [string]$PythonPath = ''
)

$ErrorActionPreference = 'Stop'
$taskFirmware = Split-Path -Parent $PSScriptRoot
$taskProject = Split-Path -Parent $taskFirmware
Push-Location $taskFirmware
try {
    foreach ($taskScript in (Get-ChildItem -LiteralPath $PSScriptRoot -Filter 'test-*.mjs' -File | Sort-Object Name)) {
        & node $taskScript.FullName
        if ($LASTEXITCODE -ne 0) { throw "Firmware regression failed: $($taskScript.Name)" }
    }
    if ($IncludeHost) {
        if (-not $PythonPath) {
            $taskCommon = Join-Path $env:USERPROFILE 'anaconda3/envs/common/python.exe'
            $PythonPath = if (Test-Path -LiteralPath $taskCommon) { $taskCommon } else { (Get-Command python -ErrorAction Stop).Source }
        }
        Push-Location $taskProject
        try {
            $taskOldQt = $env:QT_QPA_PLATFORM
            $env:QT_QPA_PLATFORM = 'offscreen'
            & $PythonPath car/scripts/export-sdo-objects.py --check
            if ($LASTEXITCODE -ne 0) { throw 'Firmware/host SDO catalog mismatch.' }
            & $PythonPath -m unittest discover -s tests -v
            if ($LASTEXITCODE -ne 0) { throw 'Host regression failed.' }
        }
        finally {
            $env:QT_QPA_PLATFORM = $taskOldQt
            Pop-Location
        }
    }
}
finally { Pop-Location }
